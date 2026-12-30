/*
 * ============================================================================
 *  例程 13：双核架构 —— 核1 实时 FOC + 核0 WiFi/Agent 接口（M0 通道）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  【架构】
 *    核1 (APP_CPU)  FOC 任务（高优先级，1kHz 固定节拍）：
 *                     loopFOC() + move()，与无线协议栈完全隔离
 *    核0 (PRO_CPU)  通信任务：
 *                     WiFi + TCP:3333（JSON 命令 + 10Hz 遥测流）+ USB Commander
 *    两核共享状态：motor.target 等均为 32 位 float，ESP32 单字访问天然原子，
 *    实时层只读、通信层只写，无需加锁（字符串命令经 FreeRTOS 队列传递）。
 *
 *  【为什么不用官方 hw_timer 中断方案】
 *    SimpleFOC 官方文档的 ESP32 硬实时方案是在定时器 ISR 里调 loopFOC()，
 *    但本板编码器 AS5600 走 I²C（一次读取约 100~200µs），I²C 驱动不能在
 *    中断上下文运行。任务钉核方案（本例程）在任务上下文读 I²C 完全合法，
 *    且同样把 WiFi/BT 协议栈（核0）与 FOC（核1）彻底隔离。
 *
 *  【WiFi 连接】
 *    1. 修改下方 WIFI_SSID / WIFI_PASS 后烧录，上电自动连路由器
 *    2. 连不上时自动回落 SoftAP "MKS-FOC-Mega"（无密码），
 *       agent 直接连该热点后访问 192.168.4.1:3333
 *    3. 串口会打印实际 IP
 *
 *  【Agent 命令协议】（TCP:3333，每行一条 JSON，响应为一行 JSON）
 *    {"cmd":"ping"}                          → {"ok":true,"pong":<ms>}
 *    {"cmd":"state"}                         → {"ok":true,"state":{...}}
 *    {"cmd":"enable"} / {"cmd":"disable"}    → {"ok":true}
 *    {"cmd":"set_target","value":5.0}        → {"ok":true,"target":5.0}
 *    {"cmd":"set_mode","mode":"velocity"}    → velocity|angle|torque
 *    {"cmd":"pid","p":0.05,"i":0.4,"d":0}    → {"ok":true}
 *    {"cmd":"limit","voltage":6,"current":0.5,"velocity":40} → {"ok":true}
 *    遥测流（每 100ms 一行，自动推送）：
 *    {"type":"tele","t":ms,"target":..,"vel":..,"angle":..,"vq":..,"status":".."}
 *    status ∈ ready|disabled|uvlo
 *    注：JSON 解析为轻量字符串匹配，仅支持本协议字段，不做完整 JSON 校验
 *
 *  【USB 串口】115200，同时保留 SimpleFOC Commander 单字符协议
 *    （T/L/P/I/D）——SimpleFOCStudio 或任意串口终端可直接调参
 *
 *  【⚠⚠ 本例程的硬限制（与 EN13 相同）】
 *    GPIO13（VIN_MEA）属 ADC2，WiFi 一开即失效 ⇒ 母线电压只能在
 *    WiFi 启动前测一次，运行期没有 UVLO。请使用限流电源。
 *
 *  【⚠ 力矩模式】本板 foc_current 电流反馈在 PWM 运行下是系统性伪影
 *    （静止读 3.8A+，详见 CN 修改说明第八/十节），本例程只用
 *    TorqueControlType::voltage（电压力矩），电流采样不接入。
 *    set_mode 支持 velocity/angle/torque 三种，target 单位 rad/s、rad、V。
 *
 *  【接线】J2 → 电机三相；J1 → AS5600；主电源 12~24V → U1
 *
 *  【相对原版的修改清单】（本例程为全新编写，无原厂对应）
 *    1. 双核架构：FOC 任务钉核1（1kHz vTaskDelayUntil 节拍），
 *       通信任务钉核0（WiFi/TCP/Commander/遥测）
 *    2. FilteredAS5600 毛刺滤波（同 CN4/5：单步 >0.3 rad 丢弃，200 次坏读重同步）
 *    3. 电压力矩（foc_current 在本板不可用，见上）+ commander 逐条注册
 *    4. WiFi STA 失败自动回落 SoftAP；TCP:3333 JSON 协议 + 10Hz 遥测
 *    5. USB Commander 兼容层保留（Studio 可连）
 *    6. VIN 仅开机测一次（ADC2 禁区），欠压则电机保持禁用
 * ============================================================================
 */

#include <SimpleFOC.h>
#include <WiFi.h>

// ===== WiFi 配置（烧录前修改）=============================================
// WiFi 凭据：本地文件 wifi_secrets.h（gitignore 排除，绝不提交）。
// 不存在时用占位符编译——连接失败会自动回落 SoftAP
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#define WIFI_SSID     "your-ssid"
#define WIFI_PASS     "your-pass"
#endif
#define WIFI_TIMEOUT  15000              // STA 连接超时 [ms]，失败转 SoftAP
#define SOFTAP_SSID   "MKS-FOC-Mega"     // 回落热点（无密码）
#define TCP_PORT      3333

// ===== 板级常量 ============================================================
#define M_EN_PIN      12     // GPIO12 → M_EN，10V 栅极驱动电源轨
#define VIN_ADC_PIN   13     // GPIO13 → VIN_MEA（⚠ ADC2：WiFi 开启后失效）
#define VIN_RATIO     8.5f
#define UVLO_V        11.1f
#define POLE_PAIRS    7
#define FOC_CORE      1      // FOC 任务所在核
#define COMM_CORE     0      // 通信任务所在核
#define FOC_PERIOD_MS 1      // FOC 节拍 1ms（≈1kHz）

// ===== 传感器 ==============================================================
// AS5600 在电机 PWM 运行时偶发坏角度读数（单次可达 ±0.5 rad），经速度计算
// 放大成速度尖峰 → PID 猛烈修正 = 抖动。此子类丢弃单步超限读数
//（正常运动每周期最大 ~0.025 rad，门限 0.3 rad 有 12 倍裕量；连续 200 次
//  坏读强制重同步）
class FilteredAS5600 : public MagneticSensorI2C {
public:
    using MagneticSensorI2C::MagneticSensorI2C;
    uint32_t rejects = 0;
    float getSensorAngle() override {
        float raw = MagneticSensorI2C::getSensorAngle();
        if (!primed) { primed = true; last_acc = raw; return raw; }
        float d = raw - last_acc;
        while (d > _PI)  d -= _2PI;                 // 整圈换向不算跳变
        while (d < -_PI) d += _2PI;
        if (fabsf(d) > 0.3f) {
            rejects++;
            if (++consec > 200) { consec = 0; last_acc = raw; return raw; }
            return last_acc;                        // 丢弃坏读数，保持上一有效值
        }
        consec = 0;
        last_acc = raw;
        return raw;
    }
private:
    float last_acc = 0;
    bool primed = false;
    int consec = 0;
};
FilteredAS5600 sensor = FilteredAS5600(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);

// ===== 电机与驱动 ==========================================================
BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

// ===== 板级状态 ============================================================
bool board_ok   = false;
bool foc_ready  = false;
float vin_boot  = 0.0f;
volatile uint8_t run_status = 0;   // 0=disabled 1=ready 2=uvlo

float get_vin_Volt() {
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

// 开机自检（只在 WiFi 启动前调用一次——ADC2 禁区）
bool board_init() {
  Serial.begin(115200);
  _delay(300);
  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW);

  float vin = get_vin_Volt();
  vin_boot = vin;
  Serial.printf("[BOARD] 母线电压 VIN = %.2f V（WiFi 启动后不再检测）\r\n", vin);

  if (vin < UVLO_V) {
    Serial.printf("[BOARD] 欠压！需要 >= %.1f V，电机保持禁用。\r\n", UVLO_V);
    return false;
  }
  return true;
}

// ===== FOC 实时任务（核1，1kHz）============================================
void focTask(void* pv) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    if (foc_ready && run_status == 1) {
      motor.loopFOC();       // 内部完成 sensor.update() + SVPWM
      motor.move();          // 速度/位置环（电压力矩）
    } else {
      motor.disable();
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(FOC_PERIOD_MS));
  }
}

// ===== JSON 轻量解析（仅本协议字段）=======================================
// 从一行 JSON 中提取字符串字段 / 数值字段。不校验完整 JSON 语法。
bool jsonStr(const char* line, const char* key, char* out, size_t outLen) {
  char pat[24];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(line, pat);
  if (!p) return false;
  p = strchr(p + strlen(pat), '"');
  if (!p) return false;
  p++;
  const char* e = strchr(p, '"');
  if (!e || (size_t)(e - p) >= outLen) return false;
  memcpy(out, p, e - p);
  out[e - p] = 0;
  return true;
}
bool jsonNum(const char* line, const char* key, float* out) {
  char pat[24];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(line, pat);
  if (!p) return false;
  p = strchr(p + strlen(pat), ':');
  if (!p) return false;
  *out = atof(p + 1);
  return true;
}

// ===== 命令处理（通信任务上下文，核0）=====================================
// 实时层只读 motor 内部 float，本层只写——32 位 float 在 ESP32 上原子，无需锁

// ---- 构造状态 JSON（TCP 协议与 HTTP 共用）----
void buildStateJson(char* buf, size_t n) {
  snprintf(buf, n,
           "{\"target\":%.3f,\"vel\":%.3f,\"angle\":%.3f,\"vq\":%.3f,"
           "\"status\":\"%s\",\"vin_boot\":%.2f,\"uptime\":%lu,\"foc_ready\":%s,\"core_foc\":%d}",
           motor.target, motor.shaft_velocity, motor.shaft_angle, motor.voltage.q,
           run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled"),
           vin_boot, (unsigned long)(millis() / 1000), foc_ready ? "true" : "false", FOC_CORE);
}

// ---- 浏览器控制页（HTTP GET / 返回；按钮走 /cmd?name=..&value=..）----
// 结构：状态自动刷新(500ms fetch /state) + 使能/禁用/急停按钮 + 目标值输入 + 模式选择
const char CONTROL_PAGE[] PROGMEM = R"rawliteral(<!doctype html><html><head><meta charset="utf-8"><title>MKS FOC Mega</title>
<style>body{font-family:system-ui;max-width:560px;margin:24px auto;padding:0 12px}h2{margin:.2em 0}
button{font-size:16px;padding:8px 14px;margin:4px;border-radius:6px;border:1px solid #999;cursor:pointer}
#st{font-size:15px;background:#f4f4f4;border-radius:6px;padding:8px;white-space:pre-wrap}
input,select{font-size:15px;padding:6px;margin:2px}.warn{color:#a00;font-size:13px}</style></head><body>
<h2>MKS ESP32 FOC Mega</h2><div id="st">connecting...</div>
<p><button onclick="c('enable')">Enable</button><button onclick="c('disable')">Disable</button>
<button onclick="c('set_target',{value:0})" style="background:#ffd">Stop(target 0)</button></p>
<p>Target <input id="tv" value="2" size="6">
Mode <select id="mv"><option>velocity</option><option>angle</option><option>torque</option></select>
<button onclick="c('set_mode',{mode:document.getElementById('mv').value});c('set_target',{value:parseFloat(document.getElementById('tv').value)})">Apply</button></p>
<p>P<input id="pp" value="0.05" size="5"> I<input id="pi" value="0.4" size="5"> D<input id="pd" value="0" size="4">
<button onclick="c('pid',{p:parseFloat(pp.value),i:parseFloat(pi.value),d:parseFloat(pd.value)})">Set PID</button></p>
<p class="warn">⚠ 无运行期欠压保护（ADC2 与 WiFi 互斥），请用限流电源。电流反馈伪影：Iq 读数不可信（见修改说明）。</p>
<script>
function c(name,params){let u='/cmd?name='+name;for(const k in params)u+='&'+k+'='+params[k];fetch(u).then(r=>r.text()).then(t=>{document.getElementById('st').textContent='cmd: '+t;refresh()})}
function refresh(){fetch('/state').then(r=>r.json()).then(j=>{document.getElementById('st').textContent=JSON.stringify(j.state)}).catch(()=>{})}
setInterval(refresh,500);refresh();
</script></body></html>)rawliteral";

// ---- HTTP 应答：GET / 控制页；GET /state 状态；GET /cmd?name=..&value=.. 执行命令 ----
// 应答后立即关闭连接（HTTP 无状态），防止浏览器占用单客户端槽位
void execCmd(const char* line, char* resp, size_t respLen);   // 前向声明：实现在下方

void httpServe(const char* path, WiFiClient& cli) {
  char body[320];
  if (strncmp(path, "/state", 6) == 0) {
    char st[224]; buildStateJson(st, sizeof(st));
    snprintf(body, sizeof(body), "{\"ok\":true,\"state\":%s}", st);
    cli.printf("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: %d\r\n\r\n%s",
               (int)strlen(body), body);
  } else if (strncmp(path, "/cmd", 4) == 0) {
    // /cmd?name=set_target&value=2 —— 拼装为内部 JSON 行走统一分发
    const char* q = strchr(path, '?');
    char line[128] = "{\"cmd\":\"";
    if (q) {
      strncat(line, q + 1, sizeof(line) - strlen(line) - 1);
      // 把 "name=xxx&value=1.5" 重排为 "xxx","value":1.5 的近似形式：
      // 简化实现：name= 后取到 & 为命令名，其余键值按 value 数字或字符串处理
      char sub[96]; snprintf(sub, sizeof(sub), "%s", q + 1);
      char name[24] = {0}; float num = 0; char sval[24] = {0};
      char* p = strstr(sub, "name=");
      if (p) { p += 5; char* e = strchr(p, '&'); size_t l = e ? (size_t)(e - p) : strlen(p); if (l >= sizeof(name)) l = sizeof(name) - 1; memcpy(name, p, l); }
      char rest[80] = {0};
      char* amp = strchr(sub, '&');
      if (amp) snprintf(rest, sizeof(rest), "%s", amp + 1);
      char* vp = strstr(rest, "value=");
      char* pp2 = strstr(rest, "p=");
      char* mp = strstr(rest, "mode=");
      if (vp) { *vp = 0; num = atof(vp + 6); }
      // 重组为 handleCmd 可解析的 JSON
      if (strcmp(name, "set_target") == 0)      snprintf(line, sizeof(line), "{\"cmd\":\"set_target\",\"value\":%.4f}", num);
      else if (strcmp(name, "set_mode") == 0)   { char md[16] = {0}; if (mp) { char* e = strchr(mp + 5, '&'); size_t l = e ? (size_t)(e - mp - 5) : strlen(mp + 5); if (l >= sizeof(md)) l = sizeof(md) - 1; memcpy(md, mp + 5, l); } snprintf(line, sizeof(line), "{\"cmd\":\"set_mode\",\"mode\":\"%s\"}", md); }
      else if (strcmp(name, "pid") == 0)        { float pv = 0, iv = 0, dv = 0; char* ip = strstr(rest, "i="); char* dp = strstr(rest, "d="); if (pp2) pv = atof(pp2 + 2); if (ip) iv = atof(ip + 2); if (dp) dv = atof(dp + 2); snprintf(line, sizeof(line), "{\"cmd\":\"pid\",\"p\":%.4f,\"i\":%.4f,\"d\":%.4f}", pv, iv, dv); }
      else if (strcmp(name, "limit") == 0)      { snprintf(line, sizeof(line), "{\"cmd\":\"limit\",\"voltage\":%.3f}", num); }
      else                                      snprintf(line, sizeof(line), "{\"cmd\":\"%s\"}", name);
    } else {
      strcat(line, "ping\"}");
    }
    char resp[160];
    execCmd(line, resp, sizeof(resp));
    cli.printf("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: %d\r\n\r\n%s", (int)strlen(resp), resp);
  } else {
    cli.printf("HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\nContent-Length: %d\r\n\r\n%s",
               (int)strlen(CONTROL_PAGE), CONTROL_PAGE);
  }
}

// 执行命令并生成 JSON 响应（仅改 motor 状态与 resp；输出通道由调用方决定）
void execCmd(const char* line, char* resp, size_t respLen) {
  char cmd[24] = {0};
  char mode[16] = {0};
  float v = 0;

  if (jsonStr(line, "cmd", cmd, sizeof(cmd))) {

    if (strcmp(cmd, "ping") == 0) {
      snprintf(resp, respLen, "{\"ok\":true,\"pong\":%lu,\"status\":\"%s\"}",
               (unsigned long)millis(), run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled"));
    } else if (strcmp(cmd, "state") == 0) {
      snprintf(resp, respLen,
               "{\"ok\":true,\"state\":{\"target\":%.3f,\"vel\":%.3f,\"angle\":%.3f,\"vq\":%.3f,"
               "\"status\":\"%s\",\"vin_boot\":%.2f,\"uptime\":%lu,\"foc_ready\":%s,\"core_foc\":%d}}",
               motor.target, motor.shaft_velocity, motor.shaft_angle, motor.voltage.q,
               run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled"),
               vin_boot, (unsigned long)(millis() / 1000), foc_ready ? "true" : "false", FOC_CORE);
    } else if (strcmp(cmd, "enable") == 0) {
      if (foc_ready && run_status == 1) { if (motor.enabled == 0) motor.enable(); snprintf(resp, respLen, "{\"ok\":true}"); }
      else snprintf(resp, respLen, "{\"ok\":false,\"error\":\"not ready (foc_ready=%d status=%u)\"}", foc_ready, run_status);
    } else if (strcmp(cmd, "disable") == 0) {
      motor.disable();
      snprintf(resp, respLen, "{\"ok\":true}");
    } else if (strcmp(cmd, "set_target") == 0) {
      if (!jsonNum(line, "value", &v)) { snprintf(resp, respLen, "{\"ok\":false,\"error\":\"missing value\"}"); }
      else {
        motor.target = v;
        if (motor.enabled == 0 && foc_ready && run_status == 1) motor.enable();
        snprintf(resp, respLen, "{\"ok\":true,\"target\":%.3f}", motor.target);
      }
    } else if (strcmp(cmd, "set_mode") == 0) {
      if (!jsonStr(line, "mode", mode, sizeof(mode))) { snprintf(resp, respLen, "{\"ok\":false,\"error\":\"missing mode\"}"); }
      else if (strcmp(mode, "velocity") == 0)      { motor.controller = MotionControlType::velocity; snprintf(resp, respLen, "{\"ok\":true,\"mode\":\"velocity\"}"); }
      else if (strcmp(mode, "angle") == 0)         { motor.controller = MotionControlType::angle;    snprintf(resp, respLen, "{\"ok\":true,\"mode\":\"angle\"}"); }
      else if (strcmp(mode, "torque") == 0)        { motor.controller = MotionControlType::torque;   snprintf(resp, respLen, "{\"ok\":true,\"mode\":\"torque\"}"); }
      else snprintf(resp, respLen, "{\"ok\":false,\"error\":\"mode must be velocity|angle|torque\"}");
    } else if (strcmp(cmd, "pid") == 0) {
      float p = 0, i = 0, d = 0;
      if (jsonNum(line, "p", &p)) motor.PID_velocity.P = p;
      if (jsonNum(line, "i", &i)) motor.PID_velocity.I = i;
      if (jsonNum(line, "d", &d)) motor.PID_velocity.D = d;
      snprintf(resp, respLen, "{\"ok\":true,\"p\":%.4f,\"i\":%.4f,\"d\":%.4f}",
               motor.PID_velocity.P, motor.PID_velocity.I, motor.PID_velocity.D);
    } else if (strcmp(cmd, "limit") == 0) {
      float l = 0;
      if (jsonNum(line, "voltage", &l))  motor.voltage_limit  = l;
      if (jsonNum(line, "current", &l))  motor.current_limit  = l;
      if (jsonNum(line, "velocity", &l)) motor.velocity_limit = l;
      snprintf(resp, respLen, "{\"ok\":true,\"voltage\":%.2f,\"current\":%.2f,\"velocity\":%.1f}",
               motor.voltage_limit, motor.current_limit, motor.velocity_limit);
    } else {
      snprintf(resp, respLen, "{\"ok\":false,\"error\":\"unknown cmd\"}");
    }

  } else {
    snprintf(resp, respLen, "{\"ok\":false,\"error\":\"expect JSON line, see header\"}");
  }
}

// 薄封装：按通道输出（TCP / 串口）
void handleCmd(const char* line, WiFiClient& cli, bool viaTcp) {
  char resp[160];
  execCmd(line, resp, sizeof(resp));
  if (viaTcp) cli.println(resp);
  else        Serial.println(resp);
}

// ===== 通信任务（核0：WiFi + TCP + 遥测 + USB Commander）==================
WiFiServer server(TCP_PORT);
WiFiClient client;
bool     client_first = true;    // 尚未收到任何有效命令行（用于僵尸连接驱逐）
uint32_t client_since = 0;       // 本客户端接入时刻
Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&motor.target, cmd); }
void doLimit(char* cmd)  { command.scalar(&motor.voltage_limit, cmd); }
void doP(char* cmd)      { command.scalar(&motor.PID_velocity.P, cmd); }
void doI(char* cmd)      { command.scalar(&motor.PID_velocity.I, cmd); }
void doD(char* cmd)      { command.scalar(&motor.PID_velocity.D, cmd); }

void commTask(void* pv) {
  // ---- WiFi：STA 优先，失败回落 SoftAP；运行期掉线自动重连 ----
  bool sta_mode = true;
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[NET] 连接 %s", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_TIMEOUT) {
    delay(300);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\r\n[NET] STA OK，IP = %s\r\n", WiFi.localIP().toString().c_str());
  } else {
    sta_mode = false;
    WiFi.mode(WIFI_AP);
    WiFi.softAP(SOFTAP_SSID);
    Serial.printf("\r\n[NET] STA 失败 → SoftAP \"%s\"，IP = %s\r\n",
                  SOFTAP_SSID, WiFi.softAPIP().toString().c_str());
  }
  server.begin();
  server.setNoDelay(true);
  Serial.printf("[NET] TCP:%d 监听中（每行一条 JSON 命令；遥测 10Hz 自动推送）\r\n", TCP_PORT);

  command.add('T', doTarget, (char*)"target velocity [rad/s]");
  command.add('L', doLimit,  (char*)"voltage limit [V]");
  command.add('P', doP,      (char*)"velocity PID P");
  command.add('I', doI,      (char*)"velocity PID I");
  command.add('D', doD,      (char*)"velocity PID D");

  uint32_t lastTele = 0;
  char rbuf[192];
  size_t rlen = 0;

  for (;;) {
    // ---- TCP 接入（单客户端；HTTP 浏览器请求即时应答并释放槽位）----
    // ⚠ ESP32 WiFiClient 坑：stop() 后 connected() 仍可能短暂返回 true，
    //   必须赋全新对象才能真正释放槽位（装机实证：否则下个连接排队超时）
    if (client && !client.connected()) {
      client.stop();
      client = WiFiClient();
      Serial.println("[NET] 客户端断开");
    }
    if (!client) {
      WiFiClient nv = server.accept();
      if (nv) {
        client = nv;
        client.setNoDelay(true);
        rlen = 0;
        client_first = true;
        client_since = millis();
        lastTele = millis();          // 遥测节拍重置：防止上一轮的 tele 泄漏进新连接首字节
        Serial.println("[NET] 客户端接入");
      }
    } else {
      // ---- 读命令（按行；首行识别 HTTP 浏览器请求）----
      while (client.available() && rlen < sizeof(rbuf) - 1) {
        char ch = client.read();
        if (ch == '\n' || ch == '\r') {
          if (rlen > 0) {
            rbuf[rlen] = 0;
            if (client_first && (strncmp(rbuf, "GET ", 4) == 0 || strncmp(rbuf, "POST ", 5) == 0)) {
              // 浏览器/HTTP 客户端：应答（控制页或 JSON）后立即关闭，不占 agent 槽位
              char path[96] = "/";
              char* sp = strchr(rbuf, ' ');
              if (sp) { char* sp2 = strchr(sp + 1, ' '); size_t l = sp2 ? (size_t)(sp2 - sp - 1) : strlen(sp + 1); if (l >= sizeof(path)) l = sizeof(path) - 1; memcpy(path, sp + 1, l); path[l] = 0; }
              httpServe(path, client);
              client.flush();
              client.stop();
              client = WiFiClient();   // 关键：全新对象，彻底释放槽位
              rlen = 0;
              break;
            }
            if (client_first) {
              client.printf("{\"ok\":true,\"hello\":\"MKS-FOC-Mega\",\"status\":\"%s\"}\r\n",
                            run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled"));
              Serial.println("[NET] agent 已连接");
              client_first = false;
            }
            handleCmd(rbuf, client, true);
            rlen = 0;
          }
        } else {
          rbuf[rlen++] = ch;
        }
      }
      if (rlen >= sizeof(rbuf) - 1) rlen = 0;   // 溢出保护
      // ---- 僵尸连接驱逐：60 秒内一行有效命令都没有（浏览器预连/半开连接）----
      if (client_first && millis() - client_since > 60000) {
        client.stop();
        client = WiFiClient();
        Serial.println("[NET] 僵尸连接已驱逐（60s 无命令）");
      }
    }

    // ---- 10Hz 遥测流（仅在完成首行握手后推送，避免污染新连接）----
    if (client && client.connected() && !client_first && millis() - lastTele >= 100) {
      lastTele = millis();
      client.printf("{\"type\":\"tele\",\"t\":%lu,\"target\":%.3f,\"vel\":%.3f,\"angle\":%.3f,"
                    "\"vq\":%.3f,\"status\":\"%s\"}\r\n",
                    millis(), motor.target, motor.shaft_velocity, motor.shaft_angle,
                    motor.voltage.q,
                    run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled"));
    }

    // ---- USB Commander（SimpleFOCStudio / 串口终端兼容层）----
    command.run();
    motor.monitor();      // 监视列固定顺序：target, voltage_q, voltage_d, current_q, current_d, velocity, angle

    // ---- WiFi 掉线自动重连（STA 模式）----
    if (sta_mode && WiFi.status() != WL_CONNECTED) {
      Serial.println("[NET] WiFi 掉线，尝试重连...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      uint32_t tr = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - tr < WIFI_TIMEOUT) {
        delay(300);
        Serial.print(".");
      }
      if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("\r\n[NET] 重连 OK，IP = %s\r\n", WiFi.localIP().toString().c_str());
      } else {
        Serial.println("\r\n[NET] 重连失败，15s 后再试（FOC 与串口不受影响）");
      }
    }

    delay(2);             // 让出核0给 WiFi 协议栈
  }
}

// ===== 初始化 ==============================================================
void setup() {
  board_ok = board_init();
  run_status = board_ok ? 0 : 2;          // 欠压 → uvlo 门控

  // ---- 编码器 ----
  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  // ---- 驱动 ----
  driver.voltage_power_supply = (vin_boot > 1.0f) ? vin_boot : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // ---- 控制模式：电压力矩 + 速度环（foc_current 本板不可用）----
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller     = MotionControlType::velocity;

  // ---- 速度 PID（2804 云台电机整定值，与 CN4 相同）----
  motor.PID_velocity.P = 0.05;
  motor.PID_velocity.I = 0.4;
  motor.PID_velocity.D = 0;
  motor.LPF_velocity.Tf = 0.03;
  motor.PID_velocity.output_ramp = 300;
  motor.voltage_limit  = 6;               // ★ 必须 ≥ voltage_sensor_align（init() 会钳制）
  motor.velocity_limit = 40;
  motor.voltage_sensor_align = 6;

  // ---- 监视 ----
  motor.useMonitoring(Serial);
  motor.monitor_variables  = _MON_TARGET | _MON_VEL | _MON_ANGLE;
  motor.monitor_downsample = 100;

  // ---- 校准 ----
  motor.init();
  motor.disable();                        // BLDCMotor::init() 会打开 M_EN，先恢复安全态
  if (board_ok) {
    motor.enable();                       // SimpleFOC 2.4.0：alignSensor() 不会自行使能驱动
    foc_ready = motor.initFOC();
    motor.disable();
    if (foc_ready) {
      run_status = 1;
      Serial.println("[FOC] Ready.");
    } else {
      Serial.println("[FOC] 编码器方向/零点校准失败，电机保持禁用");
      run_status = 0;
    }
  } else {
    Serial.println("[BOARD] 欠压，未执行 initFOC；接好主电源后请复位");
  }

  // ---- 双核任务分工 ----
  xTaskCreatePinnedToCore(focTask,  "focTask",  4096, NULL, 3, NULL, FOC_CORE);   // 核1：实时 FOC
  xTaskCreatePinnedToCore(commTask, "commTask", 8192, NULL, 1, NULL, COMM_CORE);  // 核0：通信

  Serial.println("[SYS] 双核就绪：核1=FOC(1kHz)  核0=WiFi/TCP/Commander");
}

void loop() {
  // 一切工作都在两个任务里；loopTask 空转（它在核1、低优先级，不干扰 FOC）
  vTaskDelay(pdMS_TO_TICKS(10000));
}
