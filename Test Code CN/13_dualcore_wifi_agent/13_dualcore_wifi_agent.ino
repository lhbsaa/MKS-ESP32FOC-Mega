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
 *    1. 凭据放本地 wifi_secrets.h（#define WIFI_SSID / WIFI_PASS；gitignore 排除，
 *       绝不提交）。没有该文件时用占位符编译，连接失败自动回落 SoftAP。
 *    2. 连不上路由器时自动回落 SoftAP "MKS-FOC-Mega"（无密码），
 *       agent 直接连该热点后访问 192.168.4.1:3333
 *    3. 串口会打印实际 IP；运行期掉线每 15s 自动重连
 *
 *  【浏览器控制台】Edge/Chrome 打开 http://<板子IP>:3333/
 *    - 首行识别 HTTP：GET / 返回内嵌控制页（读数/速度跟踪曲线/使能/急停/模式/PID/限幅/命令记录）
 *    - GET /state 返回状态 JSON；GET /cmd?name=..&k=v.. 执行命令（通用查询串→JSON）
 *    - 4 个连接槽位：应答后立即释放；3s 无数据的浏览器预连接自动驱逐；agent 槽位长期保持
 *
 *  【Agent 命令协议】（TCP:3333，每行一条 JSON，响应为一行 JSON）
 *    {"cmd":"ping"}                          → {"ok":true,"pong":<ms>}
 *    {"cmd":"state"}                         → {"ok":true,"state":{...}}
 *    {"cmd":"enable"} / {"cmd":"disable"}    → {"ok":true}
 *    {"cmd":"set_target","value":5.0}        → {"ok":true,"target":5.0}
 *    {"cmd":"set_mode","mode":"velocity"}    → velocity|angle|torque
 *    {"cmd":"pid","p":0.2,"i":4.0,"d":0.001}   → {"ok":true}
 *    {"cmd":"limit","voltage":6,"current":0.5,"velocity":40} → {"ok":true}
 *    state 字段：target/vel/angle/vq/enabled/mode/p/i/d/vlim/velmax/
 *               status/vin_boot/uptime/foc_ready/core_foc
 *    遥测流（每 100ms 一行，自动推送）：
 *    {"type":"tele","t":ms,"target":..,"vel":..,"angle":..,"vq":..,"en":true,"status":".."}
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

// ---- 状态字符串助手（TCP 协议与 HTTP 共用）----
const char* runStatusStr() {
  return run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled");
}
const char* modeStr() {
  switch (motor.controller) {
    case MotionControlType::velocity: return "velocity";
    case MotionControlType::angle:    return "angle";
    case MotionControlType::torque:   return "torque";
    default:                          return "other";
  }
}

// ---- 构造状态 JSON（TCP 协议与 HTTP 共用）----
// 字段：目标/速度/角度/Vq、输出使能、模式、PID、限幅、状态、开机母线电压、运行秒数、校准标志、FOC 核
void buildStateJson(char* buf, size_t n) {
  snprintf(buf, n,
           "{\"target\":%.3f,\"vel\":%.3f,\"angle\":%.3f,\"vq\":%.3f,\"enabled\":%s,\"mode\":\"%s\","
           "\"p\":%.4f,\"i\":%.4f,\"d\":%.4f,\"vlim\":%.2f,\"velmax\":%.1f,"
           "\"status\":\"%s\",\"vin_boot\":%.2f,\"uptime\":%lu,\"foc_ready\":%s,\"core_foc\":%d}",
           motor.target, motor.shaft_velocity, motor.shaft_angle, motor.voltage.q,
           motor.enabled ? "true" : "false", modeStr(),
           motor.PID_velocity.P, motor.PID_velocity.I, motor.PID_velocity.D,
           motor.voltage_limit, motor.velocity_limit,
           runStatusStr(), vin_boot, (unsigned long)(millis() / 1000),
           foc_ready ? "true" : "false", FOC_CORE);
}

// ---- 查询串 → 内部 JSON 命令行（HTTP /cmd?name=xxx&k=v&... 通用转换）----
// name= 字段作命令名，其余键值对原样进 JSON：纯数字（含小数/负号）按数字输出，否则按字符串。
void queryToJson(const char* q, char* line, size_t n) {
  char name[24] = {0};
  char extra[192] = {0};
  size_t el = 0;
  const char* p = q;
  while (p && *p) {
    const char* amp = strchr(p, '&');
    size_t len = amp ? (size_t)(amp - p) : strlen(p);
    const char* eq = (const char*)memchr(p, '=', len);
    if (eq) {
      size_t kl = (size_t)(eq - p);
      const char* val = eq + 1;
      size_t vl = len - kl - 1;
      char key[16]; if (kl >= sizeof(key)) kl = sizeof(key) - 1;
      memcpy(key, p, kl); key[kl] = 0;
      char vbuf[40]; if (vl >= sizeof(vbuf)) vl = sizeof(vbuf) - 1;
      memcpy(vbuf, val, vl); vbuf[vl] = 0;
      if (strcmp(key, "name") == 0) {
        size_t nl = vl < sizeof(name) - 1 ? vl : sizeof(name) - 1;
        memcpy(name, vbuf, nl); name[nl] = 0;
      } else if (el < sizeof(extra) - 1) {
        bool numeric = vl > 0;
        for (size_t k = 0; k < vl; k++) {
          char c = vbuf[k];
          if (!((c >= '0' && c <= '9') || c == '.' || c == '-' || c == '+')) { numeric = false; break; }
        }
        int w = snprintf(extra + el, sizeof(extra) - el, ",\"%s\":%s%s%s",
                         key, numeric ? "" : "\"", vbuf, numeric ? "" : "\"");
        if (w > 0 && (size_t)w < sizeof(extra) - el) el += (size_t)w;
      }
    }
    p = amp ? amp + 1 : NULL;
  }
  if (!name[0]) snprintf(name, sizeof(name), "ping");
  snprintf(line, n, "{\"cmd\":\"%s\"%s}", name, extra);
}

// ---- 浏览器控制台（HTTP GET / 返回；所有操作走 /cmd?name=..&k=v）----
// 结构：状态读数（速度/目标/角度/Vq）+ 速度跟踪曲线（canvas，最近 30s）+ 运行控制/运动/PID/限幅 + 命令记录
// 全部内嵌（无外部字体/CDN），离线 SoftAP 环境同样可用；状态轮询 400ms（4 槽位即用即还）
const char CONTROL_PAGE[] PROGMEM = R"rawliteral(<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>MKS FOC Mega 控制台</title>
<style>
:root{--bg:#0d1113;--panel:#151b1e;--line:#273137;--txt:#e8eef2;--dim:#8896a0;--amber:#f5a524;--green:#3ddc97;--red:#ff5252}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--txt);font:14px/1.45 system-ui,-apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
main{max-width:860px;margin:0 auto;padding:16px 12px 36px}
header{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin-bottom:12px}
h1{font-size:17px;margin:0;font-weight:650;letter-spacing:.3px}
h1 span{color:var(--dim);font-weight:400;font-size:12px;margin-left:6px}
.pill{padding:2px 10px;border-radius:999px;font-size:12px;font-weight:600;border:1px solid var(--line);color:var(--dim);white-space:nowrap}
.pill.ready{background:var(--green);border-color:var(--green);color:#08200f}
.pill.warn{background:var(--amber);border-color:var(--amber);color:#241503}
.pill.bad{background:var(--red);border-color:var(--red);color:#fff}
.pill.off{background:#5a6368;border-color:#5a6368;color:#fff}
.spacer{flex:1}
.up{color:var(--dim);font-size:12px;font-variant-numeric:tabular-nums}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:8px;margin-bottom:10px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:10px 12px}
.card h2{margin:0 0 6px;font-size:11px;font-weight:600;color:var(--dim);letter-spacing:.8px;text-transform:uppercase}
.num{font-family:ui-monospace,"Cascadia Mono",Consolas,monospace;font-size:28px;font-weight:600;font-variant-numeric:tabular-nums;line-height:1.1}
.num small{font-size:12px;color:var(--dim);font-weight:400;margin-left:4px}
.vel .num{color:var(--green)} .tgt .num{color:var(--amber)}
.chart{margin-bottom:10px}
.chart .head{display:flex;justify-content:space-between;align-items:center;margin-bottom:4px}
.chart h2{margin:0}
.legend{display:flex;gap:12px;font-size:12px;color:var(--dim)}
.legend i{display:inline-block;width:14px;height:0;border-top:2px solid;vertical-align:middle;margin-right:4px}
.legend .t i{border-color:var(--amber);border-top-style:dashed} .legend .v i{border-color:var(--green)}
canvas{display:block;width:100%;height:150px}
.cols{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:10px}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-top:6px}
label{font-size:12px;color:var(--dim)}
input,select{background:#0c1012;color:var(--txt);border:1px solid var(--line);border-radius:6px;padding:6px 8px;font:inherit;min-width:0}
input[type=number]{width:86px;font-family:ui-monospace,Consolas,monospace}
input:focus,select:focus{outline:2px solid var(--amber);outline-offset:1px}
button{font:inherit;font-weight:600;padding:8px 14px;border-radius:7px;border:1px solid var(--line);background:#222b30;color:var(--txt);cursor:pointer}
button:hover{filter:brightness(1.15)} button:active{transform:translateY(1px)}
button.go{background:var(--green);border-color:var(--green);color:#08200f}
button.estop{background:var(--red);border-color:var(--red);color:#fff;font-size:15px;padding:10px 18px}
.warn{border-color:#5a3a12;background:#1d1608;color:#f0c674;font-size:12.5px;line-height:1.6}
.log{font-family:ui-monospace,Consolas,monospace;font-size:12px;color:var(--dim);max-height:120px;overflow:auto;white-space:pre-wrap;word-break:break-all}
.log .ok{color:#9ad8b5} .log .err{color:#ff9b9b}
</style></head><body><main>
<header>
  <h1>MKS ESP32 FOC Mega<span>双核控制台</span></h1>
  <span id="pill" class="pill off">连接中…</span>
  <span id="enpill" class="pill">输出 --</span>
  <span class="spacer"></span>
  <span id="up" class="up">已运行 --</span>
</header>
<section class="grid">
  <div class="card vel"><h2>实际速度</h2><div class="num"><span id="v-vel">--</span><small>rad/s</small></div></div>
  <div class="card tgt"><h2>目标</h2><div class="num"><span id="v-tgt">--</span><small id="u-tgt">rad/s</small></div></div>
  <div class="card"><h2>角度</h2><div class="num"><span id="v-ang">--</span><small>rad</small></div></div>
  <div class="card"><h2>Vq 电压</h2><div class="num"><span id="v-vq">--</span><small>V</small></div></div>
</section>
<section class="card chart">
  <div class="head"><h2>速度跟踪 · 最近 30 秒</h2>
    <div class="legend"><span class="t"><i></i>目标</span><span class="v"><i></i>实际</span></div></div>
  <canvas id="cv"></canvas>
</section>
<section class="cols">
  <div class="card">
    <h2>运行控制</h2>
    <div class="row">
      <button class="go" onclick="cmd('enable')">使能输出</button>
      <button onclick="cmd('set_target',{value:0})">停止（目标 0）</button>
      <button class="estop" onclick="estop()">急停</button>
    </div>
    <div class="row"><span class="up">急停 = 目标归零并关闭驱动输出</span></div>
  </div>
  <div class="card">
    <h2>运动</h2>
    <div class="row">
      <label>模式 <select id="mode" onchange="modeChanged()">
        <option value="velocity">速度 rad/s</option><option value="angle">位置 rad</option><option value="torque">电压力矩 V</option>
      </select></label>
      <label>目标 <input id="target" type="number" step="any" value="2"></label>
      <button class="go" onclick="applyMotion()">应用</button>
    </div>
  </div>
  <div class="card">
    <h2>速度环 PID</h2>
    <div class="row">
      <label>P <input id="kp" type="number" step="any"></label>
      <label>I <input id="ki" type="number" step="any"></label>
      <label>D <input id="kd" type="number" step="any"></label>
      <button onclick="applyPid()">应用</button>
    </div>
  </div>
  <div class="card">
    <h2>限幅</h2>
    <div class="row">
      <label>电压 <input id="vlim" type="number" step="0.1" min="0" max="24"> V</label>
      <label>速度上限 <input id="velmax" type="number" step="1" min="0"> rad/s</label>
      <button onclick="applyLimit()">应用</button>
    </div>
  </div>
</section>
<section class="card warn" style="margin-top:10px">
  ⚠ WiFi 开启后无运行期欠压保护（VIN 仅开机检测一次），请使用限流电源。本板 foc_current 不可用，力矩为电压力矩（voltage），Iq 读数不可信（见修改说明）。
</section>
<section class="card" style="margin-top:10px">
  <h2>命令记录</h2><div id="log" class="log"></div>
</section>
</main>
<script>
var $=function(id){return document.getElementById(id)};
var MAXP=75, POLL=400, inflight=false, fails=0, prefilled=false, modeDirty=false, logs=[];
var UNIT={velocity:'rad/s',angle:'rad',torque:'V'};
var HT=[], HV=[];
function num(v,d){return (typeof v==='number'&&isFinite(v))?v.toFixed(d):'--'}
function esc(s){return String(s).replace(/[<>&]/g,function(c){return c==='<'?'&lt;':c==='>'?'&gt;':'&amp;'})}
function log(msg,ok){
  var t=new Date().toTimeString().slice(0,8);
  logs.unshift('<span class="'+(ok?'ok':'err')+'">'+t+' '+esc(msg)+'</span>');
  if(logs.length>8) logs.pop();
  $('log').innerHTML=logs.join('\n');
}
function cmd(name,params){
  var u='/cmd?name='+name;
  for(var k in (params||{})) u+='&'+k+'='+params[k];
  return fetch(u,{cache:'no-store'}).then(function(r){return r.text()}).then(function(t){
    var ok=false; try{ok=!!JSON.parse(t).ok}catch(e){}
    log(name+' → '+t,ok);
  }).catch(function(){log(name+' → 请求失败',false)}).then(refresh);
}
function estop(){return cmd('set_target',{value:0}).then(function(){return cmd('disable')})}
function modeChanged(){modeDirty=true;$('u-tgt').textContent=UNIT[$('mode').value]||''}
function applyMotion(){
  var mode=$('mode').value, v=parseFloat($('target').value);
  if(!isFinite(v)){log('目标值无效',false);return}
  modeDirty=false;
  cmd('set_mode',{mode:mode}).then(function(){return cmd('set_target',{value:v})});
}
function applyPid(){
  var p=parseFloat($('kp').value), i=parseFloat($('ki').value), d=parseFloat($('kd').value);
  if(!(isFinite(p)&&isFinite(i)&&isFinite(d))){log('PID 值无效',false);return}
  cmd('pid',{p:p,i:i,d:d});
}
function applyLimit(){
  var v=parseFloat($('vlim').value), vm=parseFloat($('velmax').value);
  if(!(isFinite(v)&&isFinite(vm))){log('限幅值无效',false);return}
  cmd('limit',{voltage:v,velocity:vm});
}
function render(s){
  var pill=$('pill'), m={ready:['就绪','ready'],disabled:['已禁用','warn'],uvlo:['欠压保护','bad']}[s.status]||[s.status||'?','off'];
  pill.className='pill '+m[1]; pill.textContent=m[0];
  var en=$('enpill'); en.className='pill '+(s.enabled?'ready':'warn'); en.textContent=s.enabled?'输出已使能':'输出已关闭';
  $('up').textContent='已运行 '+s.uptime+' s';
  $('v-vel').textContent=num(s.vel,2); $('v-tgt').textContent=num(s.target,2);
  $('v-ang').textContent=num(s.angle,3); $('v-vq').textContent=num(s.vq,2);
  if(!prefilled){
    prefilled=true;
    if(UNIT[s.mode]) $('mode').value=s.mode;
    $('u-tgt').textContent=UNIT[$('mode').value]||'';
    $('kp').value=num(s.p,4); $('ki').value=num(s.i,4); $('kd').value=num(s.d,4);
    $('vlim').value=num(s.vlim,2); $('velmax').value=num(s.velmax,1);
  } else if(!modeDirty && UNIT[s.mode]){
    $('mode').value=s.mode; $('u-tgt').textContent=UNIT[s.mode];
  }
  HT.push(s.target); HV.push(s.vel);
  if(HT.length>MAXP){HT.shift();HV.shift()}
  draw();
}
function refresh(){
  return fetch('/state',{cache:'no-store'}).then(function(r){
    if(!r.ok) throw 0; return r.json();
  }).then(function(j){
    if(!j.ok||!j.state) throw 0;
    fails=0; render(j.state);
  }).catch(function(){
    fails++;
    if(fails>=2){var p=$('pill'); p.className='pill off'; p.textContent='离线（重试中）'}
  });
}
function loop(){ if(inflight) return; inflight=true; refresh().then(function(){inflight=false; setTimeout(loop,POLL)}); }
function draw(){
  var cv=$('cv'); if(!cv) return;
  var ctx=cv.getContext('2d'), dpr=window.devicePixelRatio||1;
  var W=cv.clientWidth, H=cv.clientHeight; if(!W||!H) return;
  if(cv.width!==Math.round(W*dpr)){cv.width=Math.round(W*dpr); cv.height=Math.round(H*dpr)}
  ctx.setTransform(dpr,0,0,dpr,0,0); ctx.clearRect(0,0,W,H);
  var n=HT.length; if(n<2) return;
  var lo=Infinity, hi=-Infinity, k;
  for(k=0;k<n;k++){lo=Math.min(lo,HT[k],HV[k]); hi=Math.max(hi,HT[k],HV[k])}
  if(hi-lo<1){var mid=(hi+lo)/2; lo=mid-1; hi=mid+1}
  var pad=(hi-lo)*0.12; lo-=pad; hi+=pad;
  var off=MAXP-n;
  function X(k){return 6+(W-12)*(k+off)/(MAXP-1)}
  function Y(v){return H-8-(H-16)*((v-lo)/(hi-lo))}
  ctx.strokeStyle='#273137'; ctx.lineWidth=1;
  ctx.beginPath(); ctx.moveTo(0,H-8+.5); ctx.lineTo(W,H-8+.5); ctx.stroke();
  if(lo<0&&hi>0){ctx.setLineDash([2,4]); ctx.beginPath(); ctx.moveTo(0,Y(0)+.5); ctx.lineTo(W,Y(0)+.5); ctx.stroke(); ctx.setLineDash([])}
  ctx.fillStyle='#8896a0'; ctx.font='11px ui-monospace,Consolas,monospace';
  ctx.fillText(hi.toFixed(1),6,12); ctx.fillText(lo.toFixed(1),6,H-12);
  function trace(arr,color,dash){
    ctx.strokeStyle=color; ctx.lineWidth=2; ctx.setLineDash(dash);
    ctx.beginPath();
    for(var k=0;k<n;k++){var px=X(k), py=Y(arr[k]); if(k) ctx.lineTo(px,py); else ctx.moveTo(px,py)}
    ctx.stroke(); ctx.setLineDash([]);
  }
  trace(HT,'#f5a524',[5,4]);
  trace(HV,'#3ddc97',[]);
}
window.addEventListener('resize',draw);
log('控制台已加载',true);
loop();
</script></body></html>)rawliteral";

// ---- HTTP 应答：GET / 控制页；GET /state 状态；GET /cmd?name=..&value=.. 执行命令 ----
// 应答后立即关闭连接（HTTP 无状态），防止浏览器占用 agent 槽位
void execCmd(const char* line, char* resp, size_t respLen);   // 前向声明：实现在下方

void httpServe(const char* path, WiFiClient& cli) {
  if (strncmp(path, "/state", 6) == 0) {
    char st[384]; buildStateJson(st, sizeof(st));
    char body[448]; snprintf(body, sizeof(body), "{\"ok\":true,\"state\":%s}", st);
    cli.printf("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: %d\r\n\r\n%s",
               (int)strlen(body), body);
  } else if (strncmp(path, "/cmd", 4) == 0) {
    // /cmd?name=set_target&value=2 → 通用转换：name= 作命令名，其余键值对（数字/字符串）进 JSON
    const char* q = strchr(path, '?');
    char line[192];
    queryToJson(q ? q + 1 : "", line, sizeof(line));
    char resp[448];
    execCmd(line, resp, sizeof(resp));
    cli.printf("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: %d\r\n\r\n%s",
               (int)strlen(resp), resp);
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
      char st[384]; buildStateJson(st, sizeof(st));
      snprintf(resp, respLen, "{\"ok\":true,\"state\":%s}", st);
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
  char resp[448];
  execCmd(line, resp, sizeof(resp));
  if (viaTcp) cli.println(resp);
  else        Serial.println(resp);
}

// ===== 通信任务（核0：WiFi + TCP + 遥测 + USB Commander）==================
// ---- 多连接槽位 ----
// 单槽位实测会被浏览器空闲预连接占死（Edge 会保持 2 条 ESTABLISHED 空闲连接，
// 原 60s 驱逐期间控制台轮询与 agent 全部超时）。改为 MAX_SLOTS 个槽位：
//   - HTTP 请求：识别后即时应答并立即释放槽位
//   - 未发送数据的预连接/半开连接：3s 无字节即驱逐（Chrome preconnect 空闲约 10s）
//   - agent 连接：完成首行握手后长期保持，遥测只推给已握手的 agent 槽位
#define MAX_SLOTS    4
#define PRE_IDLE_MS  3000            // 未握手连接空闲驱逐时间 [ms]
struct ClientSlot {
  WiFiClient cli;
  bool active = false;
  bool first = true;                 // 尚未收到有效命令（未完成 agent 握手）
  uint32_t lastRx = 0;               // 最近一次收到字节的时刻
  size_t rlen = 0;
  char rbuf[192];
};
ClientSlot slots[MAX_SLOTS];
WiFiServer server(TCP_PORT);

// 关闭槽位：⚠ ESP32 坑：stop() 后 connected() 可能仍短暂返回 true，
// 必须赋全新对象才能真正释放（装机实证：否则下个连接排队超时）
void closeSlot(int i) {
  if (!slots[i].active) return;
  slots[i].cli.stop();
  slots[i].cli = WiFiClient();
  slots[i].active = false;
  slots[i].rlen = 0;
}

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

  for (;;) {
    // ---- 断开清理 + 接入新连接（占用空槽位，最多 MAX_SLOTS 个）----
    for (int i = 0; i < MAX_SLOTS; i++) {
      if (slots[i].active && !slots[i].cli.connected()) {
        Serial.println("[NET] 客户端断开");
        closeSlot(i);
      }
    }
    for (;;) {
      int free_i = -1;
      for (int i = 0; i < MAX_SLOTS; i++) if (!slots[i].active) { free_i = i; break; }
      if (free_i < 0) break;
      WiFiClient nv = server.accept();
      if (!nv) break;
      ClientSlot& s = slots[free_i];
      s.cli = nv;
      s.cli.setNoDelay(true);
      s.active = true;
      s.first = true;
      s.lastRx = millis();
      s.rlen = 0;
      lastTele = millis();            // 遥测节拍重置：防止上一轮的 tele 泄漏进新连接首字节
      Serial.println("[NET] 客户端接入");
    }

    // ---- 各槽位读命令（按行；首行识别 HTTP 浏览器请求）----
    for (int i = 0; i < MAX_SLOTS; i++) {
      ClientSlot& s = slots[i];
      if (!s.active) continue;
      while (s.cli.available() && s.rlen < sizeof(s.rbuf) - 1) {
        char ch = s.cli.read();
        s.lastRx = millis();
        if (ch == '\n' || ch == '\r') {
          if (s.rlen > 0) {
            s.rbuf[s.rlen] = 0;
            if (s.first && (strncmp(s.rbuf, "GET ", 4) == 0 || strncmp(s.rbuf, "POST ", 5) == 0)) {
              // 浏览器/HTTP 客户端：应答（控制页或 JSON）后立即关闭，释放槽位
              char path[96] = "/";
              char* sp = strchr(s.rbuf, ' ');
              if (sp) { char* sp2 = strchr(sp + 1, ' '); size_t l = sp2 ? (size_t)(sp2 - sp - 1) : strlen(sp + 1); if (l >= sizeof(path)) l = sizeof(path) - 1; memcpy(path, sp + 1, l); path[l] = 0; }
              httpServe(path, s.cli);
              s.cli.flush();
              closeSlot(i);
              break;
            }
            if (s.first) {
              s.cli.printf("{\"ok\":true,\"hello\":\"MKS-FOC-Mega\",\"status\":\"%s\"}\r\n", runStatusStr());
              Serial.println("[NET] agent 已连接");
              s.first = false;
              lastTele = millis();    // 握手后才起遥测节拍
            }
            handleCmd(s.rbuf, s.cli, true);
            s.rlen = 0;
          }
        } else {
          s.rbuf[s.rlen++] = ch;
        }
      }
      if (!s.active) continue;
      if (s.rlen >= sizeof(s.rbuf) - 1) s.rlen = 0;   // 溢出保护
      // ---- 未握手连接空闲驱逐：浏览器 preconnect / 半开连接 3s 无数据即释放 ----
      if (s.first && millis() - s.lastRx > PRE_IDLE_MS) {
        Serial.println("[NET] 空闲连接已驱逐（3s 无命令）");
        closeSlot(i);
      }
    }

    // ---- 10Hz 遥测流（只推给完成首行握手的 agent 槽位，避免污染新连接）----
    if (millis() - lastTele >= 100) {
      lastTele = millis();
      for (int i = 0; i < MAX_SLOTS; i++) {
        ClientSlot& s = slots[i];
        if (s.active && !s.first && s.cli.connected()) {
          if (s.cli.printf("{\"type\":\"tele\",\"t\":%lu,\"target\":%.3f,\"vel\":%.3f,\"angle\":%.3f,"
                           "\"vq\":%.3f,\"en\":%s,\"status\":\"%s\"}\r\n",
                           millis(), motor.target, motor.shaft_velocity, motor.shaft_angle,
                           motor.voltage.q, motor.enabled ? "true" : "false", runStatusStr()) <= 0) {
            closeSlot(i);
          }
        }
      }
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
  sensor.min_elapsed_time = 0.005f;       // 速度 5ms 窗口更新：AS5600 为 12 位（1 LSB/ms≈1.5 rad/s 量化噪声），200Hz 更新对速度环足够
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

  // ---- 速度 PID（2026-12-30 实机整定：原 0.05/0.4/0 在 1.5 rad/s 实测速度波动 sd≈0.76 rad/s；
  //      整定后 sd≈0.2 rad/s、0.5~20 rad/s 全段稳定；整定过程见修改说明补遗四）----
  motor.PID_velocity.P = 0.2;
  motor.PID_velocity.I = 4.0;
  motor.PID_velocity.D = 0.001;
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
