/*
 * ============================================================================
 *  Example 14 — Dual-core architecture: core 1 real-time FOC + core 0 WiFi/agent
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)     Hardware: MKS ESP32 FOC Mega, M0 channel
 * ----------------------------------------------------------------------------
 *  Architecture:
 *    Core 1 (APP_CPU)  FOC task (high priority, fixed 1 kHz tick):
 *                      loopFOC() + move(), fully isolated from the radio stack
 *    Core 0 (PRO_CPU)  Communication task:
 *                      WiFi + TCP:3333 (JSON commands + 10 Hz telemetry) + USB Commander
 *    Shared state: motor.target and friends are 32-bit floats — single-word
 *    accesses are atomic on the ESP32. The real-time layer only reads, the
 *    communication layer only writes, so no locking is needed (command strings
 *    are passed as parsed in the comm task).
 *
 *  Why not the official hw_timer ISR approach?
 *    The SimpleFOC docs run loopFOC() inside a timer ISR, but this board's
 *    AS5600 encoder is on I²C (one read takes ~100-200 µs) and I²C drivers
 *    must not run in interrupt context. A pinned-task approach (this example)
 *    reads I²C legally in task context while still isolating FOC (core 1)
 *    from the WiFi/BT stack (core 0).
 *
 *  WiFi connection:
 *    1. Edit WIFI_SSID / WIFI_PASS below, flash, the board joins your router
 *    2. On failure it falls back to the open SoftAP "MKS-FOC-Mega";
 *       join that AP and reach 192.168.4.1:3333
 *    3. The actual IP is printed on serial
 *    ⚠ NEVER commit real credentials — keep them local only
 *
 *  Agent command protocol (TCP:3333, one JSON per line, one JSON reply per line)
 *    {"cmd":"ping"}                          -> {"ok":true,"pong":<ms>}
 *    {"cmd":"state"}                         -> {"ok":true,"state":{...}}
 *    {"cmd":"enable"} / {"cmd":"disable"}    -> {"ok":true}
 *    {"cmd":"set_target","value":5.0}        -> {"ok":true,"target":5.0}
 *    {"cmd":"set_mode","mode":"velocity"}    -> velocity|angle|torque
 *    {"cmd":"pid","p":0.05,"i":0.4,"d":0}    -> {"ok":true}
 *    {"cmd":"limit","voltage":6,"current":0.5,"velocity":40} -> {"ok":true}
 *    Telemetry stream (one line every 100 ms, pushed automatically):
 *    {"type":"tele","t":ms,"target":..,"vel":..,"angle":..,"vq":..,"status":".."}
 *    status ∈ ready|disabled|uvlo
 *    Note: the JSON parser is a lightweight string matcher for these fields
 *    only, not a full JSON validator.
 *
 *  USB serial: 115200, keeps the SimpleFOC Commander single-char protocol
 *    (T/L/P/I/D) — SimpleFOCStudio or any serial terminal can tune live.
 *
 *  ⚠⚠ Hard limitation (same as CN13/EN13):
 *    GPIO13 (VIN_MEA) is on ADC2 which dies when WiFi starts => the bus
 *    voltage can only be measured once, before WiFi begins. No run-time UVLO.
 *    Use a current-limited supply.
 *
 *  ⚠ Torque mode: foc_current feedback on this board is a systematic artifact
 *    (reads 3.8 A+ at standstill, see change notes §8/§10), so this example
 *    uses TorqueControlType::voltage only; current sensing is not linked.
 *    set_mode supports velocity/angle/torque; target units rad/s, rad, V.
 *
 *  Wiring: J2 -> motor phases; J1 -> AS5600; main supply 12~24V -> U1
 *
 *  Changes (this example is newly written; no factory counterpart):
 *    1. Dual-core: FOC task pinned to core 1 (1 kHz vTaskDelayUntil tick),
 *       comm task pinned to core 0 (WiFi/TCP/Commander/telemetry)
 *    2. FilteredAS5600 glitch filter (same as CN4/5: drop >0.3 rad single
 *       steps, resync after 200 consecutive bad readings)
 *    3. Voltage torque (foc_current unusable on this board) + per-command
 *       Commander registration
 *    4. WiFi STA with automatic SoftAP fallback; TCP:3333 JSON protocol +
 *       10 Hz telemetry
 *    5. USB Commander compatibility layer kept (Studio can connect)
 *    6. VIN measured once at boot only (ADC2禁区); motor stays disabled on UVLO
 * ============================================================================
 */

#include <SimpleFOC.h>
#include <WiFi.h>

// ===== WiFi config (edit before flashing) ==================================
// WiFi 凭据：本地文件 wifi_secrets.h（gitignore 排除，绝不提交）。
// 不存在时用占位符编译——连接失败会自动回落 SoftAP
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#define WIFI_SSID     "your-ssid"
#define WIFI_PASS     "your-pass"
#endif
#define WIFI_TIMEOUT  15000              // STA connect timeout [ms], then SoftAP fallback
#define SOFTAP_SSID   "MKS-FOC-Mega"     // fallback AP (open)
#define TCP_PORT      3333

// ===== Board constants =====================================================
#define M_EN_PIN      12     // GPIO12 -> M_EN, 10 V gate-driver rail
#define VIN_ADC_PIN   13     // GPIO13 -> VIN_MEA (⚠ ADC2: dead once WiFi is on)
#define VIN_RATIO     8.5f
#define UVLO_V        11.1f
#define POLE_PAIRS    7
#define FOC_CORE      1      // FOC task core
#define COMM_CORE     0      // comm task core
#define FOC_PERIOD_MS 1      // FOC tick 1 ms (≈1 kHz)

// ===== Sensor ==============================================================
// The AS5600 occasionally delivers bad angle readings while the motor PWM is
// running (up to ±0.5 rad per step, measured); the velocity calculation
// amplifies that into spikes -> violent PID correction = jitter. This subclass
// drops single-step readings beyond the threshold (legitimate motion is at
// most ~0.025 rad per cycle, so 0.3 rad has a 12x margin; 200 consecutive bad
// readings force a resync).
class FilteredAS5600 : public MagneticSensorI2C {
public:
    using MagneticSensorI2C::MagneticSensorI2C;
    uint32_t rejects = 0;
    float getSensorAngle() override {
        float raw = MagneticSensorI2C::getSensorAngle();
        if (!primed) { primed = true; last_acc = raw; return raw; }
        float d = raw - last_acc;
        while (d > _PI)  d -= _2PI;                 // whole-revolution wrap is not a jump
        while (d < -_PI) d += _2PI;
        if (fabsf(d) > 0.3f) {
            rejects++;
            if (++consec > 200) { consec = 0; last_acc = raw; return raw; }
            return last_acc;                        // drop the bad reading, keep the last valid one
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

// ===== Motor and driver ====================================================
BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

// ===== Board state =========================================================
bool board_ok   = false;
bool foc_ready  = false;
float vin_boot  = 0.0f;
volatile uint8_t run_status = 0;   // 0=disabled 1=ready 2=uvlo

float get_vin_Volt() {
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

// Power-on self check (called ONCE, before WiFi starts — ADC2 forbidden zone)
bool board_init() {
  Serial.begin(115200);
  _delay(300);
  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW);

  float vin = get_vin_Volt();
  vin_boot = vin;
  Serial.printf("[BOARD] Bus voltage VIN = %.2f V (no further checks once WiFi is on)\r\n", vin);

  if (vin < UVLO_V) {
    Serial.printf("[BOARD] Undervoltage! Need >= %.1f V, motor stays disabled.\r\n", UVLO_V);
    return false;
  }
  return true;
}

// ===== FOC real-time task (core 1, 1 kHz) ==================================
void focTask(void* pv) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    if (foc_ready && run_status == 1) {
      motor.loopFOC();       // inside: sensor.update() + SVPWM
      motor.move();          // velocity/position loop (voltage torque)
    } else {
      motor.disable();
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(FOC_PERIOD_MS));
  }
}

// ===== Lightweight JSON helpers (protocol fields only) =====================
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

// ===== Command dispatch (comm task context, core 0) ========================
// The real-time layer only reads motor floats; this layer only writes —
// 32-bit floats are atomic on the ESP32, no locking required
void handleCmd(const char* line, WiFiClient& cli, bool viaTcp) {
  char cmd[24] = {0};
  char mode[16] = {0};
  float v = 0;

  if (jsonStr(line, "cmd", cmd, sizeof(cmd))) {
    char resp[160];

    if (strcmp(cmd, "ping") == 0) {
      snprintf(resp, sizeof(resp), "{\"ok\":true,\"pong\":%lu,\"status\":\"%s\"}",
               (unsigned long)millis(), run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled"));
    } else if (strcmp(cmd, "state") == 0) {
      snprintf(resp, sizeof(resp),
               "{\"ok\":true,\"state\":{\"target\":%.3f,\"vel\":%.3f,\"angle\":%.3f,\"vq\":%.3f,"
               "\"status\":\"%s\",\"vin_boot\":%.2f,\"uptime\":%lu,\"foc_ready\":%s,\"core_foc\":%d}}",
               motor.target, motor.shaft_velocity, motor.shaft_angle, motor.voltage.q,
               run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled"),
               vin_boot, (unsigned long)(millis() / 1000), foc_ready ? "true" : "false", FOC_CORE);
    } else if (strcmp(cmd, "enable") == 0) {
      if (foc_ready && run_status == 1) { if (motor.enabled == 0) motor.enable(); snprintf(resp, sizeof(resp), "{\"ok\":true}"); }
      else snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"not ready (foc_ready=%d status=%u)\"}", foc_ready, run_status);
    } else if (strcmp(cmd, "disable") == 0) {
      motor.disable();
      snprintf(resp, sizeof(resp), "{\"ok\":true}");
    } else if (strcmp(cmd, "set_target") == 0) {
      if (!jsonNum(line, "value", &v)) { snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"missing value\"}"); }
      else {
        motor.target = v;
        if (motor.enabled == 0 && foc_ready && run_status == 1) motor.enable();
        snprintf(resp, sizeof(resp), "{\"ok\":true,\"target\":%.3f}", motor.target);
      }
    } else if (strcmp(cmd, "set_mode") == 0) {
      if (!jsonStr(line, "mode", mode, sizeof(mode))) { snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"missing mode\"}"); }
      else if (strcmp(mode, "velocity") == 0)      { motor.controller = MotionControlType::velocity; snprintf(resp, sizeof(resp), "{\"ok\":true,\"mode\":\"velocity\"}"); }
      else if (strcmp(mode, "angle") == 0)         { motor.controller = MotionControlType::angle;    snprintf(resp, sizeof(resp), "{\"ok\":true,\"mode\":\"angle\"}"); }
      else if (strcmp(mode, "torque") == 0)        { motor.controller = MotionControlType::torque;   snprintf(resp, sizeof(resp), "{\"ok\":true,\"mode\":\"torque\"}"); }
      else snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"mode must be velocity|angle|torque\"}");
    } else if (strcmp(cmd, "pid") == 0) {
      float p = 0, i = 0, d = 0;
      if (jsonNum(line, "p", &p)) motor.PID_velocity.P = p;
      if (jsonNum(line, "i", &i)) motor.PID_velocity.I = i;
      if (jsonNum(line, "d", &d)) motor.PID_velocity.D = d;
      snprintf(resp, sizeof(resp), "{\"ok\":true,\"p\":%.4f,\"i\":%.4f,\"d\":%.4f}",
               motor.PID_velocity.P, motor.PID_velocity.I, motor.PID_velocity.D);
    } else if (strcmp(cmd, "limit") == 0) {
      float l = 0;
      if (jsonNum(line, "voltage", &l))  motor.voltage_limit  = l;
      if (jsonNum(line, "current", &l))  motor.current_limit  = l;
      if (jsonNum(line, "velocity", &l)) motor.velocity_limit = l;
      snprintf(resp, sizeof(resp), "{\"ok\":true,\"voltage\":%.2f,\"current\":%.2f,\"velocity\":%.1f}",
               motor.voltage_limit, motor.current_limit, motor.velocity_limit);
    } else {
      snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"unknown cmd\"}");
    }

    if (viaTcp) cli.println(resp);
    else        Serial.println(resp);
    return;
  }

  if (!viaTcp) Serial.println("{\"ok\":false,\"error\":\"expect JSON line, see header\"}");
}

// ===== Comm task (core 0: WiFi + TCP + telemetry + USB Commander) ==========
WiFiServer server(TCP_PORT);
WiFiClient client;
Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&motor.target, cmd); }
void doLimit(char* cmd)  { command.scalar(&motor.voltage_limit, cmd); }
void doP(char* cmd)      { command.scalar(&motor.PID_velocity.P, cmd); }
void doI(char* cmd)      { command.scalar(&motor.PID_velocity.I, cmd); }
void doD(char* cmd)      { command.scalar(&motor.PID_velocity.D, cmd); }

void commTask(void* pv) {
  // ---- WiFi: STA first, SoftAP fallback ----
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[NET] connecting %s", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_TIMEOUT) {
    delay(300);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\r\n[NET] STA OK, IP = %s\r\n", WiFi.localIP().toString().c_str());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(SOFTAP_SSID);
    Serial.printf("\r\n[NET] STA failed -> SoftAP \"%s\", IP = %s\r\n",
                  SOFTAP_SSID, WiFi.softAPIP().toString().c_str());
  }
  server.begin();
  server.setNoDelay(true);
  Serial.printf("[NET] TCP:%d listening (one JSON command per line; telemetry pushed at 10 Hz)\r\n", TCP_PORT);

  command.add('T', doTarget, (char*)"target velocity [rad/s]");
  command.add('L', doLimit,  (char*)"voltage limit [V]");
  command.add('P', doP,      (char*)"velocity PID P");
  command.add('I', doI,      (char*)"velocity PID I");
  command.add('D', doD,      (char*)"velocity PID D");

  uint32_t lastTele = 0;
  char rbuf[192];
  size_t rlen = 0;

  for (;;) {
    // ---- TCP accept (single client) ----
    if (!client || !client.connected()) {
      if (client) client.stop();
      WiFiClient nv = server.accept();
      if (nv) {
        client = nv;
        client.setNoDelay(true);
        rlen = 0;
        client.printf("{\"ok\":true,\"hello\":\"MKS-FOC-Mega\",\"status\":\"%s\"}\r\n",
                      run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled"));
        Serial.println("[NET] agent connected");
      }
    } else {
      // ---- read commands (line-based) ----
      while (client.available() && rlen < sizeof(rbuf) - 1) {
        char ch = client.read();
        if (ch == '\n' || ch == '\r') {
          if (rlen > 0) { rbuf[rlen] = 0; handleCmd(rbuf, client, true); rlen = 0; }
        } else {
          rbuf[rlen++] = ch;
        }
      }
      if (rlen >= sizeof(rbuf) - 1) rlen = 0;   // overflow guard
      if (!client.connected()) { client.stop(); Serial.println("[NET] agent disconnected"); }
    }

    // ---- 10 Hz telemetry stream ----
    if (client && client.connected() && millis() - lastTele >= 100) {
      lastTele = millis();
      client.printf("{\"type\":\"tele\",\"t\":%lu,\"target\":%.3f,\"vel\":%.3f,\"angle\":%.3f,"
                    "\"vq\":%.3f,\"status\":\"%s\"}\r\n",
                    millis(), motor.target, motor.shaft_velocity, motor.shaft_angle,
                    motor.voltage.q,
                    run_status == 1 ? "ready" : (run_status == 2 ? "uvlo" : "disabled"));
    }

    // ---- USB Commander (SimpleFOCStudio / serial terminal layer) ----
    command.run();
    motor.monitor();      // fixed column order: target, voltage_q, voltage_d, current_q, current_d, velocity, angle

    delay(2);             // yield core 0 to the WiFi stack
  }
}

// ===== Init ================================================================
void setup() {
  board_ok = board_init();
  run_status = board_ok ? 0 : 2;          // UVLO -> gated

  // ---- Encoder ----
  I2Cone.begin(19, 18, 400000UL);
  sensor.min_elapsed_time = 0;            // CN8 lesson: avoid stale velocity estimates at 1 kHz
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  // ---- Driver ----
  driver.voltage_power_supply = (vin_boot > 1.0f) ? vin_boot : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // ---- Control mode: voltage torque + velocity loop (foc_current unusable) ----
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller     = MotionControlType::velocity;

  // ---- Velocity PID (2804 gimbal motor tuning, same as CN4) ----
  motor.PID_velocity.P = 0.05;
  motor.PID_velocity.I = 0.4;
  motor.PID_velocity.D = 0;
  motor.LPF_velocity.Tf = 0.03;
  motor.PID_velocity.output_ramp = 300;
  motor.voltage_limit  = 6;               // ★ must stay >= voltage_sensor_align (clamped in init())
  motor.velocity_limit = 40;
  motor.voltage_sensor_align = 6;

  // ---- Monitoring ----
  motor.useMonitoring(Serial);
  motor.monitor_variables  = _MON_TARGET | _MON_VEL | _MON_ANGLE;
  motor.monitor_downsample = 100;

  // ---- Calibration ----
  motor.init();
  motor.disable();                        // BLDCMotor::init() raises M_EN; back to the safe state first
  if (board_ok) {
    motor.enable();                       // SimpleFOC 2.4.0: alignSensor() does not enable the driver
    foc_ready = motor.initFOC();
    motor.disable();
    if (foc_ready) {
      run_status = 1;
      Serial.println("[FOC] Ready.");
    } else {
      Serial.println("[FOC] Encoder direction/zero calibration failed, motor stays disabled");
      run_status = 0;
    }
  } else {
    Serial.println("[BOARD] Undervoltage, initFOC skipped; reset after connecting the main supply");
  }

  // ---- Dual-core task split ----
  xTaskCreatePinnedToCore(focTask,  "focTask",  4096, NULL, 3, NULL, FOC_CORE);   // core 1: real-time FOC
  xTaskCreatePinnedToCore(commTask, "commTask", 8192, NULL, 1, NULL, COMM_CORE);  // core 0: comm

  Serial.println("[SYS] dual-core ready: core1=FOC(1kHz)  core0=WiFi/TCP/Commander");
}

void loop() {
  // all work lives in the two tasks; loopTask idles (core 1, low priority, does not disturb FOC)
  vTaskDelay(pdMS_TO_TICKS(10000));
}
