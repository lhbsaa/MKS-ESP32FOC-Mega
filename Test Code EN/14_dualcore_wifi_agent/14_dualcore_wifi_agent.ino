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
 *    are parsed in the comm task).
 *
 *  Why not the official hw_timer ISR approach?
 *    The SimpleFOC docs run loopFOC() inside a timer ISR, but this board's
 *    AS5600 encoder is on I²C (one read takes ~100-200 µs) and I²C drivers
 *    must not run in interrupt context. A pinned-task approach (this example)
 *    reads I²C legally in task context while still isolating FOC (core 1)
 *    from the WiFi/BT stack (core 0).
 *
 *  WiFi connection:
 *    1. Credentials live in a local wifi_secrets.h ( #define WIFI_SSID / WIFI_PASS;
 *       gitignored, never commit). Without that file the placeholders below are
 *       used and the board falls back to SoftAP.
 *    2. On failure it falls back to the open SoftAP "MKS-FOC-Mega";
 *       join that AP and reach 192.168.4.1:3333
 *    3. The actual IP is printed on serial; dropped STA links retry every 15 s
 *
 *  Browser console: open http://<board-ip>:3333/ in Edge/Chrome
 *    - First line is sniffed for HTTP: GET / serves the embedded console page
 *      (readouts / speed-tracking chart / enable / e-stop / mode / PID / limits / log)
 *    - GET /state returns the state JSON; GET /cmd?name=..&k=v.. runs a command
 *      (generic query string -> JSON command line)
 *    - 4 connection slots: replies release their slot immediately; browser
 *      preconnect sockets idle for 3 s are evicted; agent slots persist
 *
 *  Agent command protocol (TCP:3333, one JSON per line, one JSON reply per line)
 *    {"cmd":"ping"}                          -> {"ok":true,"pong":<ms>}
 *    {"cmd":"state"}                         -> {"ok":true,"state":{...}}
 *    {"cmd":"enable"} / {"cmd":"disable"}    -> {"ok":true}
 *    {"cmd":"set_target","value":5.0}        -> {"ok":true,"target":5.0}
 *    {"cmd":"set_mode","mode":"velocity"}    -> velocity|angle|torque
 *    {"cmd":"pid","p":0.2,"i":4.0,"d":0.001}   -> {"ok":true}
 *    {"cmd":"limit","voltage":6,"current":0.5,"velocity":40} -> {"ok":true}
 *    state fields: target/vel/angle/vq/enabled/mode/p/i/d/vlim/velmax/
 *                  status/vin_boot/uptime/foc_ready/core_foc
 *    Telemetry stream (one line every 100 ms, pushed automatically):
 *    {"type":"tele","t":ms,"target":..,"vel":..,"angle":..,"vq":..,"en":true,"status":".."}
 *    status ∈ ready|disabled|uvlo
 *    Note: the JSON parser is a lightweight string matcher for these fields
 *    only, not a full JSON validator.
 *
 *  USB serial: 115200, keeps the SimpleFOC Commander single-char protocol
 *    (T/L/P/I/D) — SimpleFOCStudio or any serial terminal can tune live.
 *
 *  ⚠⚠ Hard limitation (same as CN13):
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
 *       10 Hz telemetry; browser console + WiFi auto-reconnect
 *    5. USB Commander compatibility layer kept (Studio can connect)
 *    6. VIN measured once at boot only (ADC2 forbidden zone); motor stays
 *       disabled on UVLO
 * ============================================================================
 */

#include <SimpleFOC.h>
#include <WiFi.h>

// ===== WiFi config (edit before flashing) ==================================
// Credentials live in the local wifi_secrets.h (gitignored, never commit).
// Without it the placeholders compile and the board falls back to SoftAP.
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

// ---- Status string helpers (shared by TCP protocol and HTTP) ----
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

// ---- Build the state JSON (shared by TCP protocol and HTTP) ----
// Fields: target/vel/angle/vq, output enabled, mode, PID, limits, status,
//         boot bus voltage, uptime seconds, calibration flag, FOC core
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

// ---- Query string -> internal JSON command line (HTTP /cmd?name=xxx&k=v&...) ----
// name= becomes the command; every other key/value lands in the JSON as-is:
// pure numbers (digits, '.', sign) are emitted as numbers, everything else as strings.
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

// ---- Browser console (served on HTTP GET /; every action goes through /cmd?name=..&k=v) ----
// Layout: readouts (speed/target/angle/Vq) + speed tracking chart (canvas, last 30 s)
//         + run control / motion / PID / limits + command log.
// Fully embedded (no external fonts/CDN) so it also works on the offline SoftAP.
// State polling 400 ms (4 slots, each used and released immediately).
const char CONTROL_PAGE[] PROGMEM = R"rawliteral(<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>MKS FOC Mega Console</title>
<style>
:root{--bg:#0d1113;--panel:#151b1e;--line:#273137;--txt:#e8eef2;--dim:#8896a0;--amber:#f5a524;--green:#3ddc97;--red:#ff5252}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--txt);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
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
  <h1>MKS ESP32 FOC Mega<span>dual-core console</span></h1>
  <span id="pill" class="pill off">Connecting…</span>
  <span id="enpill" class="pill">Output --</span>
  <span class="spacer"></span>
  <span id="up" class="up">Uptime --</span>
</header>
<section class="grid">
  <div class="card vel"><h2>Actual speed</h2><div class="num"><span id="v-vel">--</span><small>rad/s</small></div></div>
  <div class="card tgt"><h2>Target</h2><div class="num"><span id="v-tgt">--</span><small id="u-tgt">rad/s</small></div></div>
  <div class="card"><h2>Angle</h2><div class="num"><span id="v-ang">--</span><small>rad</small></div></div>
  <div class="card"><h2>Vq voltage</h2><div class="num"><span id="v-vq">--</span><small>V</small></div></div>
</section>
<section class="card chart">
  <div class="head"><h2>Speed tracking · last 30 s</h2>
    <div class="legend"><span class="t"><i></i>Target</span><span class="v"><i></i>Actual</span></div></div>
  <canvas id="cv"></canvas>
</section>
<section class="cols">
  <div class="card">
    <h2>Run control</h2>
    <div class="row">
      <button class="go" onclick="cmd('enable')">Enable output</button>
      <button onclick="cmd('set_target',{value:0})">Stop (target 0)</button>
      <button class="estop" onclick="estop()">E-STOP</button>
    </div>
    <div class="row"><span class="up">E-stop = target 0 and driver output off</span></div>
  </div>
  <div class="card">
    <h2>Motion</h2>
    <div class="row">
      <label>Mode <select id="mode" onchange="modeChanged()">
        <option value="velocity">Velocity rad/s</option><option value="angle">Position rad</option><option value="torque">Voltage torque V</option>
      </select></label>
      <label>Target <input id="target" type="number" step="any" value="2"></label>
      <button class="go" onclick="applyMotion()">Apply</button>
    </div>
  </div>
  <div class="card">
    <h2>Velocity PID</h2>
    <div class="row">
      <label>P <input id="kp" type="number" step="any"></label>
      <label>I <input id="ki" type="number" step="any"></label>
      <label>D <input id="kd" type="number" step="any"></label>
      <button onclick="applyPid()">Apply</button>
    </div>
  </div>
  <div class="card">
    <h2>Limits</h2>
    <div class="row">
      <label>Voltage <input id="vlim" type="number" step="0.1" min="0" max="24"> V</label>
      <label>Speed limit <input id="velmax" type="number" step="1" min="0"> rad/s</label>
      <button onclick="applyLimit()">Apply</button>
    </div>
  </div>
</section>
<section class="card warn" style="margin-top:10px">
  ⚠ No run-time undervoltage protection once WiFi is on (VIN sampled once at boot) — use a current-limited supply. foc_current is unusable on this board; torque is voltage-mode, Iq readings are not trustworthy (see change notes).
</section>
<section class="card" style="margin-top:10px">
  <h2>Command log</h2><div id="log" class="log"></div>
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
  }).catch(function(){log(name+' → request failed',false)}).then(refresh);
}
function estop(){return cmd('set_target',{value:0}).then(function(){return cmd('disable')})}
function modeChanged(){modeDirty=true;$('u-tgt').textContent=UNIT[$('mode').value]||''}
function applyMotion(){
  var mode=$('mode').value, v=parseFloat($('target').value);
  if(!isFinite(v)){log('Target value invalid',false);return}
  modeDirty=false;
  cmd('set_mode',{mode:mode}).then(function(){return cmd('set_target',{value:v})});
}
function applyPid(){
  var p=parseFloat($('kp').value), i=parseFloat($('ki').value), d=parseFloat($('kd').value);
  if(!(isFinite(p)&&isFinite(i)&&isFinite(d))){log('PID value invalid',false);return}
  cmd('pid',{p:p,i:i,d:d});
}
function applyLimit(){
  var v=parseFloat($('vlim').value), vm=parseFloat($('velmax').value);
  if(!(isFinite(v)&&isFinite(vm))){log('Limit value invalid',false);return}
  cmd('limit',{voltage:v,velocity:vm});
}
function render(s){
  var pill=$('pill'), m={ready:['Ready','ready'],disabled:['Disabled','warn'],uvlo:['UVLO','bad']}[s.status]||[s.status||'?','off'];
  pill.className='pill '+m[1]; pill.textContent=m[0];
  var en=$('enpill'); en.className='pill '+(s.enabled?'ready':'warn'); en.textContent=s.enabled?'Output enabled':'Output off';
  $('up').textContent='Uptime '+s.uptime+' s';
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
    if(fails>=2){var p=$('pill'); p.className='pill off'; p.textContent='Offline (retrying)'}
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
log('Console loaded',true);
loop();
</script></body></html>)rawliteral";

// ---- HTTP reply: GET / console page; GET /state status; GET /cmd?name=..&k=v command ----
// Every reply closes the connection right away (HTTP is stateless) so browsers
// never hold the agent slot.
void execCmd(const char* line, char* resp, size_t respLen);   // forward declaration: defined below

void httpServe(const char* path, WiFiClient& cli) {
  if (strncmp(path, "/state", 6) == 0) {
    char st[384]; buildStateJson(st, sizeof(st));
    char body[448]; snprintf(body, sizeof(body), "{\"ok\":true,\"state\":%s}", st);
    cli.printf("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: %d\r\n\r\n%s",
               (int)strlen(body), body);
  } else if (strncmp(path, "/cmd", 4) == 0) {
    // /cmd?name=set_target&value=2 -> generic conversion: name= is the command, other pairs go into JSON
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

// Execute a command and build the JSON reply (only touches motor state and resp; caller picks the channel)
void execCmd(const char* line, char* resp, size_t respLen) {
  char cmd[24] = {0};
  char mode[16] = {0};
  float v = 0;

  if (jsonStr(line, "cmd", cmd, sizeof(cmd))) {

    if (strcmp(cmd, "ping") == 0) {
      snprintf(resp, respLen, "{\"ok\":true,\"pong\":%lu,\"status\":\"%s\"}",
               (unsigned long)millis(), runStatusStr());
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

// Thin wrapper: pick the output channel (TCP / serial)
void handleCmd(const char* line, WiFiClient& cli, bool viaTcp) {
  char resp[448];
  execCmd(line, resp, sizeof(resp));
  if (viaTcp) cli.println(resp);
  else        Serial.println(resp);
}

// ===== Comm task (core 0: WiFi + TCP + telemetry + USB Commander) ==========
// ---- Multi-connection slots ----
// A single slot gets starved by browser idle preconnects (Edge keeps 2 ESTABLISHED
// idle sockets; during the old 60 s eviction window both console polling and the
// agent time out). MAX_SLOTS slots instead:
//   - HTTP requests: answered and slot released immediately
//   - preconnect / half-open sockets with no bytes: evicted after 3 s idle
//   - agent connections: kept after the first-line handshake; telemetry only
//     goes to handshaken agent slots
#define MAX_SLOTS    4
#define PRE_IDLE_MS  3000            // idle eviction for un-handshaken sockets [ms]
struct ClientSlot {
  WiFiClient cli;
  bool active = false;
  bool first = true;                 // no valid command yet (agent handshake pending)
  uint32_t lastRx = 0;               // timestamp of the last received byte
  size_t rlen = 0;
  char rbuf[192];
};
ClientSlot slots[MAX_SLOTS];
WiFiServer server(TCP_PORT);

// Close a slot: ⚠ ESP32 pitfall: after stop(), connected() may still return true
// briefly; assign a fresh object to really free the slot (otherwise the next
// connection queues and times out).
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
  // ---- WiFi: STA first, SoftAP fallback; auto-reconnect while running ----
  bool sta_mode = true;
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
    sta_mode = false;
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

  for (;;) {
    // ---- disconnect cleanup + accept new connections into free slots (up to MAX_SLOTS) ----
    for (int i = 0; i < MAX_SLOTS; i++) {
      if (slots[i].active && !slots[i].cli.connected()) {
        Serial.println("[NET] client disconnected");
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
      lastTele = millis();            // reset telemetry tick: keeps the previous tele line out of the fresh connection
      Serial.println("[NET] client connected");
    }

    // ---- read commands per slot (line based; first line sniffed for HTTP browser requests) ----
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
              // Browser/HTTP client: reply (console page or JSON) then close right away, freeing the slot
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
              Serial.println("[NET] agent connected");
              s.first = false;
              lastTele = millis();    // telemetry tick starts only after the handshake
            }
            handleCmd(s.rbuf, s.cli, true);
            s.rlen = 0;
          }
        } else {
          s.rbuf[s.rlen++] = ch;
        }
      }
      if (!s.active) continue;
      if (s.rlen >= sizeof(s.rbuf) - 1) s.rlen = 0;   // overflow guard
      // ---- evict un-handshaken idle sockets: browser preconnect / half-open, 3 s without data ----
      if (s.first && millis() - s.lastRx > PRE_IDLE_MS) {
        Serial.println("[NET] idle connection evicted (3s without command)");
        closeSlot(i);
      }
    }

    // ---- 10 Hz telemetry stream (only to handshaken agent slots, so it never pollutes a fresh connection) ----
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

    // ---- USB Commander (SimpleFOCStudio / serial terminal layer) ----
    command.run();
    motor.monitor();      // fixed column order: target, voltage_q, voltage_d, current_q, current_d, velocity, angle

    // ---- WiFi auto-reconnect (STA mode) ----
    if (sta_mode && WiFi.status() != WL_CONNECTED) {
      Serial.println("[NET] WiFi dropped, reconnecting...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      uint32_t tr = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - tr < WIFI_TIMEOUT) {
        delay(300);
        Serial.print(".");
      }
      if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("\r\n[NET] reconnected, IP = %s\r\n", WiFi.localIP().toString().c_str());
      } else {
        Serial.println("\r\n[NET] reconnect failed, retry in 15s (FOC and serial unaffected)");
      }
    }

    delay(2);             // yield core 0 to the WiFi stack
  }
}

// ===== Init ================================================================
void setup() {
  board_ok = board_init();
  run_status = board_ok ? 0 : 2;          // UVLO -> gated

  // ---- Encoder ----
  I2Cone.begin(19, 18, 400000UL);
  sensor.min_elapsed_time = 0.005f;       // velocity window 5 ms: AS5600 is 12-bit (1 LSB/ms ~ 1.5 rad/s quantization noise); 200 Hz updates are plenty for the velocity loop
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

  // ---- Velocity PID (bench-tuned 2026-12-30: old 0.05/0.4/0 gave speed ripple sd~0.76 rad/s at
  //      1.5 rad/s; tuned sd~0.2 rad/s, stable from 0.5 to 20 rad/s; see change notes addendum 4) ----
  motor.PID_velocity.P = 0.2;
  motor.PID_velocity.I = 4.0;
  motor.PID_velocity.D = 0.001;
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
