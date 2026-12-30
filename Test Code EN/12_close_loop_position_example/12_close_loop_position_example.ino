/* ============================================================================
 *  Example 12 — Closed-loop position control (foc_current experiment)
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)     Hardware: MKS ESP32 FOC Mega + MKS AS5600
 * ----------------------------------------------------------------------------
 *  Purpose:
 *    Current loop + position loop: angle P -> velocity PI -> q/d current
 *    (the counterpart of Example 5, which uses voltage torque).
 *    The on-board INA240 measures bipolar (REF mid-point ~1.68 V), but
 *    non-synchronous sampling has ±2~3 A noise — good for verifying the
 *    chain and low-current unloaded runs, not for precise bidirectional
 *    current control.
 *
 *  Wiring:
 *    Motor phases -> J2; AS5600 -> J1; main supply 12~24V -> U1
 *
 *  Serial commands (115200):
 *    A3.14    move to 180° (radians)
 *    AM       enter the motor parameter tree (type ? to list everything)
 *
 *  Serial output: one line every 20 loops: target, velocity, angle, Iq
 *    Note SimpleFOC's fixed monitor column order: target, voltage_q,
 *    voltage_d, current_q, current_d, velocity, angle — velocity comes
 *    BEFORE angle, don't misalign your parser!
 *
 *  Changes vs. the factory original (this sketch has no CN-group twin;
 *  the CN12 in Test Code CN is its Chinese mirror — full details in
 *  Test Code EN\修改说明.md):
 *    1. **Added board_check()** (the factory only declared the undervoltage
 *       constant, never checked it)
 *    2. **Added motor.monitor()** (the factory set monitor_downsample = 0 =
 *       OFF and never called it)
 *    3. monitor_downsample 0 -> 20, monitored variables now include Iq
 *    4. Renamed motor1 etc. -> no suffix (single motor on this board)
 *    5. Header "MKS ESP32 FOC PLUS" -> Mega
 *    6. Bound current_sense to the driver, with phase-sequence/direction alignment
 *    7. Removed the duplicated _delay(1000) in setup() (the factory wrote it
 *       twice, a 2 s wait for nothing)
 *    8. Documented the relation between current_limit / voltage_limit and the
 *       ADC range (bipolar ±3.2 A)
 *    9. board_init() made non-blocking; board_check() re-checks every 200 ms
 *       and tracks the modulation ratio
 *    10. SimpleFOC 2.4.0 adaptation: motor.enable() before initFOC(); Commander
 *        per-command registration (A command + command.motor passthrough); the
 *        enable() in loop() must be guarded (it resets the PID integrators)
 *
 *  ⚠ Warnings
 *    · P_angle.P = 20 is on the high side; if it chatters, drop to 10 first
 *    · The current sense is bipolar (REF mid-point 1.68 V), range about ±3.2 A;
 *      non-synchronous sampling noise ±2~3 A
 *    · foc_current tends to run away on this board's noise (self-spin /
 *      torque dead, bench-tested; see Test Code EN\修改说明.md). If that
 *      happens, switch to voltage torque TorqueControlType::voltage
 *    · First run on a current-limited supply, current_limit at 0.5 A
 * ==========================================================================*/

#include <SimpleFOC.h>

/* ==================== Board common layer (MKS ESP32 FOC Mega) ============== */
#define M_EN_PIN      12     // GPIO12 -> M_EN -> BL9342 EN, controls the 10 V gate-driver rail
#define VIN_ADC_PIN   13     // GPIO13 -> VIN_MEA
#define VIN_RATIO     8.5f   // divider ratio
#define UVLO_V        11.1f  // undervoltage threshold [V]
#define POLE_PAIRS    7      // ★ pole pairs
#define VIN_FALLBACK  12.0f
#define SHUNT_OHM     0.01f  // R17/R19 = 10 mΩ
#define AMP_GAIN      50.0f  // INA240A2 gain 50 V/V

bool     flag_under_voltage = false;
float    vin_now            = 0.0f;
uint32_t prev_millis        = 0;
bool     current_ok         = false;
bool     foc_ready          = false;

float get_vin_Volt() {
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

bool board_init() {
  Serial.begin(115200);
  _delay(300);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW);

  pinMode(32, INPUT_PULLUP);
  pinMode(33, INPUT_PULLUP);
  pinMode(25, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  vin_now = get_vin_Volt();
  Serial.printf("[BOOT] Bus voltage %.2f V\n", vin_now);

  if (vin_now <= 1.0f) {
    Serial.println("[WARN] No main supply detected (USB only?); reset after connecting 12~24V");
    return false;
  }
  if (vin_now < UVLO_V) {
    Serial.printf("[WARN] Bus undervoltage (< %.1f V), motor stays disabled\n", UVLO_V);
    return false;
  }
  Serial.println("[BOOT] Bus OK");
  return true;
}

extern BLDCDriver3PWM driver;   // forward declaration: used by board_check() below

bool board_check() {
  uint32_t now = millis();
  if (now - prev_millis < 200) return !flag_under_voltage;
  prev_millis = now;

  vin_now = get_vin_Volt();

  if (vin_now > 1.0f && fabs(vin_now - driver.voltage_power_supply) > 0.3f) {
    driver.voltage_power_supply = vin_now;
  }

  flag_under_voltage = (vin_now < UVLO_V);
  return !flag_under_voltage;
}
/* ==========================================================================*/

BLDCMotor      motor  = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);

class BalancedInlineCurrentSense : public InlineCurrentSense {
 public:
  BalancedInlineCurrentSense(float shunt, float gain, int pinA, int pinB)
      : InlineCurrentSense(shunt, gain, pinA, pinB) {}

  PhaseCurrent_s getPhaseCurrents() override {
    PhaseCurrent_s currents = InlineCurrentSense::getPhaseCurrents();
    currents.c = -currents.a - currents.b;
    return currents;
  }
};

BalancedInlineCurrentSense current_sense(SHUNT_OHM, AMP_GAIN, 39, 36);

Commander command = Commander(Serial);
void doMotor(char* cmd) { command.motor(&motor, cmd); }

void setup() {
  bool ok = board_init();

  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = ok ? get_vin_Volt() : VIN_FALLBACK;
  driver.init();
  motor.linkDriver(&driver);

  /* ---- Current sensing ---- */
  current_sense.linkDriver(&driver);
  current_ok = current_sense.init();
  current_sense.gain_a *= 1;    // if the torque direction is reversed, change both lines to *= -1
  current_sense.gain_b *= 1;

  motor.linkCurrentSense(&current_sense);

  /* ---- Control loops ---- */
  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller        = MotionControlType::angle;

  motor.voltage_sensor_align = 6;

  /* Current loop (inner) */
  motor.PID_current_q.P = 1;
  motor.PID_current_q.I = 500;
  motor.PID_current_d.P = 1;
  motor.PID_current_d.I = 500;
  motor.LPF_current_q.Tf = 0.002;
  motor.LPF_current_d.Tf = 0.002;

  /* Velocity loop (middle) */
  motor.PID_velocity.P = 0.021;
  motor.PID_velocity.I = 0.12;
  motor.PID_velocity.D = 0;

  /* Position loop (outer) */
  motor.P_angle.P = 20;
  motor.P_angle.output_ramp = 1000;   // slew limit on the velocity command to curb overshoot

  /* Limits */
  motor.current_limit  = 0.5;   // [A]
  motor.voltage_limit  = 6;     // [V] (was 0.5 - clamped the align voltage, see 2026-12-30 notes)
  motor.velocity_limit = 20;    // [rad/s]

  motor.useMonitoring(Serial);
  motor.monitor_downsample = 20;   // one line every 20 loops (0 = OFF!)
  motor.monitor_variables  = _MON_TARGET | _MON_VEL | _MON_ANGLE | _MON_CURR_Q;

  motor.init();
  motor.disable();                 // BLDCMotor::init() raises M_EN; back to the safe state first

  if (ok && current_ok) {
    motor.enable();  // SimpleFOC 2.4.0: alignSensor() does not enable the driver; the 10V rail must be on before initFOC
    foc_ready = motor.initFOC();
    motor.disable();
    if (!foc_ready) {
      Serial.println("[ERROR] Encoder or current phase-sequence calibration failed, motor stays disabled");
    }
  } else {
    if (!ok) Serial.println("[WARN] Bus too low, initFOC() skipped; reset after connecting the main supply");
    if (!current_ok) Serial.println("[ERROR] Current sense init failed, motor stays disabled");
  }

  motor.target = 0.0;

  command.add('A', doMotor, (char*)"motor M0");

  Serial.println("Motor ready (single M0, current-loop position control)");
  Serial.println("Send A<value> to set the target angle [rad]; type AM for the parameter tree");
  _delay(1000);
}

void loop() {
  if (!board_check()) {
    motor.disable();
    command.run();
    return;
  }
  if (!foc_ready) {
    motor.disable();
    command.run();
    return;
  }
  if (motor.enabled == 0) motor.enable();

  motor.loopFOC();
  motor.move();
  motor.monitor();
  command.run();
}
