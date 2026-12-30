/* ============================================================================
 *  Example 11 — Closed-loop velocity control (foc_current experiment)
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)     Hardware: MKS ESP32 FOC Mega + MKS AS5600
 * ----------------------------------------------------------------------------
 *  Purpose:
 *    Experiment with FOC current-loop velocity control (the counterpart of
 *    Example 4, which uses voltage torque). The on-board INA240 measures
 *    bipolar (REF mid-point ~1.68 V), but sampling is non-synchronous ADC
 *    with ±2~3 A single-shot noise — good for verifying the chain and
 *    low-current unloaded runs, not for precise bidirectional current
 *    control or product-grade overcurrent protection.
 *
 *  Wiring:
 *    Motor phases -> J2 (A/B sampled through 10 mΩ shunts, C reconstructed
 *    from Ia+Ib+Ic=0); AS5600 -> J1; main supply 12~24V -> U1
 *
 *  Serial commands (115200, full command tree):
 *    A0.5     M0 target velocity 0.5 rad/s
 *    AM       enter the motor sub-menu to change P/I/D, limits, control
 *             mode (type ? to list everything)
 *
 *  Serial output: one line every 20 loops: target, velocity, angle, Iq
 *    Note SimpleFOC's fixed monitor column order: target, voltage_q,
 *    voltage_d, current_q, current_d, velocity, angle — velocity comes
 *    BEFORE angle, don't misalign your parser!
 *
 *  Changes vs. the factory original (this sketch has no CN-group twin;
 *  the CN11 in Test Code CN is its Chinese mirror — full details in
 *  Test Code EN\修改说明.md):
 *    1. **Added board_check()**: the factory only declared the
 *       UNDERVOLTAGE_THRES constant but never checked it, so the motor
 *       stayed powered with a sagging bus
 *    2. **Added motor.monitor()**: the factory set monitor_downsample = 0
 *       (0 = OFF in SimpleFOC) and never called monitor(), so monitoring
 *       was dead
 *    3. monitor_downsample 0 -> 20, monitored variables now include Iq
 *    4. Renamed motor1/driver1/sensor1/current_sense1 -> no suffix
 *       (single motor on this board; the factory was derived from a
 *       dual-motor example)
 *    5. Header "MKS ESP32 FOC PLUS" -> Mega
 *    6. Current gain sign kept at +1, with the measured calibration note
 *    7. Bound current_sense to the driver, reconstructed phase C, and
 *       checked the initFOC result
 *    8. board_init() made non-blocking; board_check() re-checks every
 *       200 ms and tracks the modulation ratio
 *    9. Added the bus-voltage gate around initFOC()
 *    10. SimpleFOC 2.4.0 adaptation: motor.enable() before initFOC();
 *        Commander per-command registration (A command + command.motor
 *        passthrough); the enable() in loop() must be guarded (enable
 *        resets all PID integrators)
 *
 *  ⚠ Warnings
 *    · The current sense is bipolar (REF mid-point ~1.68 V; the earlier
 *      "REF grounded, unipolar" claim did not match measurement), range
 *      about ±3.2 A; single-shot noise ±2~3 A — read trends/averages
 *    · Keep current_limit at or below 3 A (range ±3.2 A), otherwise the
 *      current loop saturates and fails
 *    · foc_current tends to run away on this board's noise (self-spin /
 *      torque dead, bench-tested; see Test Code EN\修改说明.md). If that
 *      happens, switch to voltage torque TorqueControlType::voltage
 *    · First run: set current_limit to 0.3~0.5 A and use a current-limited supply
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
#define AMP_GAIN      50.0f  // INA240A2 fixed gain 50 V/V => sensitivity 0.5 V/A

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

/* ---- Motor and driver ---- */
BLDCMotor      motor  = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

/* ---- Encoder: AS5600 on J1 ---- */
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);

/* ---- Inline current sensing: phase A GPIO39, phase B GPIO36, phase C
 *      reconstructed via Kirchhoff's law ---- */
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

/* ---- Commands: command.motor() provides the full parameter tree ---- */
Commander command = Commander(Serial);
void doMotor(char* cmd) { command.motor(&motor, cmd); }

void setup() {
  bool ok = board_init();

  /* Encoder */
  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  /* Driver: the bus voltage must be the measured value, otherwise the SVPWM
   * duty-cycle conversion is wrong */
  driver.voltage_power_supply = ok ? get_vin_Volt() : VIN_FALLBACK;
  driver.init();
  motor.linkDriver(&driver);

  /* ---- Current sensing ---- */
  current_sense.linkDriver(&driver);
  current_ok = current_sense.init();

  /* Gain sign: both INA240s on this board are non-inverting, start with +1.
   * If the measured torque direction is reversed, or Iq is always negative -> change to
   *     current_sense.gain_a *= -1;
   *     current_sense.gain_b *= -1;
   */
  current_sense.gain_a *= 1;
  current_sense.gain_b *= 1;

  motor.linkCurrentSense(&current_sense);

  /* ---- Control loops ---- */
  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller        = MotionControlType::velocity;

  /* Alignment voltage; 5 V is safe on any 12~24 V bus */
  motor.voltage_sensor_align = 6;

  /* Current-loop PID: tune q/d separately; a large I is normal (high
   * current-loop bandwidth) */
  motor.PID_current_q.P = 1;
  motor.PID_current_q.I = 500;
  motor.PID_current_d.P = 1;
  motor.PID_current_d.I = 500;
  motor.LPF_current_q.Tf = 0.002;   // 2 ms
  motor.LPF_current_d.Tf = 0.002;

  /* Velocity-loop PID (outer loop) */
  motor.PID_velocity.P = 0.021;
  motor.PID_velocity.I = 0.12;
  motor.PID_velocity.D = 0;

  /* Limits: current_limit caps the q/d axis current [A], voltage_limit caps
   * the vector voltage [V] */
  motor.current_limit = 0.5;   // [A] 0.3~0.5 recommended for the first run
  motor.voltage_limit = 6;     // [V] (was 0.5 - clamped the align voltage, see 2026-12-30 notes)
  motor.velocity_limit = 20;   // [rad/s]

  /* ---- Serial monitoring ---- */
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

  Serial.println("Motor ready (single M0, current loop)");
  Serial.println("Send A<value> to set the target velocity [rad/s]; type AM for the parameter tree");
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

  motor.loopFOC();     // inside: sensor.update() + current sampling + SVPWM
  motor.move();        // velocity loop -> current loop
  motor.monitor();
  command.run();
}
