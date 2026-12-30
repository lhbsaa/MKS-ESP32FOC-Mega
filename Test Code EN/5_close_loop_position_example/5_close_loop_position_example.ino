/*
 * ============================================================================
 *  Example 5: Closed-loop position control (FOC + AS5600)
 *  Hardware: MKS ESP32 FOC Mega — M0 channel only
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)
 * ----------------------------------------------------------------------------
 *  Wiring: J2 -> motor phases; J1 -> AS5600 (SCL=18, SDA=19)
 *
 *  Serial command: T3.14 -> move to 180° (radians, multi-turn accumulates,
 *  e.g. T12.56 = 2 revolutions)
 * ----------------------------------------------------------------------------
 *  Changes vs. the factory original:
 *    1. The original loop() printed sensor1.getAngle() but sensor1 was never
 *       defined -> compile error; removed
 *    2. Supply voltage now measured on GPIO13 (VIN_MEA), no longer hard-coded 12 V
 *    3. Added undervoltage lockout + run-time bus monitoring
 *    4. Added the missing motor.monitor() (the original configured it but
 *       never called it; the serial port had no output)
 *    5. Added output_ramp so a target step does not "yank" the rotor
 *    6. The sensor is refreshed exclusively by loopFOC(), avoiding duplicate
 *       update() calls in the same cycle
 *    7. SimpleFOC 2.4.0 behavior adaptation: motor.enable() before initFOC();
 *       Commander registered one by one (T/L/P/I/D); I 6.0 -> 0.4,
 *       voltage_limit 1 -> 5, LPF_velocity.Tf 0.03 (anti-yank / anti stick-slip)
 *    8. Added the FilteredAS5600 glitch filter (T0 hold std 0.002 rad)
 * ----------------------------------------------------------------------------
 *  Tuning hints (2804 gimbal motor):
 *    P_angle.P sets the "position error -> target velocity" ratio; too large
 *    and the whole system oscillates back and forth.
 *    Good feel: after T3.14 the motor accelerates smoothly, arrives, swings
 *    back once slightly and stops.
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== Board constants =====================================================
#define M_EN_PIN     12     // GPIO12 -> M_EN (10 V gate-driver rail)
#define VIN_ADC_PIN  13     // GPIO13 -> VIN_MEA, divider ratio 8.5
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f
#define POLE_PAIRS   7

// ===== Sensor ==============================================================
// The AS5600 occasionally delivers bad angle readings while the motor PWM is
// running (up to ±0.5 rad in one step, measured); the full-turn accumulation
// logic amplifies that into ±2π position jumps -> jitter while moving.
// This subclass drops single-step readings beyond the threshold:
// legitimate motion is at most ~0.025 rad per cycle (40 rad/s @ 1.7 kHz), so
// the 0.3 rad limit has a 12x margin; 200 consecutive bad readings force a
// resync so a sensor failure cannot freeze the angle permanently.
class FilteredAS5600 : public MagneticSensorI2C {
public:
    using MagneticSensorI2C::MagneticSensorI2C;   // inherit constructors (AS5600_I2C config)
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

// ===== Board common functions =============================================
bool board_ok = false;
bool foc_ready = false;

float get_vin_Volt() {
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

bool board_init() {
  Serial.begin(115200);
  _delay(300);
  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW);

  float vin = get_vin_Volt();
  Serial.printf("[BOARD] Bus voltage VIN = %.2f V\r\n", vin);

  if (vin < UVLO_V) {
    Serial.printf("[BOARD] Undervoltage! Need >= %.1f V. Power stage stays off.\r\n", UVLO_V);
    return false;
  }
  // Keep the 10 V rail off; SimpleFOC turns it on after driver/motor init
  return true;
}

bool board_check() {
  static uint32_t t_last = 0;
  if (millis() - t_last < 200) return board_ok;
  t_last = millis();

  float vin = get_vin_Volt();
  if (vin < UVLO_V) {
    if (board_ok) Serial.printf("[BOARD] Undervoltage at run time %.2f V, power stage off\r\n", vin);
    board_ok = false;
    return false;
  }
  board_ok = true;
  if (fabsf(vin - driver.voltage_power_supply) > 0.3f) {
    driver.voltage_power_supply = vin;
  }
  return true;
}

// ===== Target angle and commands ==========================================
float target_angle = 0;                         // [rad]

Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_angle, cmd); }
void doLimit(char* cmd)  { command.scalar(&motor.voltage_limit, cmd); }
void doP(char* cmd)      { command.scalar(&motor.PID_velocity.P, cmd); }
void doI(char* cmd)      { command.scalar(&motor.PID_velocity.I, cmd); }
void doD(char* cmd)      { command.scalar(&motor.PID_velocity.D, cmd); }

void setup() {
  board_ok = board_init();

  // ---- Encoder ----
  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  // ---- Driver ----
  float vin = get_vin_Volt();
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // ---- FOC and mode ----
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller     = MotionControlType::angle;

  // ---- Velocity loop (inner) ----
  motor.PID_velocity.P = 0.05f;                  // retune for any other motor
  motor.PID_velocity.I = 0.4f;                  // too much I (6.0) causes low-speed stick-slip jitter while holding position
  motor.LPF_velocity.Tf = 0.03f;

  // ---- Position loop (outer) ----
  motor.P_angle.P = 20.0f;
  // Rate-limited catch-up on target steps to avoid the "yank"; unit V/s, adjust to taste
  motor.P_angle.output_ramp = 1000.0f;

  // ---- Limits ----
  motor.voltage_limit  = 5.0f;                  // 1 V stalls the move (no headroom at cruise -> jitter); the limit is a cap only, holding current stays small
  motor.velocity_limit = 20.0f;                 // [rad/s]

  // ---- Serial monitoring ----
  // Monitor column order is fixed by SimpleFOC: target, voltage_q, voltage_d,
  // current_q, current_d, velocity, angle (velocity comes BEFORE angle!)
  motor.useMonitoring(Serial);
  motor.monitor_variables  = _MON_TARGET | _MON_ANGLE | _MON_VEL;
  motor.monitor_downsample = 10;                // one line every 10 loops

  // ---- Init ----
  motor.init();
  motor.disable();                              // BLDCMotor::init() turns M_EN on; back to the safe state first
  if (board_ok) {
    motor.enable();                             // SimpleFOC 2.4.0: alignSensor() does not enable the driver; the 10 V rail must be on before alignment
    foc_ready = motor.initFOC();
    motor.disable();
    if (!foc_ready) {
      Serial.println("[FOC] Encoder direction/zero calibration failed, motor stays disabled");
    }
  } else {
    Serial.println("[BOARD] Undervoltage, initFOC skipped; reset after connecting the main supply");
  }

  command.add('T', doTarget, (char*)"target angle [rad]");
  command.add('L', doLimit,  (char*)"voltage limit [V]");
  command.add('P', doP,      (char*)"velocity PID P");
  command.add('I', doI,      (char*)"velocity PID I");
  command.add('D', doD,      (char*)"velocity PID D");

  Serial.println(F("Motor ready. Input T<angle in rad>."));
}

void loop() {
  if (!board_check()) {                 // undervoltage: shut the power stage down and hold
    motor.disable();
    command.run();
    return;
  }
  if (!foc_ready) {
    motor.disable();
    command.run();
    return;
  }
  if (motor.enabled == 0) motor.enable();                       // re-enable after recovery

  motor.loopFOC();
  motor.move(target_angle);

  command.run();
  motor.monitor();
  static uint32_t t_rj = 0;                     // sensor bad-reading counter: print only on change to watch the glitch rate
  if (millis() - t_rj > 2000) {
    t_rj = millis();
    static uint32_t last_rejects = 0;
    if (sensor.rejects != last_rejects) {
      last_rejects = sensor.rejects;
      Serial.printf("[SENSOR] angle rejects = %lu\r\n", sensor.rejects);
    }
  }
}
