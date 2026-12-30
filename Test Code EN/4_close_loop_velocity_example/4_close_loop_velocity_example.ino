/*
 * ============================================================================
 *  Example 4: Closed-loop velocity control (FOC + AS5600)
 *  Hardware: MKS ESP32 FOC Mega — M0 channel only
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)
 * ----------------------------------------------------------------------------
 *  Wiring:
 *    J2 -> motor phases A0/B0/C0
 *    J1 -> AS5600 (SCL=GPIO18, SDA=GPIO19)
 *
 *  Serial command: T10 -> closed-loop run at 10 rad/s; the full command set
 *  (T/L/P/I/D/M...) is registered, so SimpleFOCStudio can connect over serial
 *  and tune parameters live
 * ----------------------------------------------------------------------------
 *  Changes vs. the factory original:
 *    1. Supply voltage now measured on GPIO13 (VIN_MEA), no longer hard-coded 12 V
 *    2. Added undervoltage lockout + run-time bus monitoring
 *    3. voltage_limit 12 V -> 5 V: the original equals the whole bus voltage;
 *       on a target step it slams full voltage onto the windings — measured
 *       current spikes to several amperes and a gimbal motor burns in seconds
 *    4. Added the missing motor.monitor(): the original called useMonitoring()
 *       but never monitor(), so the serial port was mute
 *    5. The sensor is refreshed exclusively by loopFOC(), avoiding duplicate
 *       update() calls in the same cycle
 *    6. SimpleFOC 2.4.0 behavior adaptation (2026-12-27):
 *       - motor.enable() is required before initFOC() (alignSensor() does not
 *         enable the driver itself)
 *       - voltage_sensor_align raised to 6 V (3 V alignment was too weak and
 *         the zero calibration was inaccurate)
 *    7. Commander 2.4.0 only has add(char, callback): T/L/P/I/D registered
 *       one by one; the motor.enable() in loop() must be guarded (enable
 *       resets all PID integrators, see BLDCMotor::enable)
 *    8. Added the FilteredAS5600 glitch filter (drops single-step jumps
 *       >0.3 rad, force-resynchronizes after 200 consecutive bad readings),
 *       fixing the occasional jitter at standstill with T0 (together with
 *       setting the magnet gap to the 1-2 mm spec)
 * ----------------------------------------------------------------------------
 *  PID notes (tuned for a 2804 gimbal motor; retune for any other motor):
 *    Higher P = faster response, too much = whining/chatter; I removes the
 *    steady-state error, too much = overshoot.
 *    Tuning order: set I to 0, raise P until critical oscillation, back off to
 *    50~70%, then add I.
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== Board constants =====================================================
#define M_EN_PIN     12     // GPIO12 -> M_EN, 10 V gate-driver rail
#define VIN_ADC_PIN  13     // GPIO13 -> VIN_MEA, divider ratio 8.5
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f
#define POLE_PAIRS   7

// ===== Sensor ==============================================================
// The AS5600 occasionally delivers bad angle readings while the motor PWM is
// running (up to ±0.5 rad in one step, measured); the velocity calculation
// amplifies that into ±800 rad/s spikes -> violent PID correction = jitter.
// This subclass drops single-step readings beyond the threshold
// (legitimate motion is at most ~0.025 rad per cycle, so the 0.3 rad limit
// has a 12x margin; 200 consecutive bad readings force a resync)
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

// ===== Target velocity and commands =======================================
float target_velocity = 0;                      // [rad/s]

Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_velocity, cmd); }
void doLimit(char* cmd)  { command.scalar(&motor.voltage_limit, cmd); }
void doP(char* cmd)      { command.scalar(&motor.PID_velocity.P, cmd); }
void doI(char* cmd)      { command.scalar(&motor.PID_velocity.I, cmd); }
void doD(char* cmd)      { command.scalar(&motor.PID_velocity.D, cmd); }

void setup() {
  board_ok = board_init();

  // ---- Encoder ----
  I2Cone.begin(19, 18, 400000UL);               // SDA=19, SCL=18
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  // ---- Driver ----
  float vin = get_vin_Volt();
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // ---- FOC and motion control mode ----
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller     = MotionControlType::velocity;

  // ---- Velocity PI ----
  motor.PID_velocity.P = 0.05;
  motor.PID_velocity.I = 0.4;                   // too much I worsens low-speed stick-slip jitter (windup -> breakaway -> overshoot loop)
  motor.PID_velocity.D = 0;
  motor.LPF_velocity.Tf = 0.03;                 // velocity low-pass to suppress encoder noise (for stick-slip: larger Tf = smoother)
  motor.PID_velocity.output_ramp = 300;         // [V/s] output slew limit; gentler at the breakaway moment
  // ---- Limits ----
  motor.voltage_limit  = 5;                     // [V] the original 12 V was overdriven, see the file header
  motor.velocity_limit = 40;                    // [rad/s]
  motor.voltage_sensor_align = 6;               // [V] 3 V alignment was too weak and the zero was inaccurate; 6 V is more reliable

  // ---- Serial monitoring ----
  // Monitor column order is fixed by SimpleFOC: target, voltage_q, voltage_d,
  // current_q, current_d, velocity, angle (velocity comes BEFORE angle!)
  motor.useMonitoring(Serial);
  motor.monitor_variables  = _MON_TARGET | _MON_VEL | _MON_ANGLE;
  motor.monitor_downsample = 50;

  // ---- Init ----
  motor.init();
  motor.disable();                              // BLDCMotor::init() turns M_EN on; back to the safe state first
  if (board_ok) {
    motor.enable();                             // SimpleFOC 2.4.0: alignSensor() does not enable the driver; the 10 V rail must be on before alignment
    foc_ready = motor.initFOC();                // needs the 10 V driver rail; check the calibration result
    motor.disable();
    if (!foc_ready) {
      Serial.println("[FOC] Encoder direction/zero calibration failed, motor stays disabled");
    }
  } else {
    Serial.println("[BOARD] Undervoltage, initFOC skipped; reset after connecting the main supply");
  }

  // SimpleFOC 2.4.0 removed whole-motor add(motor) registration; register one by one:
  command.add('T', doTarget, (char*)"target velocity [rad/s]");
  command.add('L', doLimit,  (char*)"voltage limit [V]");
  command.add('P', doP,      (char*)"velocity PID P");
  command.add('I', doI,      (char*)"velocity PID I");
  command.add('D', doD,      (char*)"velocity PID D");

  Serial.println(F("Motor ready. Input T<value> to set velocity."));
}

void loop() {
  // Undervoltage protection: shut the power stage down and stay here (serial status still works)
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
  // ⚠ enable() resets all PID integrators (BLDCMotor.cpp) — never call it
  //   every loop, or the I term stays zero and the controller degrades to
  //   pure P with too little low-speed torque to spin
  if (motor.enabled == 0) motor.enable();
  motor.loopFOC();
  motor.move(target_velocity);

  command.run();
  motor.monitor();
}
