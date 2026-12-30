/*
 * ============================================================================
 *  Example 2: Open-loop position control (Open-loop angle)
 *  Hardware: MKS ESP32 FOC Mega — M0 channel only
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)
 * ----------------------------------------------------------------------------
 *  Serial command: "T3.14" -> move to 180° (radians); rests at 0 rad at boot
 * ----------------------------------------------------------------------------
 *  Changes vs. the factory original:
 *    1. The original setup() called "motor1.init();" but motor1 was never
 *       defined -> compile error; removed
 *    2. The original voltage_limit = 12 V (full bus voltage) is dangerous for
 *       gimbal motors: open-loop position "holds" the rotor with a fixed
 *       voltage, and a prolonged stall draws over 1 A and burns the motor.
 *       Changed to 2.0 V on the Mega; fine-tune for your motor.
 *    3. Supply voltage now measured on GPIO13 (VIN_MEA), no longer hard-coded 12 V
 *    4. Added undervoltage lockout and run-time bus monitoring
 *    5. Renamed target_velocity -> target_angle (the original name did not
 *       match what it does)
 *    6. SimpleFOC 2.4.0: open-loop voltage is now applied inside loopFOC(), so
 *       both loopFOC() and move() must run in loop()
 * ----------------------------------------------------------------------------
 *  ⚠ Open-loop position is NOT closed-loop positioning: it just drags the
 *    rotor to an electrical angle and holds it there, with no encoder
 *    feedback — any load change loses the position. For real positioning
 *    accuracy use Example 5.
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== Board constants =====================================================
#define M_EN_PIN     12     // GPIO12 -> M_EN -> BL9342 EN (10 V gate-driver rail)
#define VIN_ADC_PIN  13     // GPIO13 -> VIN_MEA, divider ratio 8.5
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f  // Undervoltage threshold [V]
#define POLE_PAIRS   7      // Pole pairs: change to match your motor (2804 gimbal = 7)

// ===== Motor and driver instances =========================================
BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);   // enable = GPIO12

// ===== Board common functions =============================================
bool board_ok = false;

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

// ===== Target angle and serial commands ===================================
float target_angle = 0;                         // [rad] target angle

Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_angle, cmd); }

void setup() {
  board_ok = board_init();

  float vin = get_vin_Volt();
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // Open-loop position: this voltage is what "holds" the rotor — lower is
  // safer but produces less torque
  motor.voltage_limit  = 2.0f;    // [V]  the original 12 V risks overheating gimbal motors
  motor.velocity_limit = 15.0f;   // [rad/s] max catch-up speed when the target steps

  // Open-loop position mode: the target is an electrical angle
  motor.controller = MotionControlType::angle_openloop;

  motor.init();
  motor.disable();                       // BLDCMotor::init() raises M_EN; back to the safe state first

  // T command: set the target angle (radians)
  command.add('T', doTarget, (char*)"target angle [rad]");

  Serial.println("Motor ready!");
  Serial.println("Set target angle [rad], e.g. T3.14");
  _delay(1000);
}

void loop() {
  if (!board_check()) {                 // undervoltage: shut the power stage down and hold
    motor.disable();
    command.run();
    return;
  }
  if (motor.enabled == 0) motor.enable();                       // re-enable after recovery

  motor.loopFOC();                      // SimpleFOC 2.4.0: open-loop voltage is applied inside loopFOC(); move() only computes the command
  motor.move(target_angle);

  command.run();
}
