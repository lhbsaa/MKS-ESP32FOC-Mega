/*
 * ============================================================================
 *  Example 1: Open-loop velocity control
 *  Hardware: MKS ESP32 FOC Mega — M0 channel only (single FD6287T + 6 MOSFETs)
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)
 * ----------------------------------------------------------------------------
 *  Wiring (M0):
 *    J2 motor phases  -> A0 / B0 / C0
 *    J1 encoder       -> not needed for open loop
 *    U1 power supply  -> 12~24V (note: no fuse on the VIN side; use an external
 *                        fuse or a current-limited supply)
 *
 *  Serial command: "T10" -> 10 rad/s; "T0" -> stop; default 5 rad/s at boot
 * ----------------------------------------------------------------------------
 *  Changes vs. the factory original (per the MKS ESP32 FOC Mega hardware/pin
 *  configuration sheet):
 *    1. Supply voltage is no longer hard-coded at 12 V; measured on GPIO13
 *       (VIN_MEA, divider ratio 8.5)
 *    2. Added undervoltage lockout (UVLO 11.1 V); below it the 10 V gate-
 *       driver rail is switched off
 *    3. Added run-time bus voltage monitoring; the SVPWM modulation ratio is
 *       corrected whenever the bus voltage drifts
 *    4. All pins/parameters are named constants annotated with schematic sources
 *    5. SimpleFOC 2.4.0: open-loop voltage is now applied inside loopFOC(), so
 *       both loopFOC() and move() must run in loop(); pwm_frequency raised to
 *       50 kHz to remove the audible coil whine
 * ----------------------------------------------------------------------------
 *  ⚠ Open loop has no encoder and no current loop: at low speed or stall the
 *    current gets large and the motor and MOSFETs heat up fast.
 *    Keep continuous open-loop runs under 1 minute (see Test Code EN\Readme.txt).
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== Board constants =====================================================
#define M_EN_PIN     12     // GPIO12 -> M_EN -> BL9342 EN, controls the 10 V gate-driver rail
#define VIN_ADC_PIN  13     // GPIO13 -> VIN_MEA, R10 7.5k top / R11 1k bottom
#define VIN_RATIO    8.5f   // Divider ratio (7.5+1)/1; ~2.82 V at the ADC on 24 V, near the 11dB range limit
#define UVLO_V       11.1f  // Undervoltage threshold [V]; power stage stays off below this
#define POLE_PAIRS   7      // Pole pairs: 7 for 2804/2808 gimbal motors; change to match your motor

// ===== Motor and driver instances =========================================
BLDCMotor motor = BLDCMotor(POLE_PAIRS);

// Driver3PWM(phaseA, phaseB, phaseC, enable)
//   A/B/C = GPIO32/33/25 -> PA0/PB0/PC0 -> FD6287T HIN1..3 and LIN1#..3# (3-PWM complementary)
//   EN    = GPIO12 -> M_EN. Note: GPIO22 is J1's CS0 (AS5600 DIR pin) — NOT an enable pin!
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

// ===== Board common functions =============================================
bool board_ok = false;

// Read the bus voltage [V]
float get_vin_Volt() {
  // Note: GPIO13 is on ADC2, which becomes unavailable once WiFi/Bluetooth is enabled
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

// Power-on self check: measure + print only, non-blocking — flashing and
// serial output still work when the board is powered from USB alone
bool board_init() {
  Serial.begin(115200);
  _delay(300);                                  // let the USB serial enumerate
  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW);                  // keep the 10 V rail off until setup completes

  float vin = get_vin_Volt();
  Serial.printf("[BOARD] Bus voltage VIN = %.2f V\r\n", vin);

  if (vin < UVLO_V) {
    Serial.printf("[BOARD] Undervoltage! Need >= %.1f V. Power stage stays off (USB-only debugging is fine).\r\n", UVLO_V);
    return false;
  }
  // Keep the 10 V rail off; SimpleFOC turns it on after driver/motor init
  return true;
}

// Run-time bus monitoring: sample every 200 ms; shut down if too low,
// otherwise correct the modulation ratio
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
  // Track bus changes in the modulation ratio. Otherwise SimpleFOC keeps
  // computing duty cycles from the boot-time voltage — if the bus sags the
  // real duty cycle becomes too large -> overcurrent / overheating
  if (fabsf(vin - driver.voltage_power_supply) > 0.3f) {
    driver.voltage_power_supply = vin;
  }
  return true;
}

// ===== Target velocity and serial commands ================================
float target_velocity = 5;                      // [rad/s] default 5 rad/s at boot

Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_velocity, cmd); }

void setup() {
  board_ok = board_init();

  float vin = get_vin_Volt();
  // Safe placeholder when the bus is unpowered, so voltage_power_supply != 0
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.pwm_frequency = 50000;         // Switching frequency into the ultrasonic range to remove coil whine
                                        // (actual frequency follows the MCPWM config, 25~50 kHz)
  driver.init();
  motor.linkDriver(&driver);

  // Open-loop voltage limit: 1~4 V recommended for gimbal motors (2804),
  // 0.5~1 V for hobby outrunners. Too high overheats and can destroy the
  // motor or the power stage — this is the most dangerous parameter on this board.
  motor.voltage_limit  = 3.0f;   // [V]
  motor.velocity_limit = 40.0f;  // [rad/s]

  // Open-loop velocity mode: no FOC, three-phase sine drive at the target speed
  motor.controller = MotionControlType::velocity_openloop;

  motor.init();
  motor.disable();                       // BLDCMotor::init() raises M_EN; back to the safe state first

  // T command: set the target velocity
  command.add('T', doTarget, (char*)"target velocity");

  Serial.println("Motor ready!");
  Serial.println("Set target velocity [rad/s], e.g. T10");
  _delay(1000);
}

void loop() {
  // Undervoltage protection: shut the power stage down and return (safe mode)
  if (!board_check()) {
    motor.disable();
    command.run();
    return;
  }
  if (motor.enabled == 0) motor.enable();                       // re-enable after recovery; repeated calls are harmless

  motor.loopFOC();                      // SimpleFOC 2.4.0: open-loop voltage is applied inside loopFOC(); move() only computes the command
  motor.move(target_velocity);

  command.run();
}
