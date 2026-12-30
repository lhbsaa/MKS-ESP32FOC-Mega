/* ============================================================================
 *  Example 13 — SimpleFOC Studio debugging over Bluetooth (M0)
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)     Hardware: MKS ESP32 FOC Mega + MKS AS5600
 * ----------------------------------------------------------------------------
 *  Purpose:
 *    Connect the motor to SimpleFOC Studio on the PC over Bluetooth to tune
 *    PIDs graphically and watch live plots. Serial (USB) and Bluetooth can be
 *    used at the same time: USB prints debug info, commands go over BT.
 *
 *  Wiring:
 *    Motor phases -> J2; AS5600 -> J1; main supply 12~24V -> U1
 *
 *  Usage:
 *    1. Flash, then pair with the device named "MKS ESP32 FOC" from a
 *       phone/PC Bluetooth search
 *    2. Open SimpleFOC Studio -> File -> pick the Serial/Bluetooth port -> connect
 *    3. In Studio you can change PID, limits and control mode live and plot
 *       target/vel/angle curves
 *
 *  ⚠⚠ This example has a Mega-specific hard limitation: the bus voltage can
 *     only be measured once, at boot ⚠⚠
 *    The bus voltage divider sits on GPIO13, which is on **ADC2**.
 *    The ESP32's ADC2 is mutually exclusive with Wi-Fi/Bluetooth hardware —
 *    once Bluetooth is on, ADC2 returns no valid readings.
 *    So this example measures the bus voltage once **before SerialBT.begin()**
 *    and then does no bus monitoring for the rest of the run (no run-time
 *    UVLO). This is a fundamental "Bluetooth + bus measurement" conflict on
 *    this board, not a code bug.
 *
 *  Changes vs. the factory original:
 *    1. **Bus voltage hard-coded 12 -> measured at boot** (before BT starts),
 *       so the SVPWM modulation ratio is right on a 24 V supply; the factory
 *       hard-coded 12, halving the real output voltage on 24 V
 *    2. **Added the undervoltage check**: output disabled below 11.1 V at boot
 *       (the factory had no protection at all)
 *    3. **Enabled current_limit = 1.0 A** (the factory had it commented out,
 *       i.e. no overcurrent protection)
 *    4. Added Serial.begin(115200) for USB-side debug printing (commands still
 *       go over Bluetooth)
 *    5. Header "MKS ESP32 FOC PLUS" -> Mega
 *    6. Removed the factory's "R010 or R006" guess; this board is R17/R19 = 10 mΩ
 *    7. Documented that monitor_downsample = 0 is **intentional**: once
 *       connected, SimpleFOC Studio sends the MD command to start the data
 *       stream, so 0 is the correct initial value
 *    8. SimpleFOC 2.4.0 adaptation: motor.enable() before initFOC(); Commander
 *       single-char registration (M command + command.motor passthrough); the
 *       enable() in loop() must be guarded (it resets the PID integrators)
 *
 *  ⚠ Warnings
 *    · With Bluetooth on, GPIO13 is dead => no run-time undervoltage
 *      protection; watch the battery voltage yourself
 *    · The current sense is bipolar (REF mid-point 1.68 V, ±3.2 A) but noisy
 *      (±2~3 A): foc_current is for low-current experiments only, not precise
 *      bidirectional control (prone to runaway, see the change notes §8)
 *    · In torque mode the target is a torque (A or V); this example's 0.05 is
 *      tiny — with the motor connected the shaft should feel "resistant",
 *      not spin away
 *    · Change PID values gradually in Studio, and write final values back
 *      into the code
 * ==========================================================================*/

#include <SimpleFOC.h>
#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Enable Bluetooth in the ESP32 Arduino core (Tools -> Partition Scheme / Bluetooth)
#endif

/* Since esp32 core 3.x, BluetoothSerial is marked deprecated (no longer built
 * in by default in 4.0). SimpleFOCStudio uses classic Bluetooth SPP, which is
 * currently the only path, so this is intentional use and the deprecation
 * warning is suppressed explicitly. If you migrate to NimBLE/a new scheme,
 * remember to remove this block.
 */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
BluetoothSerial SerialBT;
#pragma GCC diagnostic pop

/* ==================== Board common layer (Bluetooth-specific) ============== */
#define M_EN_PIN      12     // GPIO12 -> M_EN -> BL9342 EN pin
#define VIN_ADC_PIN   13     // GPIO13 -> VIN_MEA (⚠ ADC2, unusable once BT is on)
#define VIN_RATIO     8.5f   // divider ratio
#define UVLO_V        11.1f  // undervoltage threshold [V]
#define POLE_PAIRS    7      // ★ pole pairs
#define SHUNT_OHM     0.01f  // R17/R19 = 10 mΩ
#define AMP_GAIN      50.0f  // INA240A2 gain

float vin_boot   = 0.0f;     // bus voltage measured at boot (not updated afterwards)
bool  allow_run  = false;    // output allowed only with a healthy bus
bool  current_ok = false;
bool  foc_ready  = false;

float get_vin_Volt() {
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

/* Must be called BEFORE SerialBT.begin()! */
void board_init() {
  Serial.begin(115200);        // USB side, printing only, no commands
  _delay(300);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW); // keep the 10 V gate-driver rail off for now

  pinMode(32, INPUT_PULLUP);
  pinMode(33, INPUT_PULLUP);
  pinMode(25, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  vin_boot = get_vin_Volt();
  Serial.printf("[BOOT] Bus voltage %.2f V (no further checks once BT is on)\n", vin_boot);

  allow_run = (vin_boot >= UVLO_V);
  if (!allow_run) {
    Serial.printf("[WARN] Bus below %.1f V, motor disabled; reset after connecting the supply\n", UVLO_V);
  }
}
/* ==========================================================================*/

BLDCMotor      motor  = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);

/* Inline current sensing: A=GPIO39, B=GPIO36, phase C reconstructed via Kirchhoff */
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

Commander command = Commander(SerialBT);
void doMotor(char* cmd) { command.motor(&motor, cmd); }

void I2C_init() {
  I2Cone.begin(19, 18, 400000UL);   // J1: SDA0=19, SCL0=18
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);
}

void setup() {
  board_init();     // ★ must run first: grab the bus voltage before BT starts
  I2C_init();

  /* Use the boot-time measured voltage; fall back to 12 V if unreadable */
  driver.voltage_power_supply = (vin_boot > 1.0f) ? vin_boot : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  /* Torque mode: the target is directly a torque command */
  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller        = MotionControlType::torque;

  /* Per-loop PIDs (torque mode mainly uses the current loop; the rest are for
   * when you switch modes in Studio) */
  motor.PID_current_q.P = 1;
  motor.PID_current_q.I = 500;
  motor.PID_current_d.P = 1;
  motor.PID_current_d.I = 500;
  motor.LPF_current_q.Tf = 0.002;
  motor.LPF_current_d.Tf = 0.002;

  motor.PID_velocity.P = 0.021;
  motor.PID_velocity.I = 0.12;
  motor.PID_velocity.D = 0;

  motor.P_angle.P = 20;

  /* Limits: the factory had current_limit commented out; enabled here to
   * protect the stage on stall */
  motor.voltage_limit  = 6;     // [V] (was 0.5 - clamped the align voltage, see 2026-12-30 notes)
  motor.current_limit  = 1.0;   // [A] (bipolar range is about ±3.2 A)
  motor.velocity_limit = 20;    // [rad/s]

  motor.LPF_velocity.Tf = 0.01;

  /* Current sensing (fixed on this board: 10 mΩ shunts + INA240 x50) */
  current_sense.linkDriver(&driver);
  current_ok = current_sense.init();
  current_sense.gain_a *= 1;
  current_sense.gain_b *= 1;
  motor.linkCurrentSense(&current_sense);

  motor.init();
  motor.disable();                 // BLDCMotor::init() raises M_EN; back to the safe state first
  if (allow_run && current_ok) {
    motor.enable();  // SimpleFOC 2.4.0: alignSensor() does not enable the driver; the 10V rail must be on before initFOC
    foc_ready = motor.initFOC();
    motor.disable();
    if (!foc_ready) {
      Serial.println("[ERROR] Encoder or current phase-sequence calibration failed, motor stays disabled");
    }
  } else {
    if (!allow_run) Serial.println("[WARN] Bus too low, initFOC skipped; reset after connecting the main supply");
    if (!current_ok) Serial.println("[ERROR] Current sense init failed, motor stays disabled");
  }

  /* Initial torque command (tiny — just some damping felt at the shaft) */
  motor.target = 0.05;

  /* Bluetooth must start only after the ADC2 reads */
  SerialBT.begin("MKS ESP32 FOC");
  Serial.println("[BT] Bluetooth started, device name MKS ESP32 FOC");

  /* monitor_downsample = 0 is intentional: Studio sends the MD command to
   * start the data stream once connected */
  motor.useMonitoring(SerialBT);
  motor.monitor_downsample = 0;
  motor.monitor_variables  = _MON_TARGET | _MON_VEL | _MON_ANGLE;

  command.add('M', doMotor, (char*)"motor M0");

  SerialBT.println(F("SimpleFOC Studio ready: torque/foc_current, initial target 0.05"));
  _delay(1000);
}

void loop() {
  /* Once BT is on, GPIO13 is unusable => no run-time undervoltage detection;
   * only the one-shot boot-time allow_run applies
   */
  if (!allow_run) {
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
  motor.monitor();     // Studio data stream (initial downsample=0, opened by a Studio command)
  command.run();
}
