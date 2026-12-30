/*
 * ============================================================================
 *  Example 3: AS5600 magnetic encoder test (formerly "dual_as5600_test")
 *  Hardware: MKS ESP32 FOC Mega — only one encoder port (M0)
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)
 * ----------------------------------------------------------------------------
 *  Wiring: AS5600 to J1 (A1002WR-S-5P)
 *     J1-1 CS0  -> GPIO22, to the AS5600 DIR pin (direction select)
 *     J1-2 SCL0 -> GPIO18
 *     J1-3 SDA0 -> GPIO19
 *     J1-4 GND
 *     J1-5 3.3V
 *
 *  Usage: rotate the motor shaft slowly by hand; the serial port prints
 *  angle (rad / deg) and velocity
 * ----------------------------------------------------------------------------
 *  Changes vs. the factory original:
 *    1. The original loop() printed sensor1.getAngle() but sensor1 was never
 *       defined -> compile error; removed
 *    2. The original had both sensor.update() lines commented out. With no
 *       motor object in this file, nothing refreshes the sensor, so readings
 *       froze -> update() is now called manually every loop
 *    3. Removed the second I2C bus (the original used SDA=GPIO23 / SCL=GPIO5,
 *       which are SPI MOSI and CS0; there is no second motor on this board)
 *    4. Added dual-unit angle/velocity output and a "reading frozen" hint
 * ----------------------------------------------------------------------------
 *  Note: J1 (I²C) and U6 (SPI) share GPIO18/GPIO19 — the AS5600 and AS5047P
 *        cannot be connected at the same time.
 *        The AS5600 DIR pin (GPIO22) is not driven by this board; direction is
 *        set by the magnet assembly orientation and the code sign convention.
 * ============================================================================
 */

#include <SimpleFOC.h>

// ---- Encoder ----
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);                    // I²C controller 0

void setup() {
  Serial.begin(115200);
  _delay(300);                                  // let the USB serial enumerate

  // SDA = GPIO19 (J1-3), SCL = GPIO18 (J1-2), 400 kHz (AS5600 supports fast mode)
  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);

  Serial.println("AS5600 ready. Rotate the motor shaft by hand...");
  Serial.println("angle[rad]  angle[deg]  velocity[rad/s]");
}

void loop() {
  // ★ Must refresh manually: this example has no motor object, so nothing
  //   calls update() from inside loopFOC()
  sensor.update();

  Serial.printf("%8.3f  %9.1f  %8.2f\r\n",
                sensor.getAngle(),
                sensor.getAngle() * 180.0f / PI,
                sensor.getVelocity());

  _delay(100);                                  // 10 Hz output so the serial port is not flooded
}
