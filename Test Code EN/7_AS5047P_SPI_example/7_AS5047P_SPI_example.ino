/* ============================================================================
 *  Example 7 — AS5047P encoder SPI interface test
 *  Library: SimpleFOC 2.4.0 (compile-verified 2026-12; not bench-tested — no AS5047P board on hand)     Hardware: MKS ESP32 FOC Mega + MKS AS5047P
 * ----------------------------------------------------------------------------
 *  Purpose:
 *    Read the AS5047P absolute angle (14 bit) over SPI. Encoder check only,
 *    no motor drive. This is the recommended encoder hookup on the Mega:
 *    one U6 connector, 4 signal lines, done.
 *
 *  Wiring: U6 (6P)
 *    1=GND  2=CS(IO5)  3=SCLK(IO18)  4=MISO(IO19)  5=MOSI(IO23)  6=3.3V
 *
 *  Serial output (115200):
 *    angle[rad]  velocity[rad/s]      one line every 50 ms
 *
 *  Changes vs. the factory original:
 *    1. **Uncommented sensor.update()** — the factory's worst bug:
 *       the file's own comment said "SimpleFOC 2.2.0 and above: uncomment this",
 *       yet the line was still commented out, so getAngle() kept returning the
 *       initial value and the serial port showed a **frozen angle**.
 *       Without a motor object, the sensor must be refreshed manually
 *    2. The file header said "AS5047P Encoder ABI Example" but the code is
 *       SPI — title corrected
 *    3. Pin macros annotated (SDA_0/SCL_0 are J1's I²C net names, reused for SPI here)
 *    4. Added 50 ms print throttling (the factory printed every loop and
 *       flooded the serial port)
 *    5. Added the passive board init (M_EN low) so the power stage stays off
 *       while testing the encoder
 *
 *  ⚠ Warnings
 *    · U6 and J1 share IO18/IO19 => with this example connected, an AS5600 on
 *      J1 cannot be used at the same time
 *    · The magnet must be axially magnetized and centered; eccentric mounting
 *      makes the angle response non-linear
 *    · If the reading never changes: first check CS (IO5), then MISO (IO19)
 * ==========================================================================*/

#include <SimpleFOC.h>

/* ---- U6 pin definitions (net names follow the schematic: SDA_0/SCL_0/SCL_1 are reused names) ---- */
#define HSPI_MISO 19   // U6-4  MISO (same net as J1's SDA0)
#define HSPI_MOSI 23   // U6-5  MOSI
#define HSPI_SCLK 18   // U6-3  SCLK (same net as J1's SCL0)
#define HSPI_SS   5    // U6-2  CS (active low)

/* ==================== Board common layer (passive mode, no motor drive) ==== */
#define M_EN_PIN     12     // GPIO12 -> M_EN -> BL9342 EN pin
#define VIN_ADC_PIN  13     // GPIO13 -> VIN_MEA
#define VIN_RATIO    8.5f

float get_vin_Volt() {
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

void board_init_passive() {
  Serial.begin(115200);
  _delay(300);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW);        // switch the 10 V gate-driver rail off

  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  Serial.printf("[BOOT] Bus voltage %.2f V (power stage not driven)\n", get_vin_Volt());
}
/* ==========================================================================*/

/* AS5147_SPI is register-compatible with the AS5047P; the second parameter is the chip-select pin */
MagneticSensorSPI sensor = MagneticSensorSPI(AS5147_SPI, HSPI_SS);

/* Use the HSPI (SPI2) peripheral, leaving the default VSPI pins free */
SPIClass SPI_2(HSPI);

uint32_t last_print = 0;

void setup() {
  board_init_passive();

  /* Fixed order: SCLK, MISO, MOSI, SS */
  SPI_2.begin(HSPI_SCLK, HSPI_MISO, HSPI_MOSI, HSPI_SS);
  sensor.init(&SPI_2);

  Serial.println("Encoder ready");
  Serial.println("angle[rad]\tvelocity[rad/s]");
  _delay(1000);
}

void loop() {
  /* ★ Must refresh manually: without a motor object, SimpleFOC does not call
   *   update() for you — the factory had this line commented out, so the
   *   angle was frozen
   */
  sensor.update();

  if (millis() - last_print >= 50) {
    last_print = millis();
    Serial.print(sensor.getAngle(), 4);     // absolute angle [rad]
    Serial.print("\t");
    Serial.println(sensor.getVelocity(), 4);
  }
}
