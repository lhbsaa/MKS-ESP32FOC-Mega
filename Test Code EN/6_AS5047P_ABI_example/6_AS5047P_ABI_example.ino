/* ============================================================================
 *  Example 6 — AS5047P encoder ABI (incremental) interface test
 *  Library: SimpleFOC 2.4.0 (compile-verified 2026-12; not bench-tested — no AS5047P board on hand)     Hardware: MKS ESP32 FOC Mega + AS5047P
 * ----------------------------------------------------------------------------
 *  Purpose:
 *    Use the AS5047P as an incremental A/B/I encoder (it is a magnetic
 *    encoder, but it supports ABI output). Encoder check only, no motor drive.
 *
 *  Wiring: ⚠ on the Mega, ABI occupies TWO connectors — follow this exactly
 *    A (phase A) -> J1-3 (SDA0, GPIO19)
 *    B (phase B) -> J1-2 (SCL0, GPIO18)
 *    I (Index)   -> J3-2 (IO15)
 *    3.3V / GND  -> J1-5 / J1-4 (or J3-1 / J3-4)
 *
 *  Serial output (115200):
 *    angle[rad]  velocity[rad/s]      one line every 50 ms
 *
 *  Changes vs. the factory original:
 *    1. **Removed the factory's second variant `Encoder(23,5,1000,13)`**, which
 *       had three fatal problems:
 *       · GPIO23 is U6's MOSI and GPIO5 is U6's CS, both claimed by SPI
 *       · **GPIO13 is VIN_MEA (the bus voltage divider tap)** — using it as an
 *         Index input both breaks Index reading and pollutes the bus measurement
 *       · that pin combination has no matching connector anywhere on the Mega
 *    2. `Pullup::USE_EXTERN` -> **`Pullup::USE_INTERN`**:
 *       the board has no external pull-ups on GPIO18/19/15, so EXTERN means
 *       no pull-up at all — open-drain or long wires then lose pulses
 *    3. Added 50 ms print throttling (the factory printed every loop and
 *       flooded the serial port)
 *    4. Added the passive board init (M_EN low) so the power stage stays off
 *       while testing the encoder
 *    5. Angle printed with 4 decimals to make the 4000-line resolution visible
 *
 *  ⚠ Warnings
 *    · J1 and U6 share IO18/IO19: while this example occupies J1, the AS5047P
 *      cannot simultaneously use its SPI mode
 *    · The PPR parameter is pulses per revolution = CPR/4. The AS5047P has
 *      CPR=4000 => PPR=1000
 *    · J3-3 (IO4) has a net but R12 is not stuffed on the board (NC) — do not
 *      use it as a 4th signal line
 *    · SPI mode (Example 7) is strongly recommended: ABI only gives an
 *      incremental angle and needs homing after every power-up
 * ==========================================================================*/

#include <SimpleFOC.h>

/* ==================== Board common layer (passive mode, no motor drive) ==== */
#define M_EN_PIN     12     // GPIO12 -> M_EN -> BL9342 EN pin
#define VIN_ADC_PIN  13     // GPIO13 -> VIN_MEA (⚠ must not be repurposed)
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

/* A=GPIO19(J1-3)  B=GPIO18(J1-2)  PPR=1000 (i.e. CPR=4000)  I=GPIO15(J3-2)
 * The last parameter 15 is the Index input; if you do not need the Z pulse,
 * write Encoder(19,18,1000)
 */
Encoder encoder = Encoder(19, 18, 1000, 15);

void doA() { encoder.handleA(); }
void doB() { encoder.handleB(); }
void doI() { encoder.handleIndex(); }

uint32_t last_print = 0;

void setup() {
  board_init_passive();

  encoder.quadrature = Quadrature::ON;      // 4x decoding: CPR = PPR × 4 = 4000
  encoder.pullup     = Pullup::USE_INTERN;  // ★ no external pull-ups on this board — internal required

  encoder.init();
  encoder.enableInterrupts(doA, doB, doI);  // A/B counting + Index homing

  Serial.println("Encoder ready");
  Serial.println("angle[rad]\tvelocity[rad/s]");
  _delay(1000);
}

void loop() {
  if (millis() - last_print >= 50) {
    last_print = millis();
    Serial.print(encoder.getAngle(), 4);    // accumulated angle [rad]
    Serial.print("\t");
    Serial.println(encoder.getVelocity(), 4);
  }
}
