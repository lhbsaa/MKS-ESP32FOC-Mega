/*
 * ============================================================================
 *  Example 9: Online current-sense test (M0, dual-shunt)
 *  Hardware: MKS ESP32 FOC Mega — M0 channel only
 *  Library: SimpleFOC 2.4.0 (tested 2026-12)
 * ----------------------------------------------------------------------------
 *  Sampling chain:
 *    Phase A: R17 10 mΩ -> U7 INA240A2 (x50) -> CS0_A -> GPIO39
 *    Phase B: R19 10 mΩ -> U8 INA240A2 (x50) -> CS0_B -> GPIO36
 *    Phase C: no shunt -> reconstructed from Ia + Ib + Ic = 0
 *    REF1/REF2 sit at mid-rail (measured ~1.68 V, bipolar measurement) => at
 *    rest with zero current the reading is the mid-point;
 *    ADC full scale ≈ ±3.2 A (the earlier "REF grounded, unipolar" claim did
 *    not match measurement — see the change notes)
 *
 *  Usage: rotate the motor shaft by hand, or run Example 1/4 first and watch
 *  the three phase currents. The Arduino Serial Plotter plots the 4-column
 *  CSV output directly.
 * ----------------------------------------------------------------------------
 *  Numbering note: this is the mirror of CN9. The factory EN set carried the
 *  same content as example 14 ("dual_inline_current_sense_test"), which was
 *  removed on 2026-12-30 because it duplicated CN9; this sketch replaces it.
 *
 *  Changes vs. the factory original:
 *    1. Removed current_sense1 (GPIO35/34). Those two pins only lead to the
 *       H1 expansion header — the Mega has no second power stage or shunt
 *       resistors, so the readings are always 0 or noise, and the 8-column
 *       dump is unreadable
 *    2. Output downsampled (one line every 50 loops). The factory printed 8
 *       columns every loop; at 115200 baud that floods the serial port and
 *       the sketch barely runs
 *    3. Gain signs unified to +1 (the factory inverted only gain_b,
 *       contradicting example 7's -1/-1 — two conflicting sign conventions
 *       make "current direction" mean different things per example)
 *    4. Added a boot-time zero-drift check: at rest the phase currents should
 *       be near 0; a clearly non-zero value means shunt/amplifier trouble or
 *       a REF pin problem
 * ----------------------------------------------------------------------------
 *  ⚠ Bipolar range ±3.2 A (10 mΩ shunts + gain 50): currents beyond the range
 *    clip; sampling is a non-synchronous ADC (PWM ripple mixed in), single-shot
 *    noise ±2~3 A — read trends/averages.
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== Board constants =====================================================
#define M_EN_PIN     12
#define VIN_ADC_PIN  13
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f
#define SHUNT_OHM    0.01f
#define AMP_GAIN     50.0f
#define CSA_PIN      39     // Phase A: CS0_A
#define CSB_PIN      36     // Phase B: CS0_B

// ===== Board common functions =============================================
float get_vin_Volt() {
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

// ===== Current sensing =====================================================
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

BalancedInlineCurrentSense current_sense(SHUNT_OHM, AMP_GAIN, CSA_PIN, CSB_PIN);
bool current_ok = false;

void setup() {
  Serial.begin(115200);
  _delay(300);
  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW);                  // sampling test only — safe even with the power stage off
  Serial.printf("[BOARD] Bus voltage VIN = %.2f V\r\n", get_vin_Volt());

  current_ok = current_sense.init();
  if (!current_ok) {
    Serial.println("[CSA] Init failed, check the ADC pins and the sampling circuit");
    return;
  }

  // Sign convention: +1 (consistent with Example 7). If current reads negative
  // during forward spin, change to -1:
  // current_sense.gain_a *= -1;
  // current_sense.gain_b *= -1;

  // ---- Zero-drift check ----
  PhaseCurrent_s zero = current_sense.getPhaseCurrents();
  Serial.printf("[CSA] Zero drift at rest: Ia=%.0f mA  Ib=%.0f mA  Ic=%.0f mA\r\n",
                zero.a * 1000.0f, zero.b * 1000.0f, zero.c * 1000.0f);
  if (fabsf(zero.a) > 0.05f || fabsf(zero.b) > 0.05f) {
    Serial.println("[CSA] Warning: zero drift too large (>50 mA), check shunt/INA240 soldering and the REF mid-point bias");
  }

  Serial.println("Current sense ready.");
  Serial.println("Ia[mA],Ib[mA],Ic[mA],Imag[mA]");
}

void loop() {
  static uint32_t cnt = 0;
  if (!current_ok) return;

  PhaseCurrent_s currents = current_sense.getPhaseCurrents();
  float magnitude = current_sense.getDCCurrent();

  // One line every 50 loops so the serial port is not flooded (115200 baud ≈ 11.5 kB/s)
  if (++cnt % 50 == 0) {
    Serial.printf("%.0f,%.0f,%.0f,%.0f\r\n",
                  currents.a * 1000.0f,     // phase A [mA]
                  currents.b * 1000.0f,     // phase B [mA]
                  currents.c * 1000.0f,     // phase C (reconstructed) [mA]
                  magnitude  * 1000.0f);    // combined current magnitude [mA]
  }
}
