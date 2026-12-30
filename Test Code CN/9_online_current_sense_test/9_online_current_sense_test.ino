/*
 * ============================================================================
 *  例程 9：在线电流检测（M0 双电阻采样）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  采样链路：
 *    A 相 R17 10mΩ → U7 INA240A2 (×50) → CS0_A → GPIO39
 *    B 相 R19 10mΩ → U8 INA240A2 (×50) → CS0_B → GPIO36
 *    C 相无分流 → 由 Ia + Ib + Ic = 0 反推
 *    REF1/REF2 实为中点电平（实测约 1.68V，双极性测量）⇒ 静止零电流读中点；
 *    ADC 满量程 ≈ ±3.2A（早前"REF 接地单向"的说法与实测不符，详见修改说明）
 *
 *  用法：用手转动电机，或先跑例程 1/4 让电机转起来，观察三相电流。
 *        Arduino 串口绘图器可直接看波形（输出为 4 列 CSV）。
 * ----------------------------------------------------------------------------
 *  相对原版 Test Code CN 的修改：
 *    1. 删除 current_sense1（GPIO35/34）。这两路只引到扩展口 H1，
 *       Mega 上没有第二路功率级与采样电阻，读出来永远是 0 或噪声，
 *       而且会把 8 列数据混在一起，根本看不清
 *    2. 输出降采样（每 50 次循环一行）。原版每循环打印 8 列，
 *       115200 波特率下串口被塞满，程序几乎跑不动
 *    3. 增益符号统一为 +1（原版只把 gain_b 取反，与例程 7 的 -1/-1 互相矛盾，
 *       两套符号约定会让"电流方向"在不同例程里含义不同）
 *    4. 增加开机零漂自检：静止时三相电流应接近 0，若明显不为 0 说明
 *       分流/运放异常或 REF 引脚有问题
 * ----------------------------------------------------------------------------
 *  ⚠ 双极性量程 ±3.2A（10mΩ 分流 + 增益 50）：超出量程的电流读数会削顶；
 *    采样为非同步 ADC（PWM 纹波混入），单点读数噪声 ±2~3A，看趋势/均值。
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== 板级常量 ============================================================
#define M_EN_PIN     12
#define VIN_ADC_PIN  13
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f
#define SHUNT_OHM    0.01f
#define AMP_GAIN     50.0f
#define CSA_PIN      39     // A 相：CS0_A
#define CSB_PIN      36     // B 相：CS0_B

// ===== 板级公共函数 ========================================================
float get_vin_Volt() {
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

// ===== 电流采样 ============================================================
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
  digitalWrite(M_EN_PIN, LOW);                  // 只测试采样，不开功率级也安全
  Serial.printf("[BOARD] 母线电压 VIN = %.2f V\r\n", get_vin_Volt());

  current_ok = current_sense.init();
  if (!current_ok) {
    Serial.println("[CSA] 初始化失败，请检查 ADC 引脚与采样电路");
    return;
  }

  // 符号约定：+1（与例程 7 保持一致）。若实测正转时电流为负，改成 -1
  // current_sense.gain_a *= -1;
  // current_sense.gain_b *= -1;

  // ---- 零漂自检 ----
  PhaseCurrent_s zero = current_sense.getPhaseCurrents();
  Serial.printf("[CSA] 静止零漂: Ia=%.0f mA  Ib=%.0f mA  Ic=%.0f mA\r\n",
                zero.a * 1000.0f, zero.b * 1000.0f, zero.c * 1000.0f);
  if (fabsf(zero.a) > 0.05f || fabsf(zero.b) > 0.05f) {
    Serial.println("[CSA] 警告：零漂偏大(>50mA)，检查分流电阻/INA240 焊接与 REF 中点偏置");
  }

  Serial.println("Current sense ready.");
  Serial.println("Ia[mA],Ib[mA],Ic[mA],Imag[mA]");
}

void loop() {
  static uint32_t cnt = 0;
  if (!current_ok) return;

  PhaseCurrent_s currents = current_sense.getPhaseCurrents();
  float magnitude = current_sense.getDCCurrent();

  // 每 50 次循环输出一行，避免串口被塞满（115200 波特率约 11.5kB/s）
  if (++cnt % 50 == 0) {
    Serial.printf("%.0f,%.0f,%.0f,%.0f\r\n",
                  currents.a * 1000.0f,     // A 相 [mA]
                  currents.b * 1000.0f,     // B 相 [mA]
                  currents.c * 1000.0f,     // C 相（推算值）[mA]
                  magnitude  * 1000.0f);    // 合成电流幅值 [mA]
  }
}
