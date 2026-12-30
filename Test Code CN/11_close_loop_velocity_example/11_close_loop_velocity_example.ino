/*
 * ============================================================================
 *  例程 11：闭环速度控制（电流环 foc_current 实验）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  用途：
 *    试验 FOC 电流闭环速度控制（与例程 4 的电压力矩互为对照）。
 *    板上 INA240 实测为双极性输出（REF 中点约 1.68V），但采样为非同步 ADC，
 *    单点噪声 ±2~3A，因此本例适合验证链路和低电流空载运行，
 *    不适合作为精密双向电流控制或产品级过流保护。
 *
 *  接线：
 *    电机三相 → J2（A/B 相经 10mΩ 分流电阻采样，C 相由 Ia+Ib+Ic=0 推算）
 *    AS5600 → J1；主电源 12~24V → U1
 *
 *  串口指令（115200，完整指令树）：
 *    A0.5     M0 目标速度 0.5 rad/s
 *    AM       进入电机子菜单后可以改 P/I/D、限幅、控制模式（输入 ? 查看全部）
 *
 *  串口输出：每 20 次循环一行：目标, 速度, 角度, Iq
 *    注意 SimpleFOC 监视列固定顺序：target, voltage_q, voltage_d, current_q,
 *    current_d, velocity, angle —— 速度在角度之前，解析时别对错位！
 *
 *  来源与修改（原厂 CN 组无此例程；本例程为 EN 组例程 11 的中文镜像，
 *  相对原厂 EN 例程 11 的改动详见 Test Code EN\修改说明.md）：
 *    1. **补上 board_check()**：原版只声明了 UNDERVOLTAGE_THRES 常量，
 *       却从来没做欠压判断，母线掉电时电机仍在通电
 *    2. **补上 motor.monitor()**：原版 monitor_downsample = 0（0 = 关闭）
 *       且从不调用 monitor()，监视功能形同虚设
 *    3. monitor_downsample 0 → 20，监视变量增加 Iq
 *    4. 变量名 motor1/driver1/sensor1/current_sense1 → 去掉后缀（本板单路）
 *    5. 文件头 "MKS ESP32 FOC PLUS" → Mega；启动语改中文
 *    6. 电流增益保持 +1，并保留实测方向标定说明
 *    7. 绑定 current_sense 与 driver，补全 C 相电流并检查 initFOC 结果
 *    8. board_init() 改为非阻塞；board_check() 200ms 复查 + 调制比跟随
 *    9. initFOC() 增加母线判断
 *    10. SimpleFOC 2.4.0 适配：initFOC() 前 motor.enable()；Commander 改逐条
 *        注册（A 指令 + command.motor 透传）；loop 中 enable() 须守卫
 *        （enable 会复位全部 PID 积分器）
 *    11. I2C 对象改名 I2Cone（装机实证 2026-12-30：原厂全局对象名与 ESP32 头文件
 *        符号冲突，首次 I2C 事务即 StoreProhibited 崩溃重启；详见修改说明第十节）
 *    12. voltage_limit 0.5 → 6：BLDCMotor::init() 会把 voltage_sensor_align 钳到
 *        voltage_limit（装机实证：0.5V 对齐电压使电流对齐恒报 "too low current"，
 *        阈值为 CurrentSense.cpp 的 0.1A）；对齐电压同步提至 6V
 *
 *  ⚠ 警告：
 *    · 电流采样实测双极性（REF 中点约 1.68V，早前"REF 接地单向"说法与实测
 *      不符），量程约 ±3.2A；非同步采样单点噪声 ±2~3A，看趋势/均值
 *    · current_limit 不要超过 3A（量程 ±3.2A），否则电流环在饱和区会失效
 *    · foc_current 在本板噪声下易失控（自转/力矩无效，装机实测详见
 *      Test Code CN\修改说明.md）；若出现请改用电压力矩 TorqueControlType::voltage
 *    · 第一次跑请把 current_limit 设成 0.3~0.5A，用限流电源
 * ============================================================================
 */

#include <SimpleFOC.h>

/* ==================== 板级公共层（MKS ESP32 FOC Mega） ==================== */
#define M_EN_PIN      12     // GPIO12 → M_EN → BL9342 的 EN 脚，控制 10V 栅极驱动电源
#define VIN_ADC_PIN   13     // GPIO13 → VIN_MEA
#define VIN_RATIO     8.5f   // 分压比
#define UVLO_V        11.1f  // 欠压门限 [V]
#define POLE_PAIRS    7      // ★极对数
#define VIN_FALLBACK  12.0f
#define SHUNT_OHM     0.01f  // R17/R19 = 10mΩ
#define AMP_GAIN      50.0f  // INA240A2 固定增益 50 V/V ⇒ 灵敏度 0.5 V/A

bool     flag_under_voltage = false;
float    vin_now            = 0.0f;
uint32_t prev_millis        = 0;
bool     current_ok         = false;
bool     foc_ready          = false;

float get_vin_Volt() {
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

bool board_init() {
  Serial.begin(115200);
  _delay(300);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW);

  pinMode(32, INPUT_PULLUP);
  pinMode(33, INPUT_PULLUP);
  pinMode(25, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  vin_now = get_vin_Volt();
  Serial.printf("[BOOT] 母线电压 %.2f V\n", vin_now);

  if (vin_now <= 1.0f) {
    Serial.println("[WARN] 未检测到主电源（可能只有 USB 供电）；接好 12~24V 后请复位");
    return false;
  }
  if (vin_now < UVLO_V) {
    Serial.printf("[WARN] 母线欠压（< %.1fV），电机保持禁用\n", UVLO_V);
    return false;
  }
  Serial.println("[BOOT] 母线正常");
  return true;
}

extern BLDCDriver3PWM driver;   // 前置声明：下面 board_check() 要用

bool board_check() {
  uint32_t now = millis();
  if (now - prev_millis < 200) return !flag_under_voltage;
  prev_millis = now;

  vin_now = get_vin_Volt();

  if (vin_now > 1.0f && fabs(vin_now - driver.voltage_power_supply) > 0.3f) {
    driver.voltage_power_supply = vin_now;
  }

  flag_under_voltage = (vin_now < UVLO_V);
  return !flag_under_voltage;
}
/* ==========================================================================*/

/* ---- 电机与驱动器 ---- */
BLDCMotor      motor  = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

/* ---- 编码器：AS5600 走 J1 ---- */
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);

/* ---- 在线电流采样：A 相 GPIO39，B 相 GPIO36，C 相由基尔霍夫定律补全 ---- */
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

/* ---- 指令：command.motor() 提供完整的参数调试树 ---- */
Commander command = Commander(Serial);
void doMotor(char* cmd) { command.motor(&motor, cmd); }

void setup() {
  bool ok = board_init();

  /* 编码器 */
  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  /* 驱动器：母线电压必须用实测值，否则 SVPWM 占空比换算会错 */
  driver.voltage_power_supply = ok ? get_vin_Volt() : VIN_FALLBACK;
  driver.init();
  motor.linkDriver(&driver);

  /* ---- 电流采样 ---- */
  current_sense.linkDriver(&driver);
  current_ok = current_sense.init();

  /* 增益符号：本板 A/B 两相 INA240 都是同相放大，先取 +1。
   * 若实测力矩方向相反、或 Iq 恒为负 → 改成
   *     current_sense.gain_a *= -1;
   *     current_sense.gain_b *= -1;
   */
  current_sense.gain_a *= 1;
  current_sense.gain_b *= 1;

  motor.linkCurrentSense(&current_sense);

  /* ---- 控制环 ---- */
  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller        = MotionControlType::velocity;

  /* 对齐时施加的电压：电流对齐要求至少一相 ≥0.1A（CurrentSense 阈值），
   * 6V 对本机绕组 ≈0.77A，充裕。
   * ★ voltage_sensor_align 会被 BLDCMotor::init() 钳到 voltage_limit（装机实证），
   *   故 voltage_limit 必须保持 ≥ 对齐电压（见下方限幅注释）
   */
  motor.voltage_sensor_align = 6;

  /* 电流环 PID：q/d 轴分别整定，I 项很大是正常的（电流环带宽高） */
  motor.PID_current_q.P = 1;
  motor.PID_current_q.I = 500;
  motor.PID_current_d.P = 1;
  motor.PID_current_d.I = 500;
  motor.LPF_current_q.Tf = 0.002;   // 2ms
  motor.LPF_current_d.Tf = 0.002;

  /* 速度环 PID（外环） */
  motor.PID_velocity.P = 0.021;
  motor.PID_velocity.I = 0.12;
  motor.PID_velocity.D = 0;

  /* 限幅：current_limit 是 q/d 轴电流上限 [A]，voltage_limit 是向量电压上限 [V]。
   * ★ voltage_limit 不得低于 voltage_sensor_align（init() 会把对齐电压钳下去） */
  motor.current_limit = 0.5;   // [A] 首次调试建议 0.3~0.5
  motor.voltage_limit = 6;     // [V]（曾设 0.5 → 对齐电压被钳成 0.5V，电流对齐失败）
  motor.velocity_limit = 20;   // [rad/s]

  /* ---- 串口监视 ---- */
  motor.useMonitoring(Serial);
  motor.monitor_downsample = 20;   // 每 20 次循环一行（0 = 关闭！）
  motor.monitor_variables  = _MON_TARGET | _MON_VEL | _MON_ANGLE | _MON_CURR_Q;

  motor.init();
  motor.disable();                 // BLDCMotor::init() 会拉高 M_EN，先恢复安全态

  if (ok && current_ok) {
    motor.enable();  // SimpleFOC 2.4.0: alignSensor() does not enable the driver; the 10V rail must be on before initFOC
    foc_ready = motor.initFOC();
    motor.disable();
    if (!foc_ready) {
      Serial.println("[ERROR] 编码器或电流相序校准失败，电机保持禁用");
    }
  } else {
    if (!ok) Serial.println("[WARN] 母线不足，未执行 initFOC()；接好主电源后请复位");
    if (!current_ok) Serial.println("[ERROR] 电流采样初始化失败，电机保持禁用");
  }

  motor.target = 0.0;

  command.add('A', doMotor, (char*)"电机 M0");

  Serial.println("电机就绪（单路 M0，电流闭环）");
  Serial.println("发送 A<数值> 设置目标速度 [rad/s]；输入 AM 进入参数调试树");
  _delay(1000);
}

void loop() {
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
  if (motor.enabled == 0) motor.enable();

  motor.loopFOC();     // 内部完成 sensor.update() + 电流采样 + SVPWM
  motor.move();        // 速度环 → 电流环
  motor.monitor();
  command.run();
}
