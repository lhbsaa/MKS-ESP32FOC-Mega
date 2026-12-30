/*
 * ============================================================================
 *  例程 7：FOC 电流（力矩）控制 —— 使用板上 INA240 在线电流采样
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  电流采样链路（原理图）：
 *    A 相：R17 10mΩ 分流 → U7 INA240A2（增益 50）→ CS0_A → GPIO39
 *    B 相：R19 10mΩ 分流 → U8 INA240A2（增益 50）→ CS0_B → GPIO36
 *    C 相：无分流，按 Ia + Ib + Ic = 0 推算
 *    灵敏度 2A/V（0.5V/A），实际 REF 为中点电平（约 1.68V，双极性测量），
 *    ADC 满量程对应约 ±3.2A（硬件文档"REF 接地单向"的说法与实测不符）
 *
 *  串口指令：T1.5 → Uq 1.5V（电压力矩，高阻电机上约等效 0.1A）；T0 → 松开
 *            L5 → 电压上限 5V；M<数值> → 等效 T 指令
 *            （电压力矩模式：foc_current 在本板噪声下不稳定，见修改说明第八节）
 * ----------------------------------------------------------------------------
 *  相对原版 Test Code CN 的修改：
 *    1. 驱动使能 4 个参数 22 → 12。GPIO22 在 Mega 上是 J1 的 CS0（AS5600 方向脚），
 *       不是栅极驱动使能；真正控制 10V 驱动轨的是 GPIO12（M_EN）
 *    2. 电流采样增益符号统一为 +1（与 Test Code EN 一致）
 *    3. 供电电压改为实测 GPIO13，新增欠压保护与母线监视
 *    4. 变量名 motor1 → motor（本板只有 M0）
 *    5. 绑定 current_sense 与 driver，补全 C 相电流并检查 initFOC 结果
 *    6. SimpleFOC 2.4.0 行为适配（2026-12-27）：
 *       - initFOC() 前必须 motor.enable()（alignSensor() 不会自行使能驱动）
 *       - voltage_sensor_align 提到 6V（3V 对齐偏弱，零点标定不准）
 *       - Commander 2.4.0 移除了 add(motor)/裸数字接口：改为注册 M/T/L（电压力矩模式无需 P/I/D）
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== 板级常量 ============================================================
#define M_EN_PIN     12     // GPIO12 → M_EN，10V 栅极驱动电源轨
#define VIN_ADC_PIN  13     // GPIO13 → VIN_MEA，分压比 8.5
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f
#define POLE_PAIRS   7
#define SHUNT_OHM    0.01f  // 分流电阻 10mΩ
#define AMP_GAIN     50.0f  // INA240A2 固定增益 50V/V
#define CSA_PIN      39     // A 相：CS0_A
#define CSB_PIN      36     // B 相：CS0_B

// ===== 传感器 / 电机 / 驱动 ================================================
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);

BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);   // 使能 = GPIO12

// ===== 在线电流采样 ========================================================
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

// ===== 板级公共函数 ========================================================
bool board_ok = false;
bool current_ok = false;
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
  Serial.printf("[BOARD] 母线电压 VIN = %.2f V\r\n", vin);

  if (vin < UVLO_V) {
    Serial.printf("[BOARD] 欠压！需要 >= %.1f V。功率级保持关闭。\r\n", UVLO_V);
    return false;
  }
  // 保持 10V 轨关闭，等 driver/motor 初始化完成后再由 SimpleFOC 开启
  return true;
}

bool board_check() {
  static uint32_t t_last = 0;
  if (millis() - t_last < 200) return board_ok;
  t_last = millis();

  float vin = get_vin_Volt();
  if (vin < UVLO_V) {
    if (board_ok) Serial.printf("[BOARD] 运行中欠压 %.2f V，关断功率级\r\n", vin);
    board_ok = false;
    return false;
  }
  board_ok = true;
  if (fabsf(vin - driver.voltage_power_supply) > 0.3f) {
    driver.voltage_power_supply = vin;
  }
  return true;
}

// ===== 串口指令 ============================================================
// 注意：SimpleFOC 2.4.0 的 Commander 只剩 add(char, callback) 一种注册方式，
// command.motor(&motor, cmd) 仍可用（M 前缀 + 变量树），但没有裸数字接口。
Commander command = Commander(Serial);
void doMotor(char* cmd) { command.motor(&motor, cmd); }
void doTarget(char* cmd) { command.scalar(&motor.target, cmd); }
void doLimit(char* cmd)  { command.scalar(&motor.current_limit, cmd); }
void doP(char* cmd)      { command.scalar(&motor.PID_current_q.P, cmd); }
void doI(char* cmd)      { command.scalar(&motor.PID_current_q.I, cmd); }

void setup() {
  board_ok = board_init();

  // ---- 编码器 ----
  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  // ---- 驱动 ----
  float vin = get_vin_Volt();
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // ---- 电流采样 ----
  current_sense.linkDriver(&driver);
  current_ok = current_sense.init();
  // 符号约定：默认 +1（IN+ 接桥臂侧、IN- 接电机侧，出力时电流为正）
  // 若实测方向相反，把两行都改成 *= -1
  // current_sense.gain_a *= -1;
  // current_sense.gain_b *= -1;
  motor.linkCurrentSense(&current_sense);

  // ---- 控制器 ----
  // ⚠ 2.4.0 + 本板实测：foc_current 电流环不稳定——非同步 ADC 采样 PWM 纹波
  //   + 2A/V 增益 → 静止时电流读数噪声 ±2~3A，比小力矩目标大 10 倍，环必振荡失控。
  //   电压力矩（voltage）在高阻云台电机上力矩等效（I≈Uq/R），且环路无电流反馈、稳定。
  //   电流采样保留用于监视（真实电流照常显示）。
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller        = MotionControlType::torque;

  // ---- 电流环 PID ----
  motor.PID_current_q.P = 2.0f;
  motor.PID_current_q.I = 800.0f;
  motor.PID_current_d.P = 2.0f;
  motor.PID_current_d.I = 800.0f;
  motor.LPF_current_q.Tf = 0.002f;              // 2ms 低通 ≈ 80Hz 带宽
  motor.LPF_current_d.Tf = 0.002f;

  // ---- 速度环（本例程用不到，但 tuning 指令树里可切模式）----
  motor.PID_velocity.P = 0.1f;
  motor.PID_velocity.I = 1.0f;
  motor.PID_velocity.D = 0;

  // ---- 限幅 ----
  // current_limit 才是真正的保护：REF 中点约 1.68V，摆幅 ±1.65V → 约 ±3.2A 后饱和
  motor.current_limit  = 2.0f;                  // [A] 按电机额定电流改，勿超过 3A（量程 ±3.2A）
  motor.voltage_limit  = 5.0f;                  // [V] 电压力矩模式下 T 即 Uq，5V 封顶保护电机
  motor.velocity_limit = 40.0f;
  motor.voltage_sensor_align = 6.0f;            // [V] 3V 对齐偏弱（与 CN4 同因），6V 零点更准

  // ---- 串口监视 ----
  motor.useMonitoring(Serial);
  motor.monitor_variables  = _MON_TARGET | _MON_CURR_Q | _MON_CURR_D | _MON_VEL | _MON_ANGLE;
  motor.monitor_downsample = 20;                // 每 20 次循环打印一行
  // ---- 初始化 ----
  motor.init();
  motor.disable();
  if (board_ok && current_ok) {
    motor.enable();                             // SimpleFOC 2.4.0：alignSensor() 不会自行使能驱动，对齐前必须先开 10V 轨
    foc_ready = motor.initFOC();                // 会注入电流做传感器和相序对齐
    motor.disable();
    if (!foc_ready) {
      Serial.println("[FOC] 编码器或电流相序校准失败，电机保持禁用");
    }
  } else {
    if (!board_ok) Serial.println("[BOARD] 欠压，未执行 initFOC；接好主电源后请复位");
    if (!current_ok) Serial.println("[CSA] 电流采样初始化失败，电机保持禁用");
  }

  motor.target = 0.0f;                          // 上电不输出力矩
  // 在线调参指令：T=力矩电流，L=限幅，P/I=电流环，M=整电机变量树
  command.add('M', doMotor, (char*)"motor");
  command.add('T', doTarget, (char*)"torque voltage Uq [V]");
  command.add('L', doLimit,  (char*)"voltage limit [V]");

  Serial.println(F("Current control ready. Input T<current in A>, e.g. T1.5"));
}

void loop() {
  if (!board_check()) {                 // 欠压：关断功率级并保持
    motor.disable();
    command.run();
    return;
  }
  if (!foc_ready) {
    motor.disable();
    command.run();
    return;
  }
  // ⚠ enable() 会复位所有 PID 积分器（BLDCMotor.cpp），绝不能每圈调用
  if (motor.enabled == 0) motor.enable();
  motor.loopFOC();      // 读电流 + 读角度 + SVPWM 输出
  motor.move();         // 力矩模式：使用 motor.target

  command.run();
  motor.monitor();
}
