/*
 * ============================================================================
 *  例程 1：开环速度控制（Open-loop velocity）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道可用（全板只有 1 片 FD6287T + 6 只 MOS）
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  接线（M0）：
 *    J2 电机三相 → A0 / B0 / C0
 *    J1 编码器   → 开环不需要接
 *    U1 电源     → 12~24V（注意：本板 VIN 侧没有保险丝，建议外接保险或限流电源）
 *
 *  串口指令：输入 "T10" → 10 rad/s；"T0" → 停止；上电默认 5 rad/s
 * ----------------------------------------------------------------------------
 *  相对原版 Test Code CN 的修改（依据《MKS ESP32 FOC Mega 硬件与引脚配置表》）：
 *    1. 供电电压不再写死 12V，改为实测 GPIO13（VIN_MEA，分压比 8.5）
 *    2. 新增欠压保护（UVLO 11.1V），欠压时关断 10V 栅极驱动轨
 *    3. 新增运行期母线电压监视，母线变化时同步修正 SVPWM 调制比
 *    4. 所有引脚/参数改为具名常量，并标注原理图出处
 *    5. SimpleFOC 2.4.0：开环电压施加移入 loopFOC()，loop 中 loopFOC()+move()
 *       都要调；pwm_frequency 提到 50kHz 消除高频啸叫
 * ----------------------------------------------------------------------------
 *  ⚠ 开环没有编码器、没有电流环：低速/堵转时电流很大，电机和 MOS 都会快速发热。
 *    连续开环运行请控制在 1 分钟以内（见 Test Code EN\Readme.txt）。
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== 板级常量 ============================================================
#define M_EN_PIN     12     // GPIO12 → M_EN → BL9342 的 EN，控制 10V 栅极驱动电源轨
#define VIN_ADC_PIN  13     // GPIO13 → VIN_MEA，R10 7.5kΩ 上 / R11 1kΩ 下
#define VIN_RATIO    8.5f   // 分压比 (7.5+1)/1；24V 时 ADC 端约 2.82V，接近 11dB 档上限
#define UVLO_V       11.1f  // 欠压门限 [V]，低于此值不允许打开功率级
#define POLE_PAIRS   7      // 极对数：2804 / 2808 云台电机为 7，按实际电机修改

// ===== 电机与驱动实例 ======================================================
BLDCMotor motor = BLDCMotor(POLE_PAIRS);

// Driver3PWM(相A, 相B, 相C, 使能)
//   相A/B/C = GPIO32/33/25 → PA0/PB0/PC0 → FD6287T 的 HIN1..3 与 LIN1#..3#（3-PWM 互补）
//   使能    = GPIO12 → M_EN。注意：GPIO22 是 J1 的 CS0(AS5600 方向脚)，不能当使能！
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

// ===== 板级公共函数 ========================================================
bool board_ok = false;

// 读取母线电压 [V]
float get_vin_Volt() {
  // 注意：GPIO13 属于 ADC2，一旦启用 WiFi / 蓝牙，ADC2 就不可用了
  return analogReadMilliVolts(VIN_ADC_PIN) * VIN_RATIO / 1000.0f;
}

// 上电自检：只测量 + 打印，不阻塞 —— 这样仅用 USB 供电时也能烧录和看串口
bool board_init() {
  Serial.begin(115200);
  _delay(300);                                  // 等 USB 串口枚举
  analogReadResolution(12);
  analogSetPinAttenuation(VIN_ADC_PIN, ADC_11db);

  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, LOW);                  // 先关 10V 轨，等配置完再开

  float vin = get_vin_Volt();
  Serial.printf("[BOARD] 母线电压 VIN = %.2f V\r\n", vin);

  if (vin < UVLO_V) {
    Serial.printf("[BOARD] 欠压！需要 >= %.1f V。功率级保持关闭（可用 USB 供电调试）。\r\n", UVLO_V);
    return false;
  }
  // 保持 10V 轨关闭，等 driver/motor 初始化完成后再由 SimpleFOC 开启
  return true;
}

// 运行期母线监视：每 200ms 采样一次，过低则关断，正常则修正调制比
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
  // 母线变化时同步修正调制比。否则 SimpleFOC 一直按开机时的电压算占空比，
  // 母线跌落时会实际输出过大的占空比 → 过流 / 过热
  if (fabsf(vin - driver.voltage_power_supply) > 0.3f) {
    driver.voltage_power_supply = vin;
  }
  return true;
}

// ===== 目标速度与串口指令 ==================================================
float target_velocity = 5;                      // [rad/s] 上电默认 5 rad/s

Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_velocity, cmd); }

void setup() {
  board_ok = board_init();

  float vin = get_vin_Volt();
  // 母线未上电时给一个安全占位值，避免 voltage_power_supply = 0 造成除零
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.pwm_frequency = 50000;         // 开关频率提到超声波段，消除线圈啸叫（实际频率以 MCPWM 配置为准，25~50kHz）
  driver.init();
  motor.linkDriver(&driver);

  // 开环电压上限：云台电机(2804)建议 1~4V，航模电机建议 0.5~1V。
  // 太高会过热，甚至烧毁电机或功率管 —— 这是本板最容易出事故的参数。
  motor.voltage_limit  = 3.0f;   // [V]
  motor.velocity_limit = 40.0f;  // [rad/s]

  // 开环速度模式：不做 FOC，直接按目标速度给定三相正弦电压
  motor.controller = MotionControlType::velocity_openloop;

  motor.init();
  motor.disable();                       // BLDCMotor::init() 会拉高 M_EN，先恢复安全态

  // T 指令：设置目标速度
  command.add('T', doTarget, (char*)"target velocity");

  Serial.println("Motor ready!");
  Serial.println("Set target velocity [rad/s], e.g. T10");
  _delay(1000);
}

void loop() {
  // 欠压保护：不满足条件时关断功率级，直接返回（安全模式）
  if (!board_check()) {
    motor.disable();
    command.run();
    return;
  }
  if (motor.enabled == 0) motor.enable();                       // 电压恢复后重新使能；重复调用无副作用

  motor.loopFOC();                      // SimpleFOC 2.4.0 起：开环电压施加移入 loopFOC()，move() 只计算指令
  motor.move(target_velocity);

  command.run();
}
