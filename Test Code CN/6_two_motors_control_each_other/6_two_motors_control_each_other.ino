/*
 * ============================================================================
 *  例程 6：单电机虚拟弹簧（原 "two_motors_control_each_other" 的单电机替代版）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  【为什么改了】
 *  原例程让 M0 与 M1 互锁（motor.move(5*(motor1.shaft_angle - motor.shaft_angle))），
 *  需要两路完整的功率级。但 Mega 的原理图里只有：
 *    · 1 片 FD6287T（三相栅极驱动）
 *    · 6 只 AP30H80Q（一路三相桥）
 *    · 1 个三相端子 J2
 *    · M1 的 IO14 在图上完全悬空
 *  即 M1 的功率级在本板上不存在，双电机例程无法运行。
 *
 *  【本文件做什么】
 *  把"两个电机之间的虚拟弹簧"改成"电机与一个虚拟固定点之间的弹簧"：
 *    τ = K·(rest_angle − shaft_angle) − D·shaft_velocity
 *  松手后电机被拉回 rest_angle，用手拨开能感受到弹性和阻尼，
 *  这正是原例程想演示的"位置力矩互控"手感。
 *
 *  串口指令：
 *    T3.14  设定弹簧平衡点（弧度）
 *    K5     设定刚度 K（默认 3.0）
 *    B0.1   设定阻尼 D（默认 0.05）
 *    Z      把当前轴位置设为新的平衡点（示教方式）
 * ----------------------------------------------------------------------------
 *  SimpleFOC 2.4.0 适配：initFOC() 前 motor.enable()（alignSensor 不自行使能驱动）；
 *  loop 中 enable() 须守卫（enable 会复位 PID 积分器）。
 *  ⚠ 刚度开太大 + 阻尼太小 = 系统欠阻尼，电机会持续振荡并发热。
 *    建议 K 在 1~8、D 在 0.02~0.2 之间调。
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== 板级常量 ============================================================
#define M_EN_PIN     12
#define VIN_ADC_PIN  13
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f
#define POLE_PAIRS   7

// ===== 传感器 / 电机 / 驱动 ================================================
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);

BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);   // 使能 = GPIO12

// ===== 板级公共函数 ========================================================
bool board_ok = false;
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

// ===== 虚拟弹簧参数 ========================================================
float rest_angle = 0;        // 平衡点 [rad]
float stiffness  = 3.0f;     // 刚度 K [V/rad]（torque 模式下输出量就是电压）
float damping    = 0.05f;    // 阻尼 D [V/(rad/s)]

// 死区：抑制静止时的微小振荡与电流噪声（原例程里定义了却没用上）
float dead_zone(float v, float dz) {
  return (fabsf(v) < dz) ? 0.0f : v;
}

// ===== 串口指令 ============================================================
Commander command = Commander(Serial);
void doRest(char* cmd)      { command.scalar(&rest_angle, cmd); }
void doStiffness(char* cmd) { command.scalar(&stiffness, cmd); }
void doDamping(char* cmd)   { command.scalar(&damping, cmd); }
void doZero(char* cmd)      { (void)cmd; rest_angle = motor.shaft_angle; }

void setup() {
  board_ok = board_init();

  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  float vin = get_vin_Volt();
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // 力矩模式：move() 的入参直接是力矩指令（电压等效），没有位置/速度环
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller        = MotionControlType::torque;

  motor.voltage_limit  = 3.0f;    // [V] 弹簧的最大输出，别开太大
  motor.velocity_limit = 40.0f;

  motor.useMonitoring(Serial);
  motor.monitor_variables  = _MON_ANGLE | _MON_VEL;
  motor.monitor_downsample = 20;

  motor.init();
  motor.disable();
  if (board_ok) {
    motor.enable();                             // SimpleFOC 2.4.0：alignSensor() 不会自行使能驱动，对齐前必须先开 10V 轨
    foc_ready = motor.initFOC();
    motor.disable();
    if (!foc_ready) {
      Serial.println("[FOC] 编码器方向/零点校准失败，电机保持禁用");
    }
  } else {
    Serial.println("[BOARD] 欠压，未执行 initFOC；接好主电源后请复位");
  }

  command.add('T', doRest,      (char*)"spring rest angle [rad]");
  command.add('K', doStiffness, (char*)"spring stiffness");
  command.add('B', doDamping,   (char*)"spring damping");
  command.add('Z', doZero,      (char*)"set current position as rest");

  Serial.println(F("Virtual spring ready. T<rad> K<k> B<d> Z"));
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
  if (motor.enabled == 0) motor.enable();                       // 电压恢复后重新使能

  motor.loopFOC();

  // 弹簧 + 阻尼：把转子拉向 rest_angle，速度越快阻尼越大
  float torque = stiffness * (rest_angle - motor.shaft_angle)
               - damping   * motor.shaft_velocity;

  torque = dead_zone(torque, 0.02f);            // 死区，抑制静止抖动
  motor.move(torque);                           // 内部按 voltage_limit 限幅

  command.run();
  motor.monitor();
}
