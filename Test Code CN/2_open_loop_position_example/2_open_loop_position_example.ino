/*
 * ============================================================================
 *  例程 2：开环位置控制（Open-loop angle）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道可用
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  串口指令：输入 "T3.14" → 转到 180°（弧度制）；上电默认停在 0 rad
 * ----------------------------------------------------------------------------
 *  相对原版 Test Code CN 的修改：
 *    1. 原版 setup() 里有 "motor1.init();" 但全文没有定义 motor1 → 编译报错，已删除
 *    2. 原版 voltage_limit = 12V（= 满母线电压）对云台电机是危险值：
 *       开环位置是"用固定电压硬顶住"，长时间堵转电流可达 1A 以上，会烧电机。
 *       Mega 上改为 2.0V，并按实际电机微调。
 *    3. 供电电压改为实测 GPIO13（VIN_MEA），不再写死 12V
 *    4. 新增欠压保护与运行期母线监视
 *    5. 变量名 target_velocity → target_angle（原版命名与实际含义不符）
 *    6. SimpleFOC 2.4.0：开环电压施加移入 loopFOC()，loop 中 loopFOC()+move() 都要调
 * ----------------------------------------------------------------------------
 *  ⚠ 开环位置控制不是闭环定位：它只是"把转子拖到某个电角度并保持"，
 *    没有编码器反馈，负载一变位置就丢。定位精度要求高请用例程 5。
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== 板级常量 ============================================================
#define M_EN_PIN     12     // GPIO12 → M_EN → BL9342 EN（10V 栅极驱动电源）
#define VIN_ADC_PIN  13     // GPIO13 → VIN_MEA，分压比 8.5
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f  // 欠压门限 [V]
#define POLE_PAIRS   7      // 极对数：按实际电机修改（2804 云台 = 7）

// ===== 电机与驱动实例 ======================================================
BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);   // 使能 = GPIO12

// ===== 板级公共函数 ========================================================
bool board_ok = false;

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

// ===== 目标角度与串口指令 ==================================================
float target_angle = 0;                         // [rad] 目标角度

Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_angle, cmd); }

void setup() {
  board_ok = board_init();

  float vin = get_vin_Volt();
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // 开环位置：这个电压就是"硬顶住转子"的电压，越小越安全但力矩越小
  motor.voltage_limit  = 2.0f;    // [V]  原版为 12V，对云台电机过热风险高
  motor.velocity_limit = 15.0f;   // [rad/s] 开环位置切换时的最大追赶速度

  // 开环位置模式：目标值直接是电角度
  motor.controller = MotionControlType::angle_openloop;

  motor.init();
  motor.disable();                       // BLDCMotor::init() 会拉高 M_EN，先恢复安全态

  // T 指令：设置目标角度（弧度）
  command.add('T', doTarget, (char*)"target angle [rad]");

  Serial.println("Motor ready!");
  Serial.println("Set target angle [rad], e.g. T3.14");
  _delay(1000);
}

void loop() {
  if (!board_check()) {                 // 欠压：关断功率级并保持
    motor.disable();
    command.run();
    return;
  }
  if (motor.enabled == 0) motor.enable();                       // 电压恢复后重新使能

  motor.loopFOC();                      // SimpleFOC 2.4.0 起：开环电压施加移入 loopFOC()，move() 只计算指令
  motor.move(target_angle);

  command.run();
}
