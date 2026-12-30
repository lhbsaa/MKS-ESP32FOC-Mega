/*
 * ============================================================================
 *  例程 4：闭环速度控制（FOC + AS5600）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  接线：
 *    J2 → 电机三相 A0/B0/C0
 *    J1 → AS5600（SCL=GPIO18, SDA=GPIO19）
 *
 *  串口指令：T10 → 10 rad/s 闭环运行；完整指令集（T/L/P/I/D/M...）已注册，
 *            可用 SimpleFOCStudio 连接串口在线调参
 * ----------------------------------------------------------------------------
 *  相对原版 Test Code CN 的修改：
 *    1. 供电电压改为实测 GPIO13（VIN_MEA），不再写死 12V
 *    2. 新增欠压保护 + 运行期母线监视
 *    3. voltage_limit 12V → 5V：原值等于整个母线电压，目标阶跃时会直接
 *       把满电压加到绕组上，实测电流会瞬间冲到数安培，云台电机几秒就烫手
 *    4. 补上 motor.monitor()：原版只调了 useMonitoring() 却没调用 monitor()，
 *       串口实际上是"哑"的，什么都打不出来
 *    5. 传感器由 loopFOC() 统一刷新，避免同一周期重复 update()
 *    6. SimpleFOC 2.4.0 行为适配（2026-12-27）：
 *       - initFOC() 前必须 motor.enable()（alignSensor() 不会自行使能驱动）
 *       - voltage_sensor_align 提到 6V（3V 对齐偏弱，零点标定不准）
 *    7. Commander 2.4.0 只剩 add(char, callback)：逐条注册 T/L/P/I/D；loop 中的
 *       motor.enable() 必须守卫（enable 会复位全部 PID 积分器，见 BLDCMotor::enable）
 *    8. 新增 FilteredAS5600 毛刺滤波（单步 >0.3 rad 丢弃、连续 200 次坏读重同步），
 *       修 T0 静止偶发抖动（配合磁铁间隙调至 1-2mm 规范）
 * ----------------------------------------------------------------------------
 *  PID 说明（针对 2804 云台电机整定，换电机必须重调）：
 *    P 越大响应越快，过大会啸叫/抖振；I 用来消除稳态误差，过大会过冲。
 *    调参顺序：先置 I 为 0，逐渐加 P 到临界振荡，再退回 50%~70%，最后加 I。
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== 板级常量 ============================================================
#define M_EN_PIN     12     // GPIO12 → M_EN，10V 栅极驱动电源轨
#define VIN_ADC_PIN  13     // GPIO13 → VIN_MEA，分压比 8.5
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f
#define POLE_PAIRS   7

// ===== 传感器 ==============================================================
// AS5600 在电机 PWM 运行时偶发坏角度读数（实测单次可达 ±0.5 rad），经速度计算
// 放大成 ±800 rad/s 尖峰 → PID 猛烈修正 = 抖动。此子类丢弃单步超限读数
//（正常运动每周期最大 ~0.025 rad，门限 0.3 rad 有 12 倍裕量；连续 200 次坏读强制重同步）
class FilteredAS5600 : public MagneticSensorI2C {
public:
    using MagneticSensorI2C::MagneticSensorI2C;   // 继承构造函数（AS5600_I2C 配置）
    uint32_t rejects = 0;
    float getSensorAngle() override {
        float raw = MagneticSensorI2C::getSensorAngle();
        if (!primed) { primed = true; last_acc = raw; return raw; }
        float d = raw - last_acc;
        while (d > _PI)  d -= _2PI;                 // 整圈换向不算跳变
        while (d < -_PI) d += _2PI;
        if (fabsf(d) > 0.3f) {
            rejects++;
            if (++consec > 200) { consec = 0; last_acc = raw; return raw; }
            return last_acc;                        // 丢弃坏读数，保持上一有效值
        }
        consec = 0;
        last_acc = raw;
        return raw;
    }
private:
    float last_acc = 0;
    bool primed = false;
    int consec = 0;
};
FilteredAS5600 sensor = FilteredAS5600(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);

// ===== 电机与驱动 ==========================================================
BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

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

// ===== 目标速度与指令 ======================================================
float target_velocity = 0;                      // [rad/s]

Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_velocity, cmd); }
void doLimit(char* cmd)  { command.scalar(&motor.voltage_limit, cmd); }
void doP(char* cmd)      { command.scalar(&motor.PID_velocity.P, cmd); }
void doI(char* cmd)      { command.scalar(&motor.PID_velocity.I, cmd); }
void doD(char* cmd)      { command.scalar(&motor.PID_velocity.D, cmd); }

void setup() {
  board_ok = board_init();

  // ---- 编码器 ----
  I2Cone.begin(19, 18, 400000UL);               // SDA=19, SCL=18
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);

  // ---- 驱动 ----
  float vin = get_vin_Volt();
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // ---- FOC 与运动控制模式 ----
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller     = MotionControlType::velocity;

  // ---- 速度 PI ----
  motor.PID_velocity.P = 0.05;
  motor.PID_velocity.I = 0.4;                   // I 过大会加剧低速黏滑抖动（windup→突破→过冲循环）
  motor.PID_velocity.D = 0;
  motor.LPF_velocity.Tf = 0.03;                 // 速度低通，抑制编码器噪声（低速黏滑：Tf 越大越顺）
  motor.PID_velocity.output_ramp = 300;         // [V/s] 输出斜率限制，突破静摩擦瞬间更温和
  // ---- 限幅 ----
  motor.voltage_limit  = 5;                     // [V] 原版 12V 过激，见文件头说明
  motor.velocity_limit = 40;                    // [rad/s]
  motor.voltage_sensor_align = 6;               // [V] 3V 对齐偏弱，零点标定不准；6V 更可靠

  // ---- 串口监视 ----
  motor.useMonitoring(Serial);
  motor.monitor_variables  = _MON_TARGET | _MON_VEL | _MON_ANGLE;
  motor.monitor_downsample = 50;

  // ---- 初始化 ----
  motor.init();
  motor.disable();                              // BLDCMotor::init() 会打开 M_EN，先恢复安全态
  if (board_ok) {
    motor.enable();                             // SimpleFOC 2.4.0：alignSensor() 不会自行使能驱动，对齐前必须先开 10V 轨
    foc_ready = motor.initFOC();                // 需要 10V 驱动轨，并检查校准结果
    motor.disable();
    if (!foc_ready) {
      Serial.println("[FOC] 编码器方向/零点校准失败，电机保持禁用");
    }
  } else {
    Serial.println("[BOARD] 欠压，未执行 initFOC；接好主电源后请复位");
  }

  // SimpleFOC 2.4.0 移除了 add(motor) 整电机注册，只能逐条注册：
  command.add('T', doTarget, (char*)"target velocity [rad/s]");
  command.add('L', doLimit,  (char*)"voltage limit [V]");
  command.add('P', doP,      (char*)"velocity PID P");
  command.add('I', doI,      (char*)"velocity PID I");
  command.add('D', doD,      (char*)"velocity PID D");

  Serial.println(F("Motor ready. Input T<value> to set velocity."));
}

void loop() {
  // 欠压保护：关断功率级并停在这里（仍可通过串口查看状态）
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
  // ⚠ enable() 会复位所有 PID 积分器（BLDCMotor.cpp），绝不能每圈调用——
  //   否则 I 项永远清零，控制器退化成纯 P，低速电压不足转不起来
  if (motor.enabled == 0) motor.enable();
  motor.loopFOC();
  motor.move(target_velocity);

  command.run();
  motor.monitor();
}
