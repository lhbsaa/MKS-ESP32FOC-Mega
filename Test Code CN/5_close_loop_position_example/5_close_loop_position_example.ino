/*
 * ============================================================================
 *  例程 5：闭环位置控制（FOC + AS5600）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  接线：J2 → 电机三相；J1 → AS5600（SCL=18, SDA=19）
 *
 *  串口指令：T3.14 → 转到 180°（弧度，可多圈累加，如 T12.56 = 2 圈）
 * ----------------------------------------------------------------------------
 *  相对原版 Test Code CN 的修改：
 *    1. 原版 loop() 里打印 sensor1.getAngle()，但全文没有定义 sensor1 → 编译报错，已删除
 *    2. 供电电压改为实测 GPIO13（VIN_MEA），不再写死 12V
 *    3. 新增欠压保护 + 运行期母线监视
 *    4. 补上 motor.monitor()（原版只配置不调用，串口无输出）
 *    5. 增加 output_ramp，目标突变时不至于"猛地一甩"
 *    6. 传感器由 loopFOC() 统一刷新，避免同一周期重复 update()
 *    7. SimpleFOC 2.4.0 行为适配：initFOC() 前 motor.enable()；Commander 逐条注册
 *       T/L/P/I/D；I 6.0→0.4、voltage_limit 1→5、LPF_velocity.Tf 0.03（防猛甩/黏滑）
 *    8. 新增 FilteredAS5600 毛刺滤波（T0 保持 std 0.002 rad）
 * ----------------------------------------------------------------------------
 *  调参提示（2804 云台电机）：
 *    P_angle.P 决定"位置误差 → 目标速度"的比例；P 太大整机会来回振荡。
 *    正常手感：给出 T3.14 后电机平稳加速、到位后轻微回摆一次即停。
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== 板级常量 ============================================================
#define M_EN_PIN     12     // GPIO12 → M_EN（10V 栅极驱动电源）
#define VIN_ADC_PIN  13     // GPIO13 → VIN_MEA，分压比 8.5
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f
#define POLE_PAIRS   7

// ===== 传感器 ==============================================================
// AS5600 在电机 PWM 运行时偶发坏角度读数（实测单次可达 ±0.5 rad），经整圈累计逻辑
// 放大成 ±2π 的位置跳变 → 移动中抖动。此子类丢弃单步超限读数：
// 正常运动每周期最大 ~0.025 rad（40 rad/s @ 1.7kHz），门限 0.3 rad 有 12 倍裕量；
// 连续 200 次坏读则强制重同步，避免传感器故障时角度永久冻结。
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

// ===== 目标角度与指令 ======================================================
float target_angle = 0;                         // [rad]

Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_angle, cmd); }
void doLimit(char* cmd)  { command.scalar(&motor.voltage_limit, cmd); }
void doP(char* cmd)      { command.scalar(&motor.PID_velocity.P, cmd); }
void doI(char* cmd)      { command.scalar(&motor.PID_velocity.I, cmd); }
void doD(char* cmd)      { command.scalar(&motor.PID_velocity.D, cmd); }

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

  // ---- FOC 与模式 ----
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller     = MotionControlType::angle;

  // ---- 速度环（内环） ----
  motor.PID_velocity.P = 0.05f;                  // 换电机必须重调
  motor.PID_velocity.I = 0.4f;                  // I 过大（6.0）会在位置保持时低速黏滑抖动
  motor.LPF_velocity.Tf = 0.03f;

  // ---- 位置环（外环） ----
  motor.P_angle.P = 20.0f;
  // 目标阶跃时限速爬升，避免"猛甩"；单位 V/s，可按手感增减
  motor.P_angle.output_ramp = 1000.0f;

  // ---- 限幅 ----
  motor.voltage_limit  = 5.0f;                  // 1V 会卡死移动过程的上限（巡航无余量→抖动）；上限只是封顶，保持时电流仍小                  // [V] 位置保持不需要大电压
  motor.velocity_limit = 20.0f;                 // [rad/s]

  // ---- 串口监视 ----
  motor.useMonitoring(Serial);
  motor.monitor_variables  = _MON_TARGET | _MON_ANGLE | _MON_VEL;
  motor.monitor_downsample = 10;                // 每 10 次循环一行

  // ---- 初始化 ----
  motor.init();
  motor.disable();                              // BLDCMotor::init() 会打开 M_EN，先恢复安全态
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

  command.add('T', doTarget, (char*)"target angle [rad]");
  command.add('L', doLimit,  (char*)"voltage limit [V]");
  command.add('P', doP,      (char*)"velocity PID P");
  command.add('I', doI,      (char*)"velocity PID I");
  command.add('D', doD,      (char*)"velocity PID D");

  Serial.println(F("Motor ready. Input T<angle in rad>."));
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
  motor.move(target_angle);

  command.run();
  motor.monitor();
  static uint32_t t_rj = 0;                     // 传感器坏读计数：有变化才打印，便于观察毛刺率
  if (millis() - t_rj > 2000) {
    t_rj = millis();
    static uint32_t last_rejects = 0;
    if (sensor.rejects != last_rejects) {
      last_rejects = sensor.rejects;
      Serial.printf("[SENSOR] angle rejects = %lu\r\n", sensor.rejects);
    }
  }
}
