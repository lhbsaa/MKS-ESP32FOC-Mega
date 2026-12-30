/*
 * ============================================================================
 *  例程 8：单电机虚拟旋钮（原 "knob_and_motor" 的单电机替代版）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  【为什么改了】
 *  原例程用 M0 当"旋钮"（力矩模式）、M1 当"被调电机"（速度模式）：
 *      motor.move (5*(motor1.shaft_velocity/10 - motor.shaft_angle));
 *      motor1.move(10*dead_zone(motor.shaft_angle));
 *  Mega 只有一路功率级（1 片 FD6287T、6 只 MOS、1 个三相端子），M1 不存在，
 *  因此"旋钮调另一台电机"这件事在本板上做不了。
 *
 *  【本文件做什么】
 *  把 M0 本身做成一个"带档位的虚拟旋钮"：
 *      τ = −D·ω − K·sin(N·θ)
 *    · 阻尼项 −D·ω 让你转动时感到粘滞阻力（像编码器旋钮）
 *    · 棘轮项 −K·sin(N·θ) 让轴每 2π/N 停一下（像带档位的电位器）
 *  这在旋钮/调音台/机器人关节示教器上是常见做法，而且只用一路电机。
 *
 *  串口指令：
 *    N24    设置档位数（0 或 1 = 取消档位，变成纯阻尼旋钮）
 *    K0.35  设置档位强度
 *    B0.03  设置阻尼大小
 * ----------------------------------------------------------------------------
 *  ⚠ 阻尼 B 太小 → 手一拨轴会长时间荡；档位强度 K 太大 → 过档时"咔咔"抽动。
 *    建议 B: 0.01~0.1，K: 0.1~0.5。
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

// ===== 旋钮参数 ============================================================
int   detents   = 24;        // 档位数（每圈 24 档 = 15°一档）
float detent_k  = 0.35f;     // 档位强度 [V]
float damping   = 0.03f;     // 阻尼 [V/(rad/s)]

// ===== 串口指令 ============================================================
Commander command = Commander(Serial);
float tmp_f = 0;                                   // scalar() 需要 float 指针
void doDetents(char* cmd)  { command.scalar(&tmp_f, cmd); detents  = (int)tmp_f; }
void doDetentK(char* cmd)  { command.scalar(&detent_k, cmd); }
void doDamping(char* cmd)  { command.scalar(&damping, cmd); }

void setup() {
  board_ok = board_init();
  tmp_f = (float)detents;

  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);
  motor.linkSensor(&sensor);
  // 2.4.0 注意：Sensor::getVelocity() 有 100µs 节流（min_elapsed_time）——本例程
  // loop 极快（~10kHz），采样间隔永远卡在阈值上 → 速度估计冻结在陈旧值，
  // 阻尼项 -B·ω 失效。置 0 让每圈都更新（静止时读数≈0，手转时真实跟踪）。
  sensor.min_elapsed_time = 0.0f;

  float vin = get_vin_Volt();
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // 力矩模式：手工合成"阻尼 + 棘轮"的力矩，不用速度/位置环
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller        = MotionControlType::torque;

  motor.voltage_limit  = 2.0f;    // [V] 旋钮不需要大力矩，限住更安全
  motor.velocity_limit = 40.0f;

  motor.useMonitoring(Serial);
  motor.monitor_variables  = _MON_ANGLE | _MON_VEL;
  motor.monitor_downsample = 30;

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

  command.add('N', doDetents, (char*)"detent count per turn");
  command.add('K', doDetentK, (char*)"detent strength [V]");
  command.add('B', doDamping, (char*)"damping [V/(rad/s)]");

  Serial.println(F("Virtual knob ready. Turn the shaft by hand!"));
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

  // 阻尼：抵抗转动，手感像黏油旋钮
  float torque = -damping * motor.shaft_velocity;

  // 棘轮：势能 U = −A·cos(N·θ) 的梯度 ⇒ τ = −A·N·sin(N·θ)
  // 极值点在 θ = k·2π/N，即每档 2π/N 弧度
  if (detents > 1) {
    torque += -detent_k * sinf((float)detents * motor.shaft_angle);
  }

  motor.move(torque);

  command.run();
  motor.monitor();
}
