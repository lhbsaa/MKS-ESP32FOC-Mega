/*
 * ============================================================================
 *  例程 10：三相桥"步进式"开环定位（替代原步进电机例程）
 *  硬件：MKS ESP32 FOC Mega —— 仅 M0 通道（3 个半桥）
 *  库  ：SimpleFOC 2.4.0（2026-12 编译验证；未装机实测（无步进电机））
 * ----------------------------------------------------------------------------
 *  【为什么必须改】
 *  原例程用 StepperDriver4PWM(33, 32, 26, 27, 22, 12) 驱动两相四线步进电机。
 *  两相步进需要 2 个完整 H 桥 = 4 个半桥 = 8 只 MOS，而 Mega 上：
 *    · FD6287T 只有 1 片（三相驱动）
 *    · AP30H80Q 只有 6 只（Q3~Q8，构成 1 个三相桥）
 *    · 三相端子只有 J2 一个
 *    · 原代码里 M1 的 IO14 在原理图上完全悬空
 *  所以 StepperDriver4PWM 在本板上没有任何可用引脚，原例程无法运行。
 *
 *  【本文件做什么】
 *  用 M0 的三相桥 + angle_openloop 实现"步进式"定位：
 *  每 500ms 前进 15°（π/12），走满一圈自动反向，像步进电机一样一格一格走。
 *  内部用软斜坡把"目标角度"缓慢推向"目标格"，避免开环直接跳变导致失步。
 *
 *  串口指令：
 *    T3.14  直接指定目标角度（弧度），会退出自动步进
 *    R      重新进入自动步进演示
 *
 *  SimpleFOC 2.4.0：开环电压施加移入 loopFOC()，loop 中 loopFOC()+move() 都要调。
 * ----------------------------------------------------------------------------
 *  若确实要驱动两相步进电机，硬件上只有一条路：
 *    绕组 1 接 A-B（用一个全桥），绕组 2 接 C 相与"外部电容中点"（自建 VIN/2，
 *    需要 2 只 ≥470µF/35V 电容 + 均压电阻）。这属于改板，不建议在成品板上做。
 * ============================================================================
 */

#include <SimpleFOC.h>

// ===== 板级常量 ============================================================
#define M_EN_PIN     12     // GPIO12 → M_EN（10V 栅极驱动电源）
#define VIN_ADC_PIN  13     // GPIO13 → VIN_MEA，分压比 8.5
#define VIN_RATIO    8.5f
#define UVLO_V       11.1f
#define POLE_PAIRS   7

// ===== 步进演示参数 ========================================================
#define STEP_RAD       (PI / 12.0f)   // 每步 15°
#define STEP_PERIOD_MS 500            // 每步停留时间
#define RAMP_RATE      3.0f           // 目标角度爬升速度 [rad/s]
#define STEPS_PER_REV  24             // 360° / 15°

// ===== 电机与驱动 ==========================================================
BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, M_EN_PIN);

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

// ===== 步进状态 ============================================================
float goal_angle   = 0;      // 目标格位置 [rad]
float target_angle = 0;      // 实际下发的目标（软斜坡跟随 goal_angle）
bool  auto_mode    = true;   // 自动步进演示
int   step_index   = 0;      // 当前第几格
int   step_direction = 1;    // 1=正转，-1=反转

uint32_t t_last_step = 0;
uint32_t t_last_ctrl = 0;

// ===== 串口指令 ============================================================
Commander command = Commander(Serial);
void doTarget(char* cmd) {
  command.scalar(&goal_angle, cmd);
  auto_mode = false;                            // 手动给定则退出自动演示
}
void doAuto(char* cmd) { (void)cmd; auto_mode = true; }

void setup() {
  board_ok = board_init();

  float vin = get_vin_Volt();
  driver.voltage_power_supply = (vin > 1.0f) ? vin : 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // 开环位置模式：目标角度直接映射成电角度，没有编码器反馈
  motor.controller     = MotionControlType::angle_openloop;
  motor.voltage_limit  = 1.5f;    // [V] 步进定位只需小电压，避免堵转发热
  motor.velocity_limit = 20.0f;

  motor.init();
  motor.disable();                       // BLDCMotor::init() 会拉高 M_EN，先恢复安全态

  command.add('T', doTarget, (char*)"target angle [rad]");
  command.add('R', doAuto,   (char*)"restart auto step demo");

  t_last_step = millis();
  t_last_ctrl = millis();

  Serial.println(F("Step-index demo ready. 15deg per step."));
}

void loop() {
  if (!board_check()) {                 // 欠压：关断功率级并保持
    motor.disable();
    command.run();
    return;
  }
  motor.enable();                       // 电压恢复后重新使能

  uint32_t now = millis();

  // ---- 自动步进：每 STEP_PERIOD_MS 走一格，走到 ±一圈后反向 ----
  if (auto_mode && (now - t_last_step >= STEP_PERIOD_MS)) {
    t_last_step = now;
    goal_angle += step_direction * STEP_RAD;
    step_index++;
    if (step_index >= STEPS_PER_REV) {
      step_index = 0;
      step_direction = -step_direction;         // 到整圈边界后反向，不瞬跳回零
    }
    Serial.printf("[STEP] #%d  goal=%.2f rad (%.0f deg)\r\n",
                  step_index, goal_angle, goal_angle * 180.0f / PI);
  }

  // ---- 软斜坡：按 RAMP_RATE 把 target_angle 推向 goal_angle ----
  // 开环模式下目标角度突变 = 电压矢量瞬间跳变，转子很可能跟不上而失步，
  // 所以必须自己限速。
  float dt = (now - t_last_ctrl) / 1000.0f;
  t_last_ctrl = now;
  float err  = goal_angle - target_angle;
  float step = RAMP_RATE * dt;
  if (err >  step) err =  step;
  if (err < -step) err = -step;
  target_angle += err;

  motor.loopFOC();                      // SimpleFOC 2.4.0 起：开环电压施加移入 loopFOC()，move() 只计算指令
  motor.move(target_angle);

  command.run();
}
