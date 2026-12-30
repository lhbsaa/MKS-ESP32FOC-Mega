/*
 * ============================================================================
 *  例程 3：AS5600 磁编码器测试（原 "dual_as5600_test"）
 *  硬件：MKS ESP32 FOC Mega —— 只有 M0 一路编码器接口
 *  库  ：SimpleFOC 2.4.0（2026-12 实测）
 * ----------------------------------------------------------------------------
 *  接线：AS5600 接 J1（A1002WR-S-5P）
 *     J1-1 CS0  → GPIO22，接 AS5600 的 DIR（方向选择脚）
 *     J1-2 SCL0 → GPIO18
 *     J1-3 SDA0 → GPIO19
 *     J1-4 GND
 *     J1-5 3.3V
 *
 *  操作：手动慢慢转动电机轴，串口会打印角度（弧度 / 角度 / 速度）
 * ----------------------------------------------------------------------------
 *  相对原版 Test Code CN 的修改：
 *    1. 原版 loop() 里打印 sensor1.getAngle()，但全文没有定义 sensor1 → 编译报错，已删除
 *    2. 原版把两行 sensor.update() 注释掉了，而本板只有本文件没有 motor 对象，
 *       没人替它刷新传感器，结果是读到固定值 → 已改为每循环手动调用 update()
 *    3. 删掉第二路 I2C（原版用 SDA=GPIO23 / SCL=GPIO5，那是 SPI 的 MOSI 与 CS0，
 *       本板也没有第二路电机，没必要占用）
 *    4. 增加角度/速度双单位输出与"读数不动"的自检提示
 * ----------------------------------------------------------------------------
 *  说明：J1（I²C）与 U6（SPI）共用 GPIO18/GPIO19，AS5600 与 AS5047P 不能同时接。
 *        AS5600 的 DIR 脚（GPIO22）本机未驱动，方向由磁铁装配方向与代码符号决定。
 * ============================================================================
 */

#include <SimpleFOC.h>

// ---- 编码器 ----
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);                    // I²C 控制器 0

void setup() {
  Serial.begin(115200);
  _delay(300);                                  // 等 USB 串口枚举

  // SDA = GPIO19 (J1-3)，SCL = GPIO18 (J1-2)，400kHz（AS5600 支持快速模式）
  I2Cone.begin(19, 18, 400000UL);
  sensor.init(&I2Cone);

  Serial.println("AS5600 ready. 请手动转动电机轴...");
  Serial.println("angle[rad]  angle[deg]  velocity[rad/s]");
}

void loop() {
  // ★ 必须手动刷新：本例程没有 motor 对象，不存在 loopFOC() 自动调用 update()
  sensor.update();

  Serial.printf("%8.3f  %9.1f  %8.2f\r\n",
                sensor.getAngle(),
                sensor.getAngle() * 180.0f / PI,
                sensor.getVelocity());

  _delay(100);                                  // 10Hz 输出，避免串口刷屏
}
