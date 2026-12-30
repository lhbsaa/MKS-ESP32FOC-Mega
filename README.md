# MKS ESP32 FOC Mega

本仓库对应 MKS ESP32 FOC Mega，与 MKS ESP32 FOC V1.0、V2.0 的引脚和功率级不同，请勿混用固件。

## 硬件配置

- ESP32-WROOM-32-N8 主控
- 板载 **一套 M0 三相功率级**：FD6287T + 6 只 AP30H80Q + J2
- M0 PWM：GPIO32 / GPIO33 / GPIO25
- 10V 栅极驱动轨使能：GPIO12（M_EN）
- 母线电压采样：GPIO13（ADC2，启用 Wi-Fi/BT 后不可用）
- A/B 相电流采样：GPIO39 / GPIO36
- AS5600 I2C：SDA=GPIO19，SCL=GPIO18，DIR=GPIO22
- AS5047P SPI：CS=GPIO5，SCLK=GPIO18，MISO=GPIO19，MOSI=GPIO23

板上没有第二套功率级，因此 **Mega 不是开箱即用的双电机板**。H1 仅提供 M1 扩展信号，外部功率级可考虑用 GPIO26 / GPIO27 / GPIO21 作为三路 PWM，但必须另做驱动、采样和保护电路。

## 已知硬件限制

- 电流采样实测为双极性（INA240 REF 为中点电平约 1.68V，量程约 ±3.2A），但为非同步 ADC 采样（单点噪声 ±2~3A），不适合精密双向 `foc_current`。
- J1 与 U6 共用 GPIO18/GPIO19，AS5600 和 AS5047P 不能同时连接。
- GPIO12、GPIO15、GPIO5 是 ESP32 strapping 脚，量产设计建议增加外部上下拉。
- 无输入保险丝、硬件过流比较器、温度检测和制动回路。

详细引脚表见 [MKS ESP32 FOC Mega 硬件与引脚配置表](<Hardware/MKS ESP32 FOC Mega 硬件与引脚配置表.md>)，原理图见 [MKS ESP32 FOC Mega SCH.pdf](<Hardware/MKS ESP32 FOC Mega SCH.pdf>)。

## 示例代码

工具链：**SimpleFOC 2.4.0** + esp32 core 3.3.12（Arduino IDE / arduino-cli 1.5.1，2026-12 实测）。CN 组与 EN 组按编号互为镜像（同号例程代码逐行同构，仅注释与串口文案语言不同）。

- `Test Code CN/`：12 个中文示例（1~10 为原厂例程的 Mega 适配版；11/12 为 2026-12-30 新增的 foc_current 电流环实验，与 EN11/12 互为镜像）
- `Test Code EN/`：11 个英文示例（1/2/3/4/5/9 为 CN 实测版的英文镜像；6/7 为 AS5047P 编码器测试；11/12 为 foc_current 电流环实验；13 为 SimpleFOCStudio 蓝牙调试。原厂 EN14 与 CN9 重复，已于 2026-12-30 删除，由 EN9 取代）
- `_backup_original*`：历史原版，仅用于对比，包含错误的双电机和 GPIO22 使能配置，不要直接烧录

### 例程清单与验证状态（2026-12-30）

| # | 功能 | CN | EN | 验证状态 |
|---|---|:-:|:-:|---|
| 1 | 开环速度（含 50kHz 消啸叫） | ✓ | ✓ | 装机实测 |
| 2 | 开环位置 | ✓ | ✓ | 装机实测 |
| 3 | AS5600 编码器测试 | ✓ | ✓ | 装机实测 |
| 4 | 闭环速度（电压力矩，FilteredAS5600） | ✓ | ✓ | 装机实测 |
| 5 | 闭环位置（电压力矩，FilteredAS5600） | ✓ | ✓ | 装机实测 |
| 6 | CN：单电机虚拟弹簧 ／ EN：AS5047P ABI 测试 | ✓ | ✓ | CN 实测；EN 编译验证（无 AS5047P 板） |
| 7 | CN：电流控制（电压力矩） ／ EN：AS5047P SPI 测试 | ✓ | ✓ | CN 实测；EN 编译验证（无 AS5047P 板） |
| 8 | CN：单电机虚拟旋钮 | ✓ | — | 装机实测 |
| 9 | 在线电流采样测试 | ✓ | ✓ | 装机实测 |
| 10 | CN：三相桥步进式定位 | ✓ | — | 编译验证（无步进电机） |
| 11 | foc_current 速度环实验 | ✓ | ✓ | 装机实测（电流反馈伪影见修改说明第十节） |
| 12 | foc_current 位置环实验 | ✓ | ✓ | 装机实测，运行正常 |
| 13 | EN：SimpleFOCStudio 蓝牙调试 | — | ✓ | 装机实测 |

同号镜像例程（1/2/3/4/5/9/11/12）已做过代码级对齐审计：剥离注释后逐行一致，差异仅为注释与串口文案的语言。CN6/7/8/10 与 EN6/7/13 为各自语言组的独有例程（覆盖不同硬件/工具场景），两侧合计覆盖全部能力。

运行仓库检查：

```powershell
.\Tests\Verify-MegaSketches.ps1 -Compile
```

### 关键文档

- [Test Code CN 修改说明](<Test Code CN/修改说明.md>)：全部修正、装机实测记录（第一~十节，含 SimpleFOC 2.4.0 六大行为变更与三条装机排障）
- [Test Code EN 修改说明](<Test Code EN/修改说明.md>)：EN 组修正与重组记录
- [编译警告与红色提示分类](Tests/编译警告与红色提示分类.md)：IDE 红色文字全部为库内部警告的信息清单
- [arduino-cli 1.5.1 编译评估](Tests/arduino-cli-1.5.1-编译评估.md)：工具链评估

## 相关板卡

- [MKS ESP32 FOC V1.0](https://github.com/makerbase-motor/MKS-ESP32FOC/tree/MKS-ESP32-FOC-V1.0)
- [MKS ESP32 FOC V2.0](https://github.com/makerbase-motor/MKS-ESP32FOC/tree/MKS-ESP32-FOC-V2.0)

## How to buy
[Aliexpress Store](https://vi.aliexpress.com/item/3256805324882671.html?gatewayAdapt=glo2vnm)


