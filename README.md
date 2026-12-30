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

工具链：**SimpleFOC 2.4.0** + esp32 core 3.3.12（Arduino IDE / arduino-cli 1.5.1，2026-12 实测）。CN 组与 EN 组按编号互为镜像（同号例程代码逐行同构，仅注释与串口文案语言不同；唯一例外：新例程 CN13 ↔ EN14）。

- `Test Code CN/`：13 个中文示例（1~10 为原厂例程的 Mega 适配版；11/12 为 foc_current 电流环实验，与 EN11/12 互为镜像；13 为双核 FOC + WiFi agent 接口，与 EN14 互为镜像）
- `Test Code EN/`：12 个英文示例（1/2/3/4/5/9 为 CN 实测版的英文镜像；6/7 为 AS5047P 编码器测试；11/12 为 foc_current 电流环实验；13 为 SimpleFOCStudio 蓝牙调试；14 为双核 + WiFi agent 接口，与 CN13 互为镜像。原厂 EN14 电流采样测试与 CN9 重复，已删除由 EN9 取代，EN14 编号现复用于双核例程）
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
| 14 | 双核 FOC + WiFi agent 接口（CN13/EN14） | ✓ | ✓ | CN 装机实测（TCP 协议端到端：ping/state/set_target/遥测全通）；EN 镜像同构 |

同号镜像例程（1/2/3/4/5/9/11/12）已做过代码级对齐审计：剥离注释后逐行一致，差异仅为注释与串口文案的语言（CN13↔EN14 为异号镜像对，同为逐行同构）。CN6/7/8/10 与 EN6/7/13 为各自语言组的独有例程（覆盖不同硬件/工具场景），两侧合计覆盖全部能力。

### CN13/EN14：双核 + AI Agent 接口（2026-12-30 新增）

- **架构**：核1 = FOC 任务（1kHz 固定节拍，FilteredAS5600 + 电压力矩，与 WiFi 协议栈完全隔离）；核0 = 通信任务（WiFi STA→SoftAP 兜底、TCP:3333、USB Commander 兼容层）
- **Agent 协议**：TCP:3333 每行一条 JSON（`ping`/`state`/`enable`/`disable`/`set_target`/`set_mode`/`pid`/`limit`），10Hz 遥测流自动推送——文本协议 + 幂等命令 + 状态字段，AI agent 可直接驱动
- **浏览器控制台**：Edge/Chrome 直接打开 `http://<板子IP>:3333/` 即得仪表盘式控制台（CN13 中文 / EN14 英文）：实际速度/目标/角度/Vq 读数、速度跟踪曲线（canvas，最近 30s，目标虚线+实际实线）、使能/停止/急停（急停=目标归零并关驱动输出）、模式+目标、速度环 PID、电压/速度限幅、命令记录；状态 400ms 轮询、离线提示、手机适配。HTTP 请求识别后即时应答并释放槽位，与 agent 的 TCP JSON 协议互不干扰；4 个连接槽位（浏览器空闲预连接 3 秒无数据即驱逐，agent 槽位长期保持）
- **状态/遥测字段**：`state` 增加 `enabled`/`mode`/`p`/`i`/`d`/`vlim`/`velmax`；遥测行增加 `en`；HTTP `/cmd?name=..&k=v` 通用查询串→JSON 转换（`pid`/`limit` 等任意字段可经 HTTP 下发）
- **装机实测**：WiFi STA 入网（192.168.31.x）→ TCP 端到端（`set_target 2` 电机真实旋转、`set_target 0` 稳停、遥测流连续）；HTTP 控制台全链（`/state` 新字段、`pid`/`limit`/`set_mode`、`set_target 1.5` 使能旋转、急停 disable 生效）；三模式实机操控：速度 1.5 rad/s 旋转（实际平均≈目标，默认 PID 下速度有可见波动）、角度 +2π 定位误差约 0.01 rad 并保持、力矩 0.5 V 约 13.8 rad/s、急停即停（vq=0/en=false）
- **速度环 PID 整定（2026-12-30）**：原 0.05/0.4/0 在 1.5 rad/s 实测速度波动 sd≈0.76 rad/s；实机整定为 **0.2 / 4.0 / 0.001**（LPF Tf=0.03 不变，作为默认写入固件）——0.5 rad/s sd≈0.10~0.13、1.5 rad/s sd≈0.20~0.27、6 rad/s sd≈0.23~0.24、20 rad/s sd≈0.07~0.09 全段稳定；6 rad/s 下 Vq 纹波 sd 从 0.38~0.42 降到 0.11；步进 90% 上升 0.1~0.2 s（P≥0.3 或 0.4/5 实测失稳振荡，勿超）；整定过程见修改说明补遗四
- **WiFi 掉线自动重连**：STA 模式运行期掉线每 15s 重试，FOC 与串口不受影响
- **硬限制**：GPIO13 属 ADC2，WiFi 开启后无运行期 UVLO（开机测一次）；foc_current 本板不可用，电压力矩为唯一力矩模式
- **WiFi 凭据本地化**：凭据放本地文件 `wifi_secrets.h`（gitignore 排除，绝不提交）；仓库代码用 `__has_include` 探测——无该文件时以占位符编译并回落 SoftAP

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


