# CO Monitor Rev.C1 — nRF52840 固件 (NCS v3.4.3)

> [!CAUTION]
> **安全定位**：本设备为露营辅助一氧化碳监测与过夜数据记录仪，**未通过 UL 2034 / EN 50291 生命安全认证**；请务必与经认证的商品 CO 报警器共同使用。新焊好的 `ME2-CO-Φ14×5` 探头需通电预热 **≥ 48 小时** 并在洁净空气下完成零点校准后方可进入 `VALID` 状态（灵敏度默认使用炜盛出厂标称值，诊断页显示 `OK NOM`；若使用标气完成量程标定后显示 `SYS OK`）。

## 1. 快速编译（MCUboot + BLE OTA 双槽 sysbuild）

### 方式 A：PowerShell 一键编译
```powershell
cd E:\kingbort\HARDWARE\camping-co-monitor\firmware
.\build.ps1 -Pristine
```
需提前在仓库外放置专属 ECDSA-P256 签名私钥（默认路径 `E:\kingbort\HARDWARE\.keys\co_monitor_ec256.pem`，绝不提交 Git）。
编译产物：
- **首次 SWD 工厂烧录（MCUboot + 已签名主程序）**：`firmware/build/merged.hex`
- **封壳后蓝牙无线升级包（BLE OTA）**：`firmware/build/dfu_application.zip` 或 `firmware/build/firmware/zephyr/zephyr.signed.bin`

### 方式 B：nRF Connect for VS Code
1. 在 VS Code 打开 `E:\kingbort\HARDWARE\camping-co-monitor\firmware`
2. 左侧 **nRF Connect → Add Build Configuration**
3. Board target 选择 **`nrf52840dk/nrf52840`**，使用 **Sysbuild**（自动加载 `sysbuild.conf` 与 `boards/nrf52840dk_nrf52840.overlay`），点 **Build**。

## 2. 首次 SWD 烧录与后续蓝牙无线升级（BLE OTA）

### 首次工厂烧录（封壳前）
接线（对应主板 `J3` SWD 焊盘）：`VTref → +3V0`、`SWDIO`、`SWCLK`、`GND`。
> 兼容版 / 隔离版 J-Link 切勿升级仿真器固件。

烧录 `build/merged.hex` 到 `0x00000000`。查看实时日志：打开 **SEGGER RTT Viewer**（Target `nRF52840_xxAA`，SWD 1000~4000 kHz）。

### 封壳后蓝牙无线升级（`nRF Device Manager`）
1. 升级版本号请先递增 `firmware/VERSION`，再运行 `.\build.ps1`；
2. **双击机身 `SW1` 侧键**（开启 120 秒物理 DFU 授权窗口，上传数据包期间自动续期，报警期间自动禁止重启/升级）；
3. 手机打开 Nordic 官方 **`nRF Device Manager`** 连接 **`CO-Mon-C1`** → 选 `dfu_application.zip` / `zephyr.signed.bin` → 选择 **Test and Confirm**（远端无法强行绕过回滚；新固件需连续稳定运行 10 秒且蓝牙/看门狗/传感全部健康才自行永久确认，否则 30 秒后自动重启并由 MCUboot 回滚回上一版）。

## 3. 按键交互（侧键 `SW1`）

### 已定稿的 OLED 界面

Rev.C1 使用 SH1106，分辨率为 128 × 64。三页共用顶部状态栏，中间的长条代表当前页，另外两点代表其余页面。蓝牙断开时显示叉号，已连接但尚无信号强度数据时只显示蓝牙图标。右上角的电量为电压估算值。

| 页面 | 显示内容 |
| --- | --- |
| 主读数 | CO 浓度保留一位小数，右侧显示状态，底部显示温湿度。浓度条的两处中间刻度对应设备配置的预警和报警阈值。 |
| 趋势 | 曲线使用最近 61 条记录，右端 `LAST` 表示最近一条。报警状态变化会额外写入日志，所以 `-60` 和 `-30` 按记录数计。无效数据处断线。 |
| 诊断 | 显示 VBAT、AFE、VOUT 和 SHT40 状态。配置授权期间额外显示增益和日志条数。 |

老化期间显示剩余 `HH:MM`，老化完成但校准未完成时显示「待校」。只有测量有效、无故障、无告警且读数低于预警阈值时才显示「正常」。读数达到预警阈值、报警状态机仍在计时时显示「偏高」。预警、报警、故障和超限反白显示。消音期间保留「报警」并标注 `HUSH!`。

显示逻辑位于 [oled_ui.c](src/oled_ui.c)，字形位于 [oled_glyphs.h](src/oled_glyphs.h)。告警判定由 [alarm.c](src/alarm.c) 负责，显示层只读取状态。

### 按键操作

| 操作 | 功能 |
| :--- | :--- |
| **短按** | 唤醒屏幕（15 s 自动熄屏 0 µA 断电）或切换页面（主读数 → 趋势曲线 → 硬件诊断）；报警 `< 200 ppm` 时短按消音 5 分钟 |
| **双击** | 开启 **30 秒物理配置授权窗口 (`CFG ARMED`)** + 60 秒高速 BLE 广播（手机端执行零点/量程校准、改增益/阈值/清日志前必须先双击确认！） |
| **长按 3 秒** | 执行**电子硬件自检**（RGB + 4 kHz 蜂鸣器 + LMP91000 回读 + SHT40 CRC + 电池电压；注意：非气体响应测试） |

## 4. 关键硬件设计适配（Rev.C1）
- **LMP91000 增益可选**：默认 `350 kΩ / 33 Ω`（`TIACN=0x1D`，适配 `ME2-CO-Φ14×5` 的 `1.2–3.5 nA/ppm` 灵敏度），支持在 Web 仪表盘切换 `35 kΩ (0x15)` / `120 kΩ (0x19)` / `350 kΩ (0x1D)` 进行实板标定。
- **OLED 零漏电断电**：单归属状态机（`0xAE` → `I2C1` 休眠高阻 → 切断 `Q4 AO3401A`）。
- **压电升压迟滞保护**：`PAM8904E` 在 `VBAT ≤ 3.45 V` 切 3×、`≥ 3.60 V` 切 2×；插 USB 或 `VBAT > 4.3 V` 时硬锁禁用 3×。
  - **首件实测提醒（重要）**：`U5 PAM8904E` 供电接 `BAT_SYS`（满电 `4.2 V`），数据手册最坏情况要求 `VIH ≥ 0.8 × VIN`（`4.2 V` 时为 `3.36 V`，高于 `nRF52840` 的 `3.0 V` IO）。焊好第一片后请务必在 **电池满电 `4.2 V` 及插 USB 充电状态** 下长按自检实测蜂鸣器响度与起振可靠性；若满电下逻辑高电平裕量不足导致无法可靠起振，可在飞线测试中验证将 `U5 VIN` 改接 `+3V0`（此时 `VIH = 2.4 V < 3.0 V` 100% 达标，且 3× 模式下仍可得约 18 Vpp 差分驱动）。
- **循环日志分区**：`0xC0000–0xF8000`（224 KB / 56 扇区，带代次头 + CRC16 + 末尾提交字防掉电撕裂，约可连续记录 6.5 天）。
