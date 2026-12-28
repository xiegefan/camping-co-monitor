# CO Monitor Rev.C1 — nRF52840 固件 (NCS v3.4.3)

> [!CAUTION]
> **安全定位**：本设备为露营辅助一氧化碳监测与过夜数据记录仪，**未通过 UL 2034 / EN 50291 生命安全认证**；请务必与经认证的商品 CO 报警器共同使用。新焊好的 `ME2-CO-Φ14×5` 探头需通电老化 **≥ 48 小时** 并使用已知浓度标气完成零点/量程校准后方可进入 `VALID` 状态。

## 1. 快速编译

### 方式 A：PowerShell 一键编译
```powershell
cd E:\kingbort\HARDWARE\firmware
.\build.ps1 -Pristine
```
生成的烧录文件位于 `firmware/build/zephyr/zephyr.hex`（起始地址 `0x00000000`，可直接通过 SWD 烧录，无需 MCUboot）。

### 方式 B：nRF Connect for VS Code
1. 在 VS Code 打开 `E:\kingbort\HARDWARE\firmware`
2. 左侧 **nRF Connect → Add Build Configuration**
3. Board target 选择 **`nrf52840dk/nrf52840`**，勾选 **No sysbuild**（或命令行带 `--no-sysbuild`），点 **Build**（会自动加载 `boards/nrf52840dk_nrf52840.overlay`）。

## 2. J-Link V9 SWD 烧录与实时日志

接线（对应主板 `J3` SWD 焊盘）：`VTref → +3V0`、`SWDIO`、`SWCLK`、`RESET → P0.18`、`GND`。
> 兼容版 J-Link V9 若弹窗提示升级固件，请点击 **No**。

烧录：
```powershell
nrfjprog -f nrf52 --program build/zephyr/zephyr.hex --sectorerase --verify --reset
# 或在 VS Code nRF Connect 插件中直接点 Flash
```
查看实时调试日志（零 UART 引脚占用）：打开 **SEGGER RTT Viewer**（Target `nRF52840_xxAA`，SWD 4000 kHz）。

## 3. 按键交互（侧键 `SW1`）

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
