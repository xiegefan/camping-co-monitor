# Portable Camping CO Monitor & Alarm (DIY)

一款超小巧、超低功耗的露营便携式**一氧化碳（CO）监测与报警器**开源硬件工程，包含完整 **KiCad 10 原理图、4 层 PCB、嘉立创 JLCPCB 制板/SMT 生产包** 以及 **SolidCraft 免支撑 3D 打印上下分体外壳**。

> [!CAUTION]
> **生命安全免责声明（Safety Disclaimer）**
> 本项目为开源 DIY 硬件实验与露营环境趋势记录原型，**未经过 UL 2034 / EN 50291 / GB 15322 等安全认证**。露营生火/烧柴场景下，**严禁将本原型作为唯一的人身安全保障**，请务必配合正规认证的商用独立电化学一氧化碳报警器并保持良好通风；同时请勿在 **0℃ 以下低温环境**对内置锂电池充电。

---

## 外观与硬件预览

| 3D 外壳整机装配 | 顶视图（开孔与 LED 导光对齐） |
| :---: | :---: |
| ![整机装配](mech/enclosure_assembly_iso.png) | ![顶视图](mech/enclosure_assembly_top.png) |

| 背面按键帽视图 | 纵剖面（按键帽 / OLED / 电池仓） | 水平剖面（热熔螺母柱与 CO 探头避让） |
| :---: | :---: | :---: |
| ![背面按键](mech/enclosure_assembly_back.png) | ![SW1 纵剖面](mech/enclosure_section_sw1.png) | ![H4 水平剖面](mech/enclosure_section_h4.png) |

| 4 层 PCB 正面渲染 | 4 层 PCB 背面渲染 |
| :---: | :---: |
| ![PCB Top](boards/co_monitor/pcb_top.png) | ![PCB Bottom](boards/co_monitor/pcb_bottom.png) |

---

## 核心规格与设计亮点

- **整机尺寸**：**54.4 × 34.4 × 17.4 mm**（PCB 50.0 × 30.0 × 1.2 mm 四层沉金板，四角 M2 固定孔 + 右侧 Ø4.6 mm 免支撑倒角挂绳耳）
- **主控与无线**：亿佰特 **E73-2G4M08S1C**（Nordic **nRF52840**，BLE 5.0 + 板载陶瓷天线 + 1 MB Flash 离线曲线存储 + 外置 32.768 kHz 晶振），左侧 4 层全天线净空
- **CO 传感前端**：炜盛 **ME2-CO-Φ14×5**（Ø14×5 mm 超薄电化学零偏置燃料电池探头，插座安装禁回流焊）+ **TI LMP91000**（内部 350 kΩ RTIA + 真 C0G 滤波电容 + `AIN1` 同步采样 `AFE_VDD` 扣除零点漂移 + `J5` 断电储存短接跳线）
- **温湿度监测**：**Sensirion SHT40-AD1B-R2**（±0.2 ℃ / ±1.8 %RH，内置防露营结露加热器，PCB 右上角独立 L 型镂空隔热槽 + 独立透气槽）
- **息屏显示与交互**：
  - **0.49" I2C OLED（64×32，3.0V）**：采用高边 P-MOS 开关 + **独立 I2C1 总线（上拉接 `VDD_OLED`）**，息屏彻底断电 0 µA 防反灌，支持短按翻页查看 CO ppm / 峰值 / 温湿度
  - **侧边独立浮动按键帽**（带防脱落挡边 + 微凹防误触槽）+ **XL-1615RGBC-RF** 状态灯（Ø1.95 mm 导光孔，可直接插入 Ø1.75 mm 透明耗材作导光柱）
- **声学报警**：**Diodes PAM8904E**（支持 47 nF 容性负载，直接从 `BAT_SYS` 取电，独立 `EN1/EN2` 支持满电 2× / 低电 3× 动态升压防超耐压）+ **Murata PKLCS1212E4001-R1**（12×12×3 mm SMD 压电蜂鸣器），壳内带声学/气路独立隔板
- **电源与超低功耗**：
  - **USB-C 6P**（双 5.1 kΩ CC + `USBLC6-2SC6` ESD + `AO3400A` VBUS 隔离检测）+ **TP4057**（4.7 kΩ 设定 ~213 mA 线性充电）+ **分支电池反接保护**（`TP4057` 直连 `BAT_RAW`，`AO3401A` P-MOS 保护 `BAT_SYS` 后级）
  - **TI TPS7A0230PDBVR**（3.0V LDO，**Iq = 25 nA**）+ 开关控 `AO3401A/AO3400A` 电池电压采样分压
  - 配合 `402035` 软包锂电池（~300–400 mAh），常规待机电流约 **13–28 µA**

---

## 目录结构

```text
.
├── boards/co_monitor/
│   ├── co_monitor.kicad_pro              # KiCad 10 工程文件
│   ├── co_monitor.kicad_sch              # 完整原理图（ERC: 0 Errors, 0 Warnings）
│   ├── co_monitor.kicad_pcb              # 4 层 PCB（DRC: 0 Errors, 0 Warnings）
│   ├── co_monitor.kicad_sym              # 项目自定义符号库
│   ├── co_monitor.pretty/                # 项目自定义精确封装库
│   ├── co_monitor_schematic_revA1.pdf    # 原理图 PDF 预览
│   ├── pcb_top.png / pcb_bottom.png      # PCB 正反面渲染
│   ├── erc.json / drc.json               # KiCad 10 ERC / DRC 验证报告
│   └── fab_jlcpcb/                       # 嘉立创生产包
│       ├── gerbers_jlcpcb.zip            # 4 层 Gerber + Excellon 钻孔
│       ├── bom_jlcpcb.csv                # 贴片 BOM（31 种、67 颗 SMT 器件）
│       └── cpl_jlcpcb.csv                # 贴片坐标表（67 颗真实坐标与角度）
└── mech/                                 # SolidCraft 3D 外壳（免支撑打印）
    ├── co_monitor_top.{stl,step,sc}      # 上壳（~6.9 g，四角 M2×3×3.2 热熔螺母柱）
    ├── co_monitor_bottom.{stl,step,sc}   # 下壳（~7.1 g，402035 电池四向限位仓）
    ├── co_monitor_button.{stl,step,sc}   # 独立浮动按键帽（~0.05 g）
    ├── co_monitor_assembly.{step,sc}     # 整机装配模型
    └── enclosure_*.png                   # 整机与剖面渲染图
```

---

## 制造、外购与装机说明

### 1. 嘉立创打板与 SMT
- **投板前置核查**：`J4`（`ME2-CO-Φ14×5`）当前按 Ø14 mm 外框与 5.08 mm 间距 Ø1.0 mm 孔预留，**投板前请按实购传感器与配套插座实测脚距复核 `J4` 封装**。
- **PCB 工艺**：4 层板、50 × 30 mm、1.2 mm 板厚、1 oz 铜厚、沉金（ENIG）。
- **SMT 贴片**：直接上传 `boards/co_monitor/fab_jlcpcb/` 下的 `gerbers_jlcpcb.zip`、`bom_jlcpcb.csv` 与 `cpl_jlcpcb.csv`，并在嘉立创网页 3D 预览中复核所有芯片与接插件的 1 脚朝向。

### 2. 主要外购件（非 SMT 贴片）
- **CO 探头**：炜盛 `ME2-CO-Φ14×5`（Ø14×5 mm 超薄版）+ 配套插针插座（严禁直接高温焊接探头引脚；首次通电需老化 > 48 小时）
- **OLED 屏**：`0.49"` I2C 64×32 4-pin 模块（脚序 `GND / VCC / SCL / SDA`，支持 3.0V，采用矮排母或短排针低矮焊接以适配 7.8 mm 顶腔）
- **锂电池**：`402035` 3.7V 带保护板软包电池 + JST-PH 2.0 2P 插头（插电前务必核对红 `+` 黑 `-` 线序与 PCB 背面 `- BAT +` 丝印一致）
- **五金与辅料**：M2×3×3.2 mm 黄铜热熔螺母 × 4、M2×10 mm 沉头螺丝 × 4、2.54 mm 短接帽（`J5`）、一小段 Ø1.75 mm 透明耗材（`D2` 导光柱）

### 3. 3D 打印建议
- 推荐 **PETG**（耐温韧性好、方便压入热熔螺母），三件均**平放免支撑打印**：
  - `co_monitor_top.stl`（顶面朝下，0.2 mm 层高）
  - `co_monitor_bottom.stl`（底面朝下，0.2 mm 层高）
  - `co_monitor_button.stl`（挡边面朝下，0.12–0.16 mm 层高，推荐撞色耗材）
