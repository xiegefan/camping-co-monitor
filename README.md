# Portable Camping CO Monitor & Alarm (DIY — Rev.B 大屏超薄版)

一款超小巧、超低功耗的露营便携式**一氧化碳（CO）监测与报警器**开源硬件工程（**Rev.B 大屏超薄版**），包含完整 **KiCad 10 原理图、4 层 `54×36 mm` PCB、全套 1:1 3D 器件模型、嘉立创 JLCPCB 制板/SMT 生产包、离线交互手焊导览图**，以及通过 **SolidCraft 全装配体实体干涉检测（`0.0000 mm³`）** 的免支撑 3D 打印上下分体外壳。

> [!CAUTION]
> **生命安全与电池安全免责声明（Safety Disclaimer）**
> 1. 本项目为开源 DIY 环境监测与趋势记录原型，**未经过 UL 2034 / EN 50291 / GB 15322 等安全认证**。露营生火/烧柴场景下，**严禁将本原型作为唯一的人身安全保障**，请务必配合正规认证的商用独立电化学一氧化碳报警器并保持良好通风。
> 2. 内置单节软包锂电池（`302030`）**严禁在 0℃ 以下低温环境充电**（请于室内常温、且息屏状态下充电以确保 `TP4057` 正常截止）。

---

## 外观与 3D 实体干涉校验预览（干涉体积：`0.0000 mm³`）

| 3D 外壳整机装配（透明上壳） | 顶视图（0.96" OLED / CO 气栅 / SHT40 / RGB 对齐） | 底视图（302030 电池仓 / BZ1 背声孔 / J2 走线口） |
| :---: | :---: | :---: |
| ![整机装配](mech/enclosure_assembly_iso.png) | ![顶视图](mech/enclosure_assembly_top.png) | ![底视图](mech/enclosure_assembly_bottom.png) |

| 横剖面（OLED 悬空架于 E73 之上 & 302030 净空） | 纵剖面（ME2-CO 导流环 / OLED / BZ1 / 按键帽） | 声学横剖面（BZ1 背 7 孔 + 侧出音槽） |
| :---: | :---: | :---: |
| ![OLED 横剖面](mech/enclosure_section_oled.png) | ![CO 纵剖面](mech/enclosure_section_co.png) | ![BZ1 剖面](mech/enclosure_section_bz1.png) |

| 4 层 PCB 正面 3D 渲染（含全 1:1 模型） | 4 层 PCB 背面 3D 渲染（无器件电池净空区） |
| :---: | :---: |
| ![PCB Top](boards/co_monitor/pcb_top.png) | ![PCB Bottom](boards/co_monitor/pcb_bottom.png) |

---

## Rev.B 核心规格与升级亮点

- **整机尺寸**：**`58.4 × 40.4 × 17.4 mm`**（4 层沉金 PCB `54.0 × 36.0 × 1.2 mm`，四角 M2 固定孔 + 右侧 Ø4.8 mm 一体化挂耳，远离左侧 BLE 天线）
- **验证指标**：
  - **KiCad 10 ERC**：`0` 错误 / `0` 警告（`boards/co_monitor/erc.json`）
  - **KiCad 10 DRC（含 `--schematic-parity`）**：`0` 违规 / `0` 未连接 / `0` 原理图一致性差异（`boards/co_monitor/drc.json`）
  - **SolidCraft B-rep 全装配体 3D 干涉检测**：5 大子装配体共 72 个闭合实体、116 组候选对、`0` 未检、**总干涉体积 `0.0000 mm³`**
- **大屏息屏显示**：
  - 升级为 **优信电子 0.96" `128×64` I2C 4P OLED**（SSD1315，兼容 SSD1306，模块 `25.2×26.0 mm`，AA 可视区 `21.74×10.86 mm`），单页即可同屏清晰显示大字 CO ppm、温度、湿度、峰值与电量
  - `J6` 4P 排针抬高 `4.4 mm` 悬空架于 `E73` 屏蔽罩上方（净空 `1.90 mm`，左侧距陶瓷天线保持 `>2.4 mm` 净空），顶壳视窗 `22.8 × 11.8 mm` 留足 FDM 装配公差
  - 独立 `I2C1` 总线 + 高边 P-MOS (`Q4` AO3401A) 断电（上拉接后级 `VDD_OLED`），休眠息屏 0 µA 反灌（固件关屏前将 I2C1 引脚切为高阻）
- **电化学 CO 传感前端**：
  - 精确按炜盛官方 v1.4 手册适配 **`ME2-CO-Φ14×5` 2+1 错位三扁脚**（单脚 `W` 在左 `(-5.25, 0)`、双叉脚 `C` 在右 `(+7.25, ±3.775)`，三个 `1.6×1.0 mm` 椭圆形金属化槽孔；手焊 ≤350℃/≤3s，严禁回流焊）
  - **TI `LMP91000SDX`**（精确 TI `NHL0014B` 封装，DAP 接 GND，内部 350 kΩ RTIA + 真 C0G 电容 + `AIN1` 同步采 `AFE_VDD` 扣零漂 + `J5` 6.0 mm 矮针存储短接跳线）
- **主控、无线与温湿度**：
  - **亿佰特 `E73-2G4M08S1C`**（Nordic **nRF52840**，BLE 5.0 + 1 MB Flash 离线曲线存储 + 外置 32.768 kHz 晶振，左侧 4 层全天线净空）
  - **Sensirion `SHT40-AD1B-R2`**（±0.2℃ / ±1.8%RH，内置加热防结露，右上角 L 型隔热铣槽 + 顶部 3 槽散热通风口）
- **背面声学报警**：
  - **Murata `PKLCS1212E4001-R1`**（12×12×3 mm 压电蜂鸣器）移至背面 `B.Cu` 东侧，腾出正面大屏空间，配底壳 7 孔蜂窝背声孔 + 右侧壁 `10×1.6 mm` 侧出音槽（平放桌面不闷音）
  - **Diodes `PAM8904E`**（直接由 `BAT_SYS` 取电，0.9×0.9 mm EP 内零过孔防拉锡，独立 `EN1/EN2` 支持 2×/3× 动态升压）
- **超薄电池与电源树**：
  - **超薄 `302030` 1S 软包锂电**（`3.0×20×30 mm`，约 150–180 mAh）平放底壳电池仓，对应 `B.Cu` 区域 0 贴片器件（净空 `1.90 mm`）
  - **`J2` 双模接口**：兼容 `MX1.25 2P` 卧贴座（`C2845379` `HC-1.25-2PWT`）与后方 `BAT+ / BAT-` 裸线直焊焊盘
  - **`TP4057` 充电电阻 `R3 = 15 kΩ` (`C25756`)**：设定约 **67 mA（≤0.5C）** 安全充电电流；**`TI TPS7A0230PDBVR`**（**3.0 V** LDO，**Iq = 25 nA**，对应内层 `+3V0` 电源平面，低电量仍稳压）
- **审计缺陷全面修复**：修正 `D2` (`XL-1615RGBC-RF`) 绿/蓝引脚顺序、`J1` (`TYPE-C-6P`) 精确 `0.60×1.40 mm` 屏蔽槽、`U3` `NHL0014B` 封装、`U5` 中心焊盘零过孔，以及 FDM 打印友好按键帽公差（底隙 `0.35 mm`、预行程 `0.245 mm`、M2 热熔柱加粗至 `Ø5.4 mm`）。

---

## 目录结构

```text
.
├── boards/co_monitor/
│   ├── co_monitor.kicad_pro              # KiCad 10 工程文件
│   ├── co_monitor.kicad_sch              # Rev.B 完整原理图（ERC: 0/0）
│   ├── co_monitor.kicad_pcb              # Rev.B 4 层 54×36mm PCB（DRC: 0/0/0）
│   ├── co_monitor.kicad_sym              # 自定义符号库
│   ├── co_monitor.pretty/                # 自定义精确封装库（含 ME2-CO 2+1 / NHL0014B / OLED 等）
│   ├── 3dmodels/                         # 13 个 1:1 定制器件 STEP 实体模型（含电池/屏幕/探头/SHT40）
│   ├── co_monitor_schematic_revB.pdf     # Rev.B 原理图 PDF
│   ├── co_monitor_full.step              # 含全部 86 颗器件的 1:1 完整 PCB 3D STEP
│   ├── assembly_guide.html               # 离线交互式手焊装配导览图（浏览器直接打开）
│   ├── pcb_top.png / pcb_bottom.png      # PCB 正反面 3D 渲染
│   ├── erc.json / drc.json               # KiCad 10 ERC / DRC 验证报告
│   └── fab_jlcpcb/                       # 嘉立创生产包
│       ├── gerbers_jlcpcb.zip            # 4 层 Gerber + 分离 PTH/NPTH Excellon 钻孔
│       ├── bom_jlcpcb.csv                # SMT BOM（32 种、67 颗贴片器件）
│       └── cpl_jlcpcb.csv                # SMT 坐标表（67 颗与 BOM 100% 匹配）
└── mech/                                 # SolidCraft Rev.B 3D 外壳（免支撑打印）
    ├── co_monitor_top.{stl,step,sc}      # 上壳（58.4×40.4×9.4mm，四角 Ø5.4mm M2 热熔柱）
    ├── co_monitor_bottom.{stl,step,sc}   # 下壳（58.4×40.4×8.0mm，302030 电池仓 + BZ1 背/侧声孔）
    ├── co_monitor_button.{stl,step,sc}   # 独立浮动限位按键帽
    ├── co_monitor_assembly.{step,sc}     # 5 子装配体整机模型（0.0000 mm³ 干涉）
    └── enclosure_*.png                   # 整机与 OLED / CO / BZ1 剖面验证图
```

---

## 制造、外购与手焊装机说明

### 1. 嘉立创打板与 SMT
- **PCB 工艺**：4 层板、`54.0 × 36.0 mm`、`1.2 mm` 板厚、`1 oz` 铜厚、沉金（ENIG）或无铅喷锡（推荐沉金以保证 QFN/LGA 平整度）。
- **SMT 贴片**：上传 `boards/co_monitor/fab_jlcpcb/` 下 `gerbers_jlcpcb.zip`、`bom_jlcpcb.csv`、`cpl_jlcpcb.csv`（67 颗 SMD 器件 100% 匹配），并在嘉立创 3D 预览复核芯片 1 脚朝向。
- **公司/个人手焊辅助**：直接用浏览器双击打开 [boards/co_monitor/assembly_guide.html](boards/co_monitor/assembly_guide.html)，支持正反面镜像切换、点选高亮同值焊盘、焊接进度本地打勾保存与逐颗排坑提示。

### 2. 主要外购件清单（非立创贴片）
- **CO 探头**：炜盛 **`ME2-CO-Φ14×5`**（Ø14×5 mm 纽扣式 **2+1 三扁脚**裸探头，1688/淘宝约 ¥30；严禁回流焊，烙铁 ≤350℃ 快焊 ≤3 秒；首次通电老化 >48 小时并用标气/商用表对比校验）
- **OLED 屏**：**优信电子 `0.96"` `128×64` 白色 4P I2C OLED 模块**（`25.2×26.0 mm`，SSD1315，脚序 `GND / VCC / SCL / SDA`）
- **锂电池**：**`302030` 3.7 V 带保护板聚合物锂电池**（约 150–180 mAh，带 MX1.25 插头或裸红黑线直焊 `J2` 后方 `BAT+ / BAT-` 焊盘均可；焊前务必万用表核对极性）
- **五金与辅料**：
  - **`M2 × 10 mm` 圆柱头内六角螺丝（SHCS）× 4**（头径 ≤3.8 mm、头高 1.6 mm 沉入底壳沉孔，螺纹杆贯穿 `Z=1.6..11.6 mm` 与上壳螺母啮合 `3.5 mm`；**请勿错买 M2×6 mm**）
  - **`M2 × 3.5 × 3.2 mm` 黄铜热熔螺母 × 4**
  - **6.0 mm 矮针 2.54 mm 2P 排针**（`J5`，或将常规 2.54 mm 排针顶部剪短 2.5 mm）+ 2.54 mm 跳线帽（日常开机拔除）
  - **0.3 mm 青稞纸 / Kapton 高温绝缘片**（必贴于电池区背面防引脚刺穿）+ **0.5 mm 软 EVA 缓冲垫**（垫于 OLED 远端防悬臂跌落）+ 一小段 Ø1.75 mm 透明耗材（`D2` 导光柱）

### 3. 推荐组装顺序与 3D 打印参数
1. **双面 SMT 回流**：先背（`U5/U2/U4/Q1-3/Q5` + 阻容，暂不焊 `BZ1/J2`）→ 再正（`U1/U3/U6/D1/D2/Y1/Q4` + 阻容，`U6` SHT40 严禁热风直吹或碰洗板水）。
2. **先测试再装高件**：检查 `E73/U3/U5` 焊接，经背面 SWD 测试焊盘烧录测试固件，确认 BLE/I2C/LDO 3.0 V 正常。
3. **手焊接插件与大屏**：焊 `J1`、`J2`、`BZ1`、`SW1`、`J5`（**`J5` 背面引脚务必完全齐平剪除 ≤0.5 mm**），用临时 4.4 mm 垫片治具平焊 `J6`（0.96" OLED，远端垫软 EVA）。
4. **最后快焊 CO 探头 & 贴绝缘片装电池**：快焊 `J4` (`ME2-CO`, ≤350℃/≤3s)，整面贴 0.3 mm 青稞纸/Kapton 隔离电池仓，接入 `302030` 锂电后合壳锁紧 4 颗 `M2×10 mm` 螺丝。
5. **3D 打印建议**：推荐 **PETG 或 ASA**（户外露营耐温防变形，避免 PLA 车内软化），三件均**平放免支撑打印**：
   - `co_monitor_top.stl`（顶面朝下，0.20 mm 层高）
   - `co_monitor_bottom.stl`（底面朝下，0.20 mm 层高）
   - `co_monitor_button.stl`（挡边朝下，0.12–0.16 mm 层高，推荐橙/红撞色）
