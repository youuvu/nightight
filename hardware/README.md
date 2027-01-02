# 硬件工程（嘉立创EDA 专业版 V4.1.140 + 内置 CLI for AI）

本目录是「ESP32-C3 智能小夜灯 / 小壁灯」的**硬件设计交付物**：一张圆形 PCB，集成
ESP32-C3 模组、24G 毫米波雷达接口、热释电、环境光传感器与 16 颗双色温 2835 灯珠。
原理图的器件盘点、接线诊断、PCB 自动布线，均由 AI Agent 通过 **嘉立创EDA 专业版内置 CLI（`lceda-pro`）**
在工程 `ProPrj_智能夜灯 人体存在传感器` 上真实操作完成（操作现场见 `screenshots/`）。

> 对应固件仓库：[`../`](../README.md)。固件里的 GPIO 定义与本工程原理图一致（见文末「固件引脚对应」）。

## 1. 目录内容

| 文件 | 说明 |
|---|---|
| `ProPrj_智能夜灯 人体存在传感器_2027-01-01.epro2` | EDA 工程包（由嘉立创EDA 专业版 V4.1.140 导出，可直接用「文件 → 打开」载入） |
| `BOM_原理图器件清单.md` | 原理图 31 个器件的分组清单（位号 / 型号 / LCSC 编号 / 数量） |
| `logs/01_schematic_components_raw.json` | `sch_Document.getElementsInRegion` 读回的原理图器件原始输出（31 件，含位号/型号/LCSC/坐标/引脚） |
| `logs/02_wires_netlabels_raw.json` | 同一区域读回的导线 / 网络标签 / 网络标志（78 项 → 20 个网络） |
| `logs/03_drc_probe_1.json`、`04_drc_probe_2.json` | 自动布线后通过 CLI 采集 DRC 时的原始返回（见「已知限制」） |
| `logs/05_cli_session_20270102.md` | 2027-01-02 复测：`doctor` / `open` / `invoke` 的真实命令与返回（含 headless 下 `PROJECT_NOT_FOUND` 现象） |
| `screenshots/01_ai_routing_3d_pcb.jpg` | 自动布线后 PCB 3D 预览（录屏抽帧） |
| `screenshots/02_pcb_2d_routed.jpg` | 自动布线后 PCB 2D 布线视图（录屏抽帧） |
| `screenshots/03_agent_cli_session.jpg` | AI Agent 通过 CLI 操作工程的现场（录屏抽帧） |

> 工程内部还带有 5 张工作区预览图（`IMAGE/*.webp`）与 `project2.json`（工程元数据），拆包即 `.epro2`。

## 2. 电路概览

器件与网络全部来自 `logs/` 里从工程读回的真实输出（不是手抄的）。

- **主控**：U21 `ESP32C3-SuperMini`（LCSC C9900147397），USB 供电 / 烧录。
- **人体存在感应**：24G 毫米波雷达经 3P 母座 P1（C146243）接入，网络 `LD_C`、`UART1_OT`、`UART1_RX`；
  PIR 器件 U7 `PIR223D-S0`（C2887901），网络 `PIR_C`。
- **环境光**：U9 `ALS-PDIC144-6C/L378`（C2943463）+ R31（C22975）+ C16（C14663），网络 `ALS_C`。
- **双色温光源**：16 颗 `HL-A-2835D46W-S1-08-HR3`（C210328）分两组，网络 `WLED` / `WWLED`；
  驱动 MOS Q12 / Q13（C700953，网络 `WLED_D` / `WWLED_D`），支路电阻 R92~R95（C2828807）、R7/R8（C473045）。
- **电源**：`+5V` / `VCC` / `GND`；另有 `BAT_V` / `BAT_FULL` / `BAT_CHG` 电池相关网络（固件当前为 USB 常供电，未启用）。
- **PCB 形态**：圆形板，灯珠沿圆周排布，主控与传感器布置在板内（见 `screenshots/`）。

### 网络表（20 个，来自 `logs/02_wires_netlabels_raw.json`）

| 类别 | 网络 |
|---|---|
| 电源 / 地 | `+5V`、`VCC`、`GND`、`BAT_V`、`BAT_FULL`、`BAT_CHG` |
| 灯控 | `WLED`、`WWLED`、`WLED_D`、`WWLED_D`、`LOW_CTR` |
| 传感 | `LD_C`、`UART1_OT`、`UART1_RX`、`PIR_C`、`ALS_C` |
| 自动命名（未整理） | `$1N78006`、`$1N78007`、`$1N78012`、`$1N78015` |

网络含义按命名与器件连接给出；**逐引脚连接以 EDA 中打开的工程为准**（本目录不对引脚级连接做额外声明）。

## 3. EDA CLI 操作与复现

工具：嘉立创EDA 专业版 **V4.1.140**，安装目录内自带 `lceda-pro` CLI（`<安装目录>\lceda-pro.exe`）。

```powershell
# 1) 环境自检：确认 CLI 版本与桥接服务
lceda-pro doctor

# 2) 打开工程（半离线模式，工程落到本地工作区；默认无窗口 headless）
lceda-pro open --path "E:\eda_night_light\ProPrj_智能夜灯 人体存在传感器_2027-01-01.epro2" --mode half_offline
#    → 返回 sessionId（如 f3d99bfc-c09c-48c3-b5ed-2db412411ac3）

# 3) 在编辑器命令空间里执行 JS，调用 EDA 文档 API 读回原理图数据
lceda-pro invoke --session <sessionId> --code-file read_schematic.js

# 4) 会话查看 / 关闭
lceda-pro session list
lceda-pro session close --session <sessionId>
```

`read_schematic.js` 的核心调用（`eda` 为注入的命名空间）：

```js
const r = await eda.sch_Document.getElementsInRegion({
  projectId,                 // 当前工程 uuid（由 eda.dmt_Project.getCurrentProjectInfo() 取得）
  schematicName: "Schematic1",
  pageName: "P1",
  region: { minX: -100000, minY: -100000, maxX: 100000, maxY: 100000 }
});
// r.value 内按元素类型给出 Component / Wire / NetLabel / NetFlag ...
```

**时间线（2027-01-01，真实过程）**

1. AI 通过 CLI 打开工程（`open --mode half_offline` 取 sessionId），用 `invoke` 在编辑器命令空间执行脚本，
   调 `eda.sch_Document.getElementsInRegion` 读回原理图页 `Schematic1/P1` 的 31 个器件与 78 项导线/网络标签，
   整理成器件表与网络表（即 `logs/01`、`logs/02`）。
2. 读回结果暴露出两处原理图问题：自建器件 U8（5P 排针）符号无引脚、部分导线含斜线段导致网表异常。
   原理图由作者在 EDA 图形界面确认并修正，**AI 未改动原理图**。
3. AI 调用 `eda.pcb_Document.startAutoRouting({optimization:1})` 触发自动布线，并轮询 `getAutoJobStatus(jobId)` 取进度；
   最终版图为作者在 EDA 内完成「AI 自动布线」后导出。
4. 导出本目录下的 `.epro2` 工程包，并把 CLI 原始返回（`logs/`）与录屏抽帧（`screenshots/`）一并入库。

## 4. 已知限制（如实记录）

1. **DRC 未清零**：自动布线完成后通过 CLI 采集 DRC 时，画布未激活导致接口未返回结果
   （`logs/03_drc_probe_1.json` 的 `drcErr`；`logs/04_drc_probe_2.json` 返回 `{"drc":false}`），
   即「未通过 DRC」而非「DRC 通过」。投板前需在 EDA 图形界面复核丝印/间距/连接性。
2. **U8 为临时自建器件**（5P 排针，无型号与 LCSC 编号），正式 BOM 需替换为实际连接器/排针。
3. **4 条自动命名网络**（`$1N78006` 等）未手工重命名，仅作连通性记录。
4. `.epro2` 需在 EDA 图形客户端中导入后查看；在 headless 半离线会话中直接 `open` 时，
   `dmt_Project.getReadyState()` 可能停留在 `notLoaded`，此时 `getElementsInRegion` 返回
   `PROJECT_NOT_FOUND`，需先由 GUI 打开工程再执行 `invoke`。
5. 硬件尚未做低功耗/锂电供电验证（`BAT_*` 网络仅预留），与固件「当前为 USB 常供电」一致。

## 5. 固件引脚对应

| 固件宏/功能 | GPIO | 本工程网络 |
|---|---|---|
| 正白 PWM（`LEDC` 冷白） | GPIO4 | `WLED` → `WLED_D` |
| 暖白 PWM | GPIO5 | `WWLED` → `WWLED_D` |
| 光敏 ADC | GPIO2 | `ALS_C` |
| PIR 输入 | GPIO1 | `PIR_C` |
| 雷达 UART TX / RX | GPIO20 / GPIO21 | `LD_C` / `UART1_OT`、`UART1_RX` |

（寄存器级引脚与 Kconfig 默认值见固件 README「硬件 → 接线」一节。）
