# 智能小夜灯 night_light (ESP32-C3)

基于 ESP32-C3 的开源智能小夜灯固件：毫米波雷达 / 热释电双感应 + 光敏判暗 +
双色温暖白/正白 PWM 调光，支持 SoftAP 配网页、MQTT(巴法云)远程控制、
定时开关、倒计时、情景模式、睡眠模式、生物节律、灯光日志与 HTTP OTA。

- 芯片：ESP32-C3（4MB Flash，单核 RISC-V）
- 框架：ESP-IDF **v6.1**（C 为主，光敏滤波组件为 C++）
- 固件版本：`1.0.3`（可在 `menuconfig` → 夜灯参数中修改）
- 当前版本**不启用蓝牙 / 米家 BLE**，只保留 Wi-Fi + MQTT + 配网页

> 参赛话题：#嘉立创EDA AI生态热身赛

---

## 功能特性

| 模块 | 说明 |
|---|---|
| 存在感应 | LD2420 24GHz 毫米波雷达（默认开，静止也能检出）；热释电 PIR（默认关，可独立开关） |
| 光敏判暗 | 光敏电阻分压接 ADC，按原始 AD 值阈值决定感应是否开灯；开灯前冻结环境光采样，避免灯自发光干扰 |
| 双色温调光 | 正白(GPIO4) + 暖白(GPIO5) 双路 16kHz PWM；亮度 20~100%、色温 0~100%；支持伽马校正渐变、呼吸/节拍动画 |
| 配网 | SoftAP 热点 + Captive Portal 网页（DNS 劫持 + DHCP 114 选项），无需 App；网页含全部设置、实时监控与日志时间轴 |
| MQTT | 巴法云（bemfa.com:9501）；`on`/`off` 控制；状态上报 `<topic>/up`；有人无人上报 `<topic>/presence`；断线重连 |
| 自动化 | 最多 16 条定时（定点/时段/日出日落/星期/单次）、倒计时（到点开或关）、睡眠时段、生物节律 2.0 |
| 情景模式 | 静态 4 种（日光/月光/温馨/影院）+ 呼吸/节拍 + 助眠/唤醒（1~60 分钟缓慢渐变） |
| 灯光日志 | 最近 160 条开/关灯与有人/无人事件（触发源/环境光/AD/距离/亮度），NVS 持久化，按日期查询 |
| OTA | 配网页填 `.bin` 的 HTTP 地址，双分区升级（失败不影响当前固件） |
| 串口命令行 | 复用 USB Serial/JTAG，提供 `state`/`on`/`off`/`log`/`timer`/`radar`/`cal`/`ota`/`webcheck` 等调试命令 |
| 低功耗 | 当前为 USB 常供电版本，电源管理默认关闭；源码与 `sdkconfig.defaults` 中保留了 `[LOW_POWER]` 恢复注释 |

---

## 硬件

### 接线

| 信号 | ESP32-C3 GPIO | 说明 |
|---|---|---|
| 正白 LED PWM | GPIO4 | LEDC CH2，高电平有效 PWM（默认 16kHz，自动选择最高占空比分辨率） |
| 暖白 LED PWM | GPIO5 | LEDC CH3，高电平有效 PWM；与正白按色温比例混光 |
| 光敏电阻 ADC | GPIO2 | ADC1_CH2，12-bit oneshot；光敏与固定电阻分压，越暗 AD 越小 |
| 热释电 PIR | GPIO1 | 数字输入，任意边沿中断；检测到运动输出高电平 |
| 雷达 UART TX | GPIO20 | ESP32-C3 UART0 TX → LD2420 RX |
| 雷达 UART RX | GPIO21 | ESP32-C3 UART0 RX ← LD2420 OT1 |
| 烧录 / 日志 / 命令行 | USB-Serial/JTAG | 板载 USB 口直连；控制台已走 USB，UART0 专用给雷达 |

> - **LD2420 必须 3.3V 供电**，接 5V 会损坏模块。
> - 雷达与 LED 为 3.3V 逻辑，LED 驱动电路按实际灯板设计（MOS/三极管/恒流驱动均可；若硬件为低电平点亮，把 `components/led_dual/led_dual.c` 里的 `output_invert` 改为 1）。
> - 光敏分压参数按实际光照调整，阈值用 `menuconfig` 的 `NIGHT_LIGHT_LIGHT_TH` 或配网页/串口 `th` 命令标定。

### 参考器件

- ESP32-C3 模组（≥4MB Flash，带 USB）
- HLK-LD2420 毫米波雷达模块（3.3V TTL）
- 热释电 PIR 模块（HC-SR501 / AS312 类，3.3V 输出）
- 光敏电阻 + 10kΩ 分压电阻
- 正白 + 暖白 LED 及对应驱动电路（USB 5V 供电）

---

## 目录结构

```
.
├── CMakeLists.txt           顶层工程
├── sdkconfig.defaults       默认配置（芯片/控制台/分区/网络缓冲）
├── partitions.csv           OTA 双 app 分区表（4MB）
├── dependencies.lock        组件管理器依赖锁（确保版本可复现）
├── hardware/                嘉立创EDA 硬件工程（工程包 / BOM / CLI 原始日志 / 截图）
│   ├── README.md            硬件说明、网络表、CLI 复现步骤、已知限制
│   ├── ProPrj_智能夜灯 人体存在传感器_2027-01-01.epro2
│   ├── BOM_原理图器件清单.md
│   ├── logs/                EDA CLI 读回的器件 / 导线 / DRC 原始返回
│   └── screenshots/         自动布线录屏抽帧
├── tests/                   可运行测试案例（见 tests/README.md）
│   ├── case1_light_core_host/   主机侧：灯控纯逻辑单元测试
│   ├── case2_ld2420_host/       主机侧：雷达驱动协议/去抖测试
│   ├── case3_sensor_pir_host/   主机侧：PIR 驱动测试
│   ├── case4_cp_codec_host/     主机侧：配网定时列表编解码测试
│   ├── case5_build_check/       集成：构建产物与分区余量检查
│   ├── case6_device_selftest/   集成：板端串口/HTTP 自检（需开发板）
│   ├── case7_light_log_host/    主机侧：灯光日志（合并落盘/NVS 恢复/导出）
│   ├── case8_led_dual_host/     主机侧：双色温 LED 驱动（映射/渐变/动画）
│   ├── case9_mqtt_app_host/     主机侧：MQTT 客户端封装（事件/订阅/发布/回滚）
│   ├── case10_ota_update_host/  主机侧：HTTP OTA 状态机（进度/失败/回滚）
│   ├── case11_dns_server_host/  主机侧：配网 DNS 劫持应答（规则/报文/错误路径）
│   ├── case12_sensor_lux_host/  主机侧：光敏 ADC 采集（prime/低通/钳位）
│   └── stubs/                   主机侧测试用的最小 ESP-IDF/FreeRTOS/外设桩
├── LICENSE                  MIT
├── main/
│   ├── app_main.c           组装与业务胶水（WiFi/MQTT/OTA/配网回调、占用状态机）
│   ├── light_ctl.c/.h       灯控决策中枢（感应/手动/定时/情景/睡眠/节律/日志）
│   ├── sntp_time.c/.h       SNTP 对时（UTC+8）
│   └── Kconfig.projbuild    夜灯参数（出厂默认值）
└── components/
    ├── light_core/          灯控纯逻辑（色温算法/日出日落/定时窗口/时段/情景预设，无 IDF 依赖，可主机测试）
    ├── led_dual/            双路 LEDC + 软件渐变/呼吸/节拍动画
    ├── sensor_lux/          光敏 ADC + 低通滤波（依赖 espp/filters、espp/math）
    ├── sensor_pir/          PIR 中断驱动 + 任务 + 回调
    ├── ld2420/              LD2420 协议核心（非阻塞、平台无关）+ ESP-IDF 移植层
    ├── sensor_radar/        雷达上电引导、存在去抖、校准/撤销/恢复出厂、自愈
    ├── captive_portal/      SoftAP 配网、网页（gzip 预压缩）、REST API、DNS 劫持；定时列表编解码在独立文件 cp_timers_codec.c（纯字符串，可主机测试）
    ├── dns_server/          Captive Portal DNS
    ├── mqtt_app/            MQTT 客户端封装（巴法云）
    ├── ota_update/          HTTP OTA 升级
    ├── light_log/           灯光日志（加锁 + 合并落盘 NVS）
    └── debug_console/       串口命令行（移植自 ESP-IDF console 示例）
```

---

## 硬件工程与 AI 开发流程（嘉立创EDA CLI）

硬件部分（原理图 / PCB）在 **嘉立创EDA 专业版 V4.1.140** 内完成，工程包、BOM 与 AI 操作证据都在 [`hardware/`](hardware/README.md)：

- 工程：`hardware/ProPrj_智能夜灯 人体存在传感器_2027-01-01.epro2` —— 31 个器件、20 个网络
  （器件表见 [`hardware/BOM_原理图器件清单.md`](hardware/BOM_原理图器件清单.md)，网络表见 `hardware/README.md`）。
- AI 操作：通过内置 CLI `lceda-pro` 的 `open` / `invoke` / `doc api` 真实接入工程 —— 读回原理图器件与导线、
  诊断原理图问题、调用 `pcb_Document.startAutoRouting` 触发 AI 自动布线；原始返回在 `hardware/logs/`，
  操作现场在 `hardware/screenshots/`。
- 固件侧用 `tests/` 的 12 个用例锁定同一套功能定义（10 个主机侧用例纯 gcc 即可跑，1 个构建检查，1 个板端自检）。
- 硬件当前限制（DRC 未清零、U8 自建器件待替换等）如实列在 `hardware/README.md` 的「已知限制」。

复现命令（Windows，`lceda-pro` 为 EDA 安装目录内可执行文件）：

```powershell
lceda-pro doctor
lceda-pro open --path "hardware\ProPrj_智能夜灯 人体存在传感器_2027-01-01.epro2" --mode half_offline
lceda-pro invoke --session <sessionId> --code-file <读取原理图的脚本>.js
```

---

## 编译与烧录

### 环境要求

- ESP-IDF **v6.1**（含工具链、Python 环境；工程已按 IDF 6.1 / mbedTLS 4.x 适配）
- 首次编译需联网：组件管理器会按 `dependencies.lock` 下载
  `espressif/mqtt`、`espp/filters 1.3.10`、`espp/math 1.3.10` 等组件到 `managed_components/`
- 目标芯片 `esp32c3`，Flash 4MB

### 命令（IDF 环境已导出后）

```bash
# 进入工程目录
cd night_light

# 首次编译：设置目标芯片（会按 sdkconfig.defaults 生成 sdkconfig）
idf.py set-target esp32c3

# 编译
idf.py build

# 烧录并查看串口日志（端口按实际修改，Windows 如 COM5，Linux 如 /dev/ttyACM0）
idf.py -p COM5 flash monitor
```

Windows 下在 "ESP-IDF PowerShell/CMD" 中先执行 `<IDF_PATH>\export.bat`（或 `export.ps1`）；
Linux/macOS 下 `. $IDF_PATH/export.sh`。

### 常用维护命令

```bash
idf.py menuconfig                      # 修改夜灯参数 / 组件配置
idf.py reconfigure                     # 改过 Kconfig 或 sdkconfig.defaults 后重新生成配置
idf.py fullclean                       # 清空 build
idf.py -p COM5 erase-flash             # 擦除整片 Flash（清空 NVS 配置，恢复出厂态）
idf.py -p COM5 flash                   # 仅烧录
idf.py -p COM5 monitor                 # 仅看日志（Ctrl+] 退出）
```

- 编译产物：`build/night_light.bin`（约 1.31MB），分区表为 OTA 双 app（各 0x1E0000），余量约 30%。
- 若从旧的单 app 分区表切换过来，请用 `idf.py -p PORT flash` 完整烧录 bootloader/分区表/app。
- 控制台日志波特率 115200，走芯片内置 USB-Serial/JTAG；Windows 下打开串口可能触发一次芯片复位（`rst:0x15`）。

### 改默认出厂值

`idf.py menuconfig` → **夜灯参数**（`main/Kconfig.projbuild`），例如：

| 配置项 | 默认值 | 说明 |
|---|---|---|
| `NIGHT_LIGHT_WIFI_SSID` | `myssid` | 出厂默认路由器 SSID（沿用 ESP-IDF 示例的演示值，**请改成自己的 2.4GHz 路由器**；留空则只开配网热点） |
| `NIGHT_LIGHT_WIFI_PASS` | `mypassword` | 出厂默认路由器密码（演示值，请替换；留空表示开放网络） |
| `NIGHT_LIGHT_LIGHT_TH` | 800 | 环境光 AD 阈值（0~4095，低于才允许感应开灯） |
| `NIGHT_LIGHT_IDLE_S` | 30 | 无人自动关灯延迟（秒） |
| `NIGHT_LIGHT_BRIGHT` / `COLOR_TEMP` | 60 / 30 | 默认亮度(20~100%) / 色温(0 暖 ~ 100 冷) |
| `NIGHT_LIGHT_FADEON/FADEOFF/FADETIME` | 10 / 10 / 10 | 渐变时长（0.1s 单位） |
| `NIGHT_LIGHT_GAMMA` | y | 软件伽马校正调光 |
| `NIGHT_LIGHT_PWM_FREQ` | 16000 | PWM 频率（1000~20000 Hz） |
| `NIGHT_LIGHT_RADAR_EN` / `PIR_EN` | y / n | 雷达 / PIR 出厂使能 |
| `NIGHT_LIGHT_RADAR_TX_GPIO` / `RX_GPIO` | 20 / 21 | 雷达 UART 引脚 |
| `NIGHT_LIGHT_PIR_GPIO` | 1 | PIR 输入引脚 |
| `NIGHT_LIGHT_SNTP_SERVER` | `ntp.aliyun.com` | SNTP 服务器 |
| `NIGHT_LIGHT_SLEEP_*` | 关 / 22:00-06:00 / 20% / 50% | 睡眠模式默认值 |
| `NIGHT_LIGHT_TMR_ON/OFF_*` | 关 / 22:00 / 06:00 | 出厂定时开关（关闭则不预置） |
| `NIGHT_LIGHT_CD_MIN` / `CD_ACTION` | 30 / 0 | 倒计时默认时长（分钟）/ 到点动作（0 关 1 开） |
| `NIGHT_LIGHT_SCENE_SPEED` / `SCENE_DUR` | 5 / 10 | 情景动画速度(1~10) / 助眠唤醒默认时长(分钟) |
| `NIGHT_LIGHT_APP_VERSION` | `1.0.3` | 固件版本号（显示在网页 OTA 页与开机日志） |

> 上述 Kconfig 只是**首次开机（NVS 无保存值）**时的出厂默认值；之后在配网页保存的值写入 NVS 并优先生效。
> 修改 Kconfig / `sdkconfig.defaults` 后需重新 `idf.py reconfigure`（或删除 `sdkconfig`）再 build；要让新出厂值生效需 `erase-flash`。

其他组件默认值：

| 组件 | 配置项 | 默认值 |
|---|---|---|
| `captive_portal` | `CP_AP_SSID` / `CP_AP_PASSWORD` | `esp32_cp` / `12345678` |
| `mqtt_app` | `MQTT_APP_BROKER_URI` | `mqtt://bemfa.com:9501` |
| `mqtt_app` | `MQTT_APP_CLIENT_ID` | `4d9ec352e0376f2110a0c601a2857225`（巴法云文档公开示例 UID，**仅演示，需替换**） |
| `mqtt_app` | `MQTT_APP_SUB_TOPIC` | `led002`（巴法云文档公开示例主题，**仅演示，需替换**） |

---

## 测试案例（可运行）

工程按组件拆分，每个组件都有独立测试；最后再用集成用例验整包。完整说明见
[`tests/README.md`](tests/README.md)，这里给速查表：

| 用例 | 被测组件 | 需要硬件 | 运行命令 | 预期结果 |
|---|---|---|---|---|
| case1 | `light_core` 灯控纯逻辑 | 否（gcc） | `tests/case1_light_core_host/run.bat` | `RESULT: PASS (74 checks)` |
| case2 | `ld2420` 毫米波雷达驱动 | 否（gcc） | `tests/case2_ld2420_host/run.bat` | `RESULT: PASS (75 checks)` |
| case3 | `sensor_pir` 热释电驱动 | 否（gcc） | `tests/case3_sensor_pir_host/run.bat` | `RESULT: PASS (23 checks)` |
| case4 | `captive_portal` 定时列表编解码 | 否（gcc） | `tests/case4_cp_codec_host/run.bat` | `RESULT: PASS (50 checks)` |
| case5 | 整包构建产物 | 否（ESP-IDF v6.1） | `tests/case5_build_check/run.bat` | `RESULT: PASS (6 checks)` |
| case6 | 整机集成（串口/HTTP） | 是（ESP32-C3 开发板） | `python tests/case6_device_selftest/device_selftest.py --port COM6` | `RESULT: PASS (10 checks)` |
| case7 | `light_log` 灯光日志 | 否（gcc） | `tests/case7_light_log_host/run.bat` | `RESULT: PASS (85 checks)` |
| case8 | `led_dual` 双色温 LED 驱动 | 否（gcc） | `tests/case8_led_dual_host/run.bat` | `RESULT: PASS (164 checks)` |
| case9 | `mqtt_app` MQTT 客户端封装 | 否（gcc） | `tests/case9_mqtt_app_host/run.bat` | `RESULT: PASS (115 checks)` |
| case10 | `ota_update` HTTP OTA 升级 | 否（gcc） | `tests/case10_ota_update_host/run.bat` | `RESULT: PASS (310 checks)` |
| case11 | `dns_server` 配网 DNS 劫持 | 否（gcc） | `tests/case11_dns_server_host/run.bat` | `RESULT: PASS (166 checks)` |
| case12 | `sensor_lux` 光敏 ADC 采集 | 否（g++） | `tests/case12_sensor_lux_host/run.bat` | `RESULT: PASS (42 checks)` |

- 主机侧用例（case1~4、case7~12）不需要任何硬件，只要主机有 `gcc` / `g++`（case12）；测试桩在 `tests/stubs/`。
- case5 在 ESP-IDF 命令行环境中运行，首次会自动 `idf.py set-target esp32c3` 再编译。
- case6 需要串口（`pip install pyserial`）；加 `--host <设备IP>` 可一并校验 `/api/state` 与配网页。
- 剩余 4 处 SDK 强耦合组件（`ld2420_esp32`、`sensor_radar`、`captive_portal` 主体、`debug_console`）
  未单独做主机单测，原因与现有覆盖见 [`tests/README.md`](tests/README.md) 的「剩余组件覆盖评估」。
- 实测记录（2027-01-01，2027-01-02 复跑一致，见 `hardware/logs/06_host_tests_20270102.md`）：
  case1~4、case7~12 共 10 个主机用例 **1104 项断言全过**；
  case5 二进制 0x14f9d0（1,374,672 bytes）、分区余量 30.1%（591,408 bytes）；
  case6 板端实测为 DNS 修复前烧录的 v1.0.3：`min heap 114,208 B`、`radar=ready`、`on`/`off` 正常、无 Guru/panic
  （DNS 字节序修复后已重新编译通过 case5，尚未重新烧录复跑 case6）。

---

## 快速验证（拿到板子后）

1. 烧录后串口（115200）应看到：`[APP] night_light v1.0.3 启动`、`softAP up: SSID:'esp32_cp'`、`[APP] 就绪`。
2. 串口输入 `help` 可看全部调试命令；`heap` 查看空闲堆；`state` 输出全量状态（`# BEGIN STATE` ... `# END STATE`）。
3. 串口输入 `webcheck`：自检配网页与 `/api/state`（应输出 `path=/ gz=1 status=200`、`path=/api/state ... status=200`）。
4. 手机连热点 `esp32_cp`（密码 `12345678`）→ 自动弹出配网页或访问 `http://192.168.4.1`。
5. 在配网页「系统设置」填入自己的 2.4GHz WiFi 并保存；连上路由器后串口会打印获取的 IP。
6. 暗处用手在雷达前移动：灯应亮起；离开后超过 `idle_s` 秒渐灭（出厂 30s）。日志出现 `灯亮（雷达触发）` / `灯灭`。

常见首次现象：

- 未改默认 `myssid` 时连不上路由器属正常，设备保持 SoftAP 配网态；此时不启动 MQTT，日志不会刷错。
- 雷达一直 `radar=wait`：确认 LD2420 为 3.3V 供电、TX/RX 交叉接对（GPIO20→模块 RX，GPIO21←模块 OT1），可输入 `raw` 看原始帧；必要时用 `cal factory` / `cal undo` 恢复门限。
- 灯光频闪或低亮度有台阶：调整 `NIGHT_LIGHT_PWM_FREQ`（1000~20000Hz）观察。

---

## 使用说明

### 1. 配网页（SoftAP）

- 默认热点：`esp32_cp` / `12345678`，地址 `http://192.168.4.1`（DNS 劫持后任意域名也会跳到配网页）。
- 页面采用单文件内嵌（`components/captive_portal/root.html`，gzip 预压缩为 `root.html.gz` 随固件烧录），
  覆盖：电源开关、亮度/色温、睡眠模式、感应设置（雷达/PIR 开关、灵敏度、AD 阈值、无人关灯秒、免打扰时段、
  实时监测与 16 门能量柱）、雷达底噪校准/撤销/恢复出厂、情景模式、生物节律 2.0、定时开关、
  倒计时、灯光日志、WiFi、MQTT、OTA 升级。
- 修改 `root.html` 后必须重新生成 gzip 再编译：
  ```bash
  gzip -9 -n -c root.html > root.html.gz
  ```

### 2. 远程控制（MQTT / 巴法云）

- 在配网页「系统设置 → 巴法云」填写自己的 **Client ID（私钥）** 与 **Topic** 并保存；
  两者都留空表示关闭 MQTT（不会发任何连接）。
- 默认值 `4d9ec352e0376f2110a0c601a2857225` / `led002` 来自巴法云公开文档示例，**只用于编译通过和演示，必须换成自己的**。
- 下行命令（大小写不敏感）：`on` 手动开灯；`off` 手动关灯；`auto` 仅告警忽略。
- 上行：`<topic>/up` 发布 `on#亮度` / `off#亮度`；`<topic>/presence` 发布 `present` / `absent`。
- 断线自动重连；每次重连成功后会补发一次当前灯与有人状态。

### 3. 串口命令行（USB Serial/JTAG，115200）

输入 `help` 查看全部命令（含 ESP-IDF 自带 `version`/`restart`/`free`/`heap`/`tasks`/`log_level`/`nvs` 等）。

| 命令 | 作用 |
|---|---|
| `state` | 输出全量设置与运行态（key=value，含最近灯光日志 `log=`） |
| `on` / `off` | 手动开灯 / 关灯 |
| `bright <20..100>` / `ct <0..100>` / `th <0..4095>` / `idle <5..600>` | 亮度 / 色温 / 光敏阈值 / 无人关灯秒 |
| `radar <0\|1>` / `pir <0\|1>` / `sens <0..100>` | 雷达开关 / PIR 开关 / 雷达灵敏度（50=基准） |
| `scene <0..8>` / `bio <0\|1> [0..100]` | 情景模式（0=退出）/ 生物节律 |
| `timer [list\|next\|clear]` | 定时列表 / 未来触发预览 / 清空 |
| `timer point <on\|off> <HH:MM\|rise[±M]\|set[±M]> <days>` | 添加定点任务（1 分钟粒度，可绑定日出/日落） |
| `timer range <act1> <HH:MM> <act2> <HH:MM> <days>` | 添加定时段任务（支持跨午夜） |
| `timer day\|night <act1> <act2> <days>` / `timer del\|en\|dis <1..16>` | 白天/夜晚时段 / 删除、启停条目 |
| `cd <min> <0=关\|1=开>` / `cd stop` | 启动 / 取消倒计时 |
| `now` / `geo <lat*100> <lon*100>` | 对时状态与日出日落 / 设置经纬度（默认北京 3990 11640） |
| `cal <start [5..120]\|undo\|factory>` | 雷达底噪校准 / 撤销 / 恢复出厂 |
| `ota <http://ip/firmware.bin>` | HTTP OTA 升级 |
| `log [list N\|date YYYY-MM-DD\|today\|json N\|csv N\|stats\|clear\|flush]` | 灯光日志查询/导出/落盘/清空 |
| `cfg <key> <value>` / `wifi` / `raw` / `webcheck` | 写入任意配网设置键 / WiFi 状态 / 雷达原始帧 / 网页自检 |

> Windows 下用 Python/pyserial 脚本连续测试时，保持**同一条串口长连接**；每次重新 `open()` 可能触发芯片复位。

### 4. HTTP 接口（局域网访问设备 IP 或 SoftAP 下 `192.168.4.1`）

| 接口 | 说明 |
|---|---|
| `GET /` | 配网页（支持 gzip，`Cache-Control: no-cache`） |
| `GET /api/state` | 实时状态 key=value；默认不含 `log=`；加 `?log=1` 附带最近 12 条灯光日志 |
| `POST /api/state` | 表单/urlencoded 写入设置，键名与配网页字段一致（如 `bright=50&ssid=...&pass=...`） |
| `GET /api/log?date=YYYY-MM-DD&format=csv\|json` | 按日期导出灯光日志 |

设置键包括：`ssid`、`pass`、`onoff`、`bright`、`color_temp`、`ct_algo`、`fadeon`/`fadeoff`/`fadetime`、
`gamma_corr`、`light_th`、`idle_s`、`radar_en`、`pir_en`、`radar_sens`、`sens_*`、`sleep_*`、
`bio_en`/`bio_strength`/`bio_cfg`、`scene_*`、`tmr_list`、`cd_*`、`geo_lat`/`geo_lon`、
`ota_url`/`ota_cmd`、`bemfa_id`/`bemfa_topic`、`pwr_cmd`、`cal_cmd` 等（详见 `captive_portal.c`）。

### 5. HTTP OTA

1. 编译得到 `build/night_light.bin`，放到局域网可访问的 HTTP 服务（如 `python -m http.server`）。
2. 配网页「OTA 升级」填入 `http://<电脑IP>:8000/night_light.bin`，点击开始升级。
3. 设备校验 HTTP 200、固件魔数 `0xE9`、长度完整后写入备用 app 分区并切换重启；失败只中止本次升级，当前固件不受影响。
4. 新版本需手动递增 `CONFIG_NIGHT_LIGHT_APP_VERSION` 便于识别。

---

## 关键设计说明

- **决策集中**：所有控制源（雷达/PIR/网页/命令行/MQTT/定时/倒计时/情景/节律）只向 `light_ctl` 发请求，
  `light_ctl` 是唯一决策者与唯一调用 LED 驱动的任务；新增控制源只需接一行。
- **感应亮灭**：灭→亮需“有人 + 环境够暗 + 非免打扰时段 + 未手动关锁存”；亮→灭只看“有人变无人超过 `idle_s`”，
  绝不在亮灯时读光敏，避免亮/灭振荡。手动开灯视同“有人”，无人状态下手动开灯会保持亮，直到真正经历一次“有人→无人”。
- **雷达去抖**：驱动对每帧存在做 32 帧滑窗占比滤波，`app_main` 再以 100ms 采样 + 200ms 确认跳变；
  模块上电引导（TX 高阻等待 → 恢复 → 必要时 `exit-config` 自愈）与 16 门门限校准由 `sensor_radar` 完成，
  校准前会自动备份原门限到 NVS，可撤销。
- **定时与日出日落**：按经纬度与日期用 NOAA 近似算法本地计算（误差约 ±1 分钟，无需联网气象服务）；
  定时任务最多 16 条，持久化于 NVS；依赖 SNTP 对时（UTC+8），未对时不触发。
- **灯光日志**：NVS 整块 1924B blob（160 条）；写日志加互斥量，写入先标脏，由占用任务每 100ms 轮询，
  满 3 秒合并落盘一次（攒满 4 条或 `log flush` 立即落盘），减少 Flash 擦写；异常掉电最多丢最近 3 秒未落盘事件。
- **内存与栈**：全功能固件空闲堆实测约 **116KB**（版本 1.0.3，`heap` 命令的 `min heap size`）；
  httpd 的 `/api/state` 缓冲为 `static` 避免 8KB 栈溢出；MQTT 回调在 MQTT 任务(10KB)中执行；
  MQTT 只在 STA 拿到 IP 后启动，未配网时不刷错误日志。

---

## 第三方依赖

通过 ESP-IDF 组件管理器按 `dependencies.lock` 自动下载（不随源码打包）：

| 组件 | 版本 | 用途 |
|---|---|---|
| `espressif/mqtt` | ^1.0.0 | MQTT over TCP 客户端 |
| `espp/filters` | 1.3.10 | 光敏 ADC 低通滤波 |
| `espp/math` | 1.3.10 | 光敏滤波数学运算 |
| `espp/format` / `espressif/esp-dsp` | 传递依赖 | 由上面两个组件引入 |

`components/debug_console` 移植自 ESP-IDF `examples/system/console`（Apache-2.0）；
`components/dns_server` 改写自 ESP-IDF `examples/protocols/http_server/captive_portal`（Apache-2.0）。
其余业务组件为本工程原创。

---

## 已知限制

- 当前版本不包含蓝牙 / 米家接入（`light_log` 中保留 `LIGHT_LOG_SRC_BLE` 枚举位以便兼容历史日志）。
- OTA 仅支持明文 HTTP，不校验证书；请仅在可信局域网使用。
- 日出日落默认坐标为北京（`39.90N, 116.40E`），其他地区请在配网页或 `geo` 命令中修改。
- 雷达灵敏度滑块保存的是相对基准的缩放系数（50=基准门限），精确调节请用「雷达底噪校准」。
- 当前硬件为 USB 常供电，`CONFIG_PM_ENABLE` 与 light sleep 默认关闭；改电池供电时按源码 `[LOW_POWER]` 注释恢复。

---

## 参赛信息与目标验收表

- 参赛话题：#嘉立创EDA AI生态热身赛
- 仓库定位：**ESP32-C3 智能夜灯固件（可复现、可单独测试每个组件）**，同时作为硬件设计的验证载荷。
- 开发记录：所有提交均按组件/功能拆分，`main` 始终可编译，分支与合并记录见 `git log --graph`。

| # | 立项目标 | 验收标准 | 当前状态 | 证据 |
|---|---|---|---|---|
| 1 | 灯控决策可独立测试 | 纯逻辑组件与主机单测，全部断言通过 | 已实现 | `components/light_core`、case1（74 checks） |
| 2 | 雷达驱动可独立测试 | 合成帧解析/去抖/命令协议通过，无需硬件 | 已实现 | `components/ld2420`、case2（75 checks） |
| 3 | PIR 驱动可独立测试 | 中断→队列→任务→回调全链路通过 | 已实现 | `components/sensor_pir`、case3（23 checks） |
| 4 | 配网组件可独立测试 | 定时列表编解码与非法输入处理通过 | 已实现 | `components/captive_portal/cp_timers_codec.c`、case4（50 checks） |
| 5 | 固件可一键构建且尺寸受控 | 0 error/0 warning，bin 小于分区且余量 ≥5% | 已实现 | case5（余量 30.1%，v1.0.3） |
| 6 | 整机上板可自检 | 串口命令行、雷达、灯控 on/off、无 panic | 已实现 | case6（10 checks，实测 COM6） |
| 7 | 配网页/MQTT/OTA 可用 | HTTP API 200、OTA 双分区、MQTT 仅拿到 IP 后启动 | 已实现 | `captive_portal`、`ota_update`、`mqtt_app`；case6 `--host` |
| 8 | 多模型兼容性验证 | 同一版本、同一组样例，各厂商模型均可复现 | 待开展 | 见下节 |
| 9 | 其余可测组件均有独立主机用例 | 日志/LED/MQTT/OTA/DNS/光敏 6 个组件的主机单测全部断言通过 | 已实现 | case7~12（共 882 checks） |
| 10 | 测试能发现并修复真实缺陷 | 修复 DNS 非标准 OPCODE 判断未做 `ntohs` 的字节序缺陷并加回归断言 | 已实现 | `components/dns_server/dns_server.c`、case11 |
| 11 | 硬件工程由 AI 经嘉立创EDA CLI 接入 | 工程可打开、器件/网络可由 CLI 读回、AI 自动布线完成 | 已实现（DRC 未清零，见 `hardware/README.md` 已知限制） | `hardware/`、`hardware/logs/`、`hardware/screenshots/` |

### 模型兼容性验证（如实记录）

**当前状态：尚未完成跨厂商模型实测**（验收表第 8 项）。为避免填写未实测的结论，本节只给出统一测试样例与记录表；
每个实际跑通的「厂商 + 模型版本」填一行，未跑的不填。

**统一测试样例（同一版本仓库、同一组样例）**

| 样例 | 输入 | 运行命令 | 预期结果 |
|---|---|---|---|
| S1 主机侧用例 | 本仓库 `tests/case1~4,7~12` | `tests/caseN_..._host/run.bat`（逐个） | 10 个用例全部 `RESULT: PASS`（共 1104 项断言） |
| S2 硬件工程读回 | `hardware/ProPrj_智能夜灯 人体存在传感器_2027-01-01.epro2` | `lceda-pro open --path <工程> --mode half_offline`，再 `invoke` 调 `eda.sch_Document.getElementsInRegion` 覆盖 `Schematic1/P1` 全区域 | 器件 31、导线/标签 78、网络 20（与 `hardware/logs/01`、`02` 一致） |

**实测记录表**

| 厂商 | 模型名称及版本 | Agent 平台 | 样例 | 预期 | 实测 | 运行命令 | 日期 |
|---|---|---|---|---|---|---|---|
| （待填） | | | S1 + S2 | PASS / 31 器件 / 20 网络 | | | |

### 已知不足与后续

- 配网页 `/api/log` 仍为整日拉取，未做增量；灯光日志 NVS 合并落盘（3s）牺牲异常掉电前最多 3s 的数据。
- 低功耗（light sleep / 电池供电）未启用。
- `sensor_radar` 等 4 处 SDK/硬件强耦合组件暂无主机单测（现有覆盖见 `tests/README.md`）；
  其中 `sensor_radar` 若要补主机测试需先实现 LD2420 设备模拟器，列为后续增强。
- `dns_server` 的字节序修复只做了主机回归与固件重编译，尚未重新烧录做板端复测。
