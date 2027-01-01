# 测试案例总览（tests/）

本目录把工程按组件拆成可以在**主机（PC）上单独测试**的用例，再加两例集成验证
（构建产物 + 板端整机）。所有用例都可重复运行、有明确的预期输出与退出码。

| 用例 | 目录 | 被测对象（组件） | 需要硬件 | 运行方式 |
|---|---|---|---|---|
| case1 | `case1_light_core_host/` | `components/light_core`（色温算法 / 日出日落 / 定时窗口 / 时段判断 / 情景预设解析） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case2 | `case2_ld2420_host/` | `components/ld2420`（协议帧解析、命令收发、存在去抖、GPIO 回退） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case3 | `case3_sensor_pir_host/` | `components/sensor_pir`（GPIO 中断→队列→任务→回调、使能/禁用语义） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case4 | `case4_cp_codec_host/` | `components/captive_portal/cp_timers_codec.c`（定时列表编解码、v1 兼容、非法输入） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case5 | `case5_build_check/` | 整包固件构建产物（target/工程名/bin 体积 vs 分区） | 否，需 ESP-IDF v6.1 | IDF 环境中 `run.bat` / `run.sh` |
| case6 | `case6_device_selftest/` | 整机集成（串口命令行 + 灯控/雷达/设置链路，可选 HTTP 配网页） | **是**（ESP32-C3 板 + 串口） | `python device_selftest.py --port COM6 [--host IP]` |
| case7 | `case7_light_log_host/` | `components/light_log`（环形日志、延迟合并落盘、NVS 恢复、csv/json/text 导出） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case8 | `case8_led_dual_host/` | `components/led_dual`（LEDC 双通道、伽马/线性映射、硬件/软件渐变、呼吸/节拍动画） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case9 | `case9_mqtt_app_host/` | `components/mqtt_app`（启动/停止生命周期、事件分发、自动订阅、publish 校验、失败回滚） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case10 | `case10_ota_update_host/` | `components/ota_update`（升级任务、分块下载、进度、魔数拦截、各阶段失败与回滚） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case11 | `case11_dns_server_host/` | `components/dns_server`（DNS 查询解析与 A 记录应答、通配/精确规则、网卡/静态 IP） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case12 | `case12_sensor_lux_host/` | `components/sensor_lux`（ADC 配置、首样本 prime、低通滤波、取整/钳位） | 否，只要 g++ | `run.bat` 或 `./run.sh` |

## 环境准备

- **gcc / g++**（case1~4、case7~12）：Windows 装 MinGW-w64 / TDM-GCC，Linux/macOS 自带 clang/gcc 即可，
  保证 `gcc` / `g++` 在 `PATH` 中（case12 是 C++ 源文件，需要 `g++`）。
- **ESP-IDF v6.1**（case5）：在 ESP-IDF 命令行（`export.bat` 后）或 ESP-IDF PowerShell 中运行。
- **Python 3 + pyserial**（case6 串口部分）：`pip install pyserial`；仅 `--host` 时不需要 pyserial。
- 主机用例用的桩头文件在 `tests/stubs/`：最小 FreeRTOS（任务/队列/信号量/临界区）、GPIO、LEDC、
  NVS、esp_timer、esp_clk_tree、esp_http_client、esp_ota_ops、esp_mqtt_client、esp_netif、lwIP socket、
  esp_adc、espp 低通滤波器，以及 `esp_err.h` / `esp_log.h` / `esp_check.h` / `sdkconfig.h` 等。

## 逐个用例

### case1 · light_core 纯逻辑（74 checks）

```bat
cd tests\case1_light_core_host
run.bat
```

预期：`RESULT: PASS (74 checks)`，退出码 0。
覆盖：色温线性/宽域映射与单调性、北京夏至/冬至日出日落范围、极地不越界、
定点/时段/日出日落/昼夜/跨午夜/越界夹取、区间半开与跨午夜、情景预设解析与非法输入不改写输出。

### case2 · LD2420 雷达驱动（75 checks）

```bat
cd tests\case2_ld2420_host
run.bat
```

预期：`RESULT: PASS (75 checks)`，退出码 0。
覆盖：能量帧 45 字节解析（状态/距离/16 门能量）、帧尾错丢弃与噪声后重同步、
文本模式 `ON / Range / OFF`、存在去抖（3/5 帧确认 + 3s 保持）、串口断流回退 GPIO、
读版本命令帧字节级比对 + 应答解析 + 超时 + 错误码判定。
（用内存串口 + 虚拟时钟 + 虚拟 IO 驱动真实驱动源码，不需要雷达模块。）

### case3 · PIR 驱动（23 checks）

```bat
cd tests\case3_sensor_pir_host
run.bat
```

预期：`RESULT: PASS (23 checks)`，退出码 0。
覆盖：未初始化 `set_enabled` 返回 `ESP_ERR_INVALID_STATE`、初始化后默认禁用且不挂中断、
使能后 `ISR → 队列 → 任务 → 回调` 链路、禁用清空残留事件不补触发、重复使能幂等。

### case4 · 配网定时列表编解码（50 checks）

```bat
cd tests\case4_cp_codec_host
run.bat
```

预期：`RESULT: PASS (50 checks)`，退出码 0。
覆盖：v2 往返一致、数值钳位（分钟/days/sun_offset/action/stage）、v1 旧格式迁移、
非法输入拒绝（字段数/越界/锚点与类型组合）、输出缓冲不足时截断且不越界。

### case5 · 构建与产物检查（6 checks）

```bat
cd tests\case5_build_check
run.bat
```

首次会自动 `idf.py set-target esp32c3` 再 `idf.py build`，随后校验：
target 为 esp32c3、工程名 night_light、存在 bin 与 flasher_args.json、
bin 体积小于 `ota_0` 分区且余量 ≥5%。
实测（修复 dns_server 后重新编译）：`night_light.bin` 1,374,672 bytes（0x14f9d0），余量 591,408 bytes（30.1%）。

### case6 · 板端整机自检（10 checks，需要板子）

```bat
python device_selftest.py --port COM6
rem 可选: 同一局域网下顺便校验配网页 API
python device_selftest.py --port COM6 --host 192.168.1.13
```

预期：`RESULT: PASS (10 checks)`，退出码 0。
覆盖：进入命令行提示符 `nl3>`、`heap` 最小空闲堆 > 50KB、`state` 块完整
（起止标记 / fw_version / light / radar / ssid）、`on`/`off` 命令切换灯态、
全程无 Guru/panic/assert；带 `--host` 时再校验 `/api/state`、`/api/state?log=1`、`/`。
实测（COM6，v1.0.3，DNS 修复前烧录）：min heap 114,208 B，`radar=ready`，on/off 切换正常，无异常日志。
（dns_server 字节序修复只重新编译并通过 case5，尚未重新烧录复跑 case6。）

### case7 · 灯光日志 light_log（85 checks）

```bat
cd tests\case7_light_log_host
run.bat
```

预期：`RESULT: PASS (85 checks)`，退出码 0。
覆盖：内存 NVS 驱动真实 `light_log.c`：初始化与字段换算（250cm→25、越界距离→255、PIR 标志、epoch 合法性）、
`recent_str` 最新在前、环形缓冲覆盖、延迟合并落盘（3000ms 窗口、后续事件不顺延、累计 4 条即写、手动 flush、clear）、
重启后从 NVS 恢复、`csv/json/text/stats` 输出、NULL 参数安全。

### case8 · 双色温 LED 驱动 led_dual（164 checks）

```bat
cd tests\case8_led_dual_host
run.bat
```

预期：`RESULT: PASS (164 checks)`，退出码 0。
覆盖：LEDC 定时器/双通道配置与 180° 相位交错、分辨率自动选择与 13bit/6bit 夹取、时钟回退 80MHz、
伽马 LUT 与线性模式的亮度/色温映射、亮度下限 20% 钳位、越界钳位、空闲切模式即时校正、
线性硬件 fade 与结束回调清位、渐变中切模式不打断、软件渐变（伽马 / 线性 >30s）、
30s 边界仍走硬件 fade、新请求取消渐变、呼吸/节拍动画相位与速度夹取、
退出动画恢复常态基线、set/off 退出动画、动画与渐变交互。

### case9 · MQTT 客户端封装 mqtt_app（115 checks）

```bat
cd tests\case9_mqtt_app_host
run.bat
```

预期：`RESULT: PASS (115 checks)`，退出码 0。
覆盖：默认 Kconfig 配置（uri/client_id/证书束/重连 3s/任务栈 8KB）、运行时覆盖并拷贝订阅主题
（栈上字符串被改写后仍正确订阅）、128 字节截断、空订阅主题关闭自动订阅、CONNECTED 自动订阅 + 上线回调、
DATA 非 NUL 结尾载荷按长度转发、各类状态/错误事件与未知事件不崩溃、publish 参数校验与转发
（data NULL 强制 len=0、二进制载荷、msg_id<0→ESP_FAIL）、重复启动拒绝、
init/register/start 失败回滚与重试、stop 幂等与重启。

### case10 · HTTP OTA 升级 ota_update（310 checks）

```bat
cd tests\case10_ota_update_host
run.bat
```

预期：`RESULT: PASS (310 checks)`，退出码 0。
覆盖：初始状态与 URL 参数校验、任务创建失败与回调/重试、成功路径（4096 分块、进度 -1→40→81→100、
写间隙 2ms、校验、切启动分区、1s 后重启、done 状态拒绝新请求）、chunked 未知长度（按 `OTA_SIZE_UNKNOWN` 申请、
进度保持 -1）、非固件魔数拦截、HTTP 初始化/连接/读头/404/302 失败、无分区/分区写入启动失败、
下载中断/空响应/下载不完整/写 flash 失败（均 abort）、校验失败不重复 abort、切分区失败、
失败回调与 close/cleanup 清理。

### case11 · 配网 DNS 劫持服务器 dns_server（166 checks）

```bat
cd tests\case11_dns_server_host
run.bat
```

预期：`RESULT: PASS (166 checks)`，退出码 0。
覆盖：标准 A 查询应答（ID 保留、QR=1、an_count=1、压缩指针 0xC00C、TYPE/CLASS/TTL=300/RDLENGTH=4/IP）、
通配规则用网卡 IP 应答、精确域名规则用静态 IP、IP 为 0 时跳过规则、AAAA/MX 等非 A 查询不回答案、
qd_count=0、非标准 OPCODE 丢弃（**回归：修复了未 `ntohs(flags)` 导致小端机上误回包的缺陷**）、
多问题已知限制、畸形超长标签健壮性、IPv4/IPv6/未知来源地址、socket/bind/recvfrom/sendto 失败路径、
句柄深拷贝与 stop 释放。

### case12 · 光敏 ADC 采集 sensor_lux（42 checks）

```bat
cd tests\case12_sensor_lux_host
run.bat
```

预期：`RESULT: PASS (42 checks)`，退出码 0。
覆盖：ADC unit1/channel2/12dB/默认位宽配置与 init 清零、首样本 prime 原值直通、
后续采样按一阶低通（τ=2s）收敛、输出四舍五入与 0..4095 钳位、500ms 采样周期、
读取失败不崩溃、重复 init 重新 prime。
（低通滤波器用与 espp 1.3.10 同算法/同成员名的桩替代，验证的是本工程 `sensor_lux.cpp` 的胶水与 prime 逻辑。）

## 剩余组件覆盖评估（为什么没有单独的主机用例）

| 组件 | 主体规模 | 依赖 | 结论与理由 | 现有覆盖 |
|---|---|---|---|---|
| `ld2420/src/ld2420_esp32.c` | 397 行 | ESP-IDF UART/GPIO 驱动、`esp_gpio_revoke` | 纯端口适配层：装 UART、参数/引脚复用、存在 GPIO、占用登记与任务壳；协议逻辑全在 `ld2420.c`。主机桩只能验证 SDK 调用参数透传，收益低 | 协议层 case2；端到端 case6（`radar=ready`） |
| `sensor_radar/sensor_radar.c` | 1053 行 | `ld2420_esp32`、NVS、任务 | 雷达业务编排：上电高阻引导时序、NVS 快照、配置读写握手、灵敏度/校准/撤销/恢复出厂状态机，全部依赖真实模块串口应答。主机测试需重写一个完整的 LD2420 设备模拟器，成本高；列为后续可选增强 | 协议层 case2；板端 case6（`radar=ready`） |
| `captive_portal/captive_portal.c`（主体） | 1622 行 | `esp_http_server`、`esp_wifi`、`esp_netif`、NVS | 纯逻辑（定时列表编解码）已拆到 `cp_timers_codec.c` 并由 case4 覆盖；DNS 劫持由 case11 覆盖；其余为 SoftAP/WiFi 事件/HTTP 处理器与 NVS 读写的胶水，强依赖 SDK 运行时，主机侧需要成片模拟 httpd/wifi，维护成本高 | case4 + case11；case6 `--host` 校验 `/api/state`、`/` |
| `debug_console/`（`debug_console.c`、`cmd_nvs.c`、`cmd_system_common.c`） | 2413 行 | `esp_console`、linenoise、`esp_vfs_dev`、NVS | 串口 REPL 与命令注册，命令处理函数直接调用 `esp_console` 输出与全局业务；不是可独立调用的纯函数，需在板端串口验证 | case6（`nl3>` 提示符、`heap`、`state`、`on`/`off`） |

结论：**所有与硬件/网络弱耦合、含纯逻辑或状态机的组件都已具备可运行的主机单测**（10 个主机用例、1104 项断言）；
剩下 4 处均为 ESP-IDF 运行时/真实外设强耦合的适配层或编排层，由协议层单测（case2/4/11）+ 构建检查（case5）+
板端自检（case6）覆盖，理由如上。

## 最近一次全量结果（2027-01-01，板子 = ESP32-C3 + LD2420 + PIR）

| 用例 | 结果 |
|---|---|
| case1 light_core host | PASS 74 checks |
| case2 ld2420 host | PASS 75 checks |
| case3 sensor_pir host | PASS 23 checks |
| case4 cp_timers codec host | PASS 50 checks |
| case5 build check | PASS 6 checks（0 error/0 warning，余量 30.1%） |
| case6 device selftest | PASS 10 checks（DNS 修复前烧录版本） |
| case7 light_log host | PASS 85 checks |
| case8 led_dual host | PASS 164 checks |
| case9 mqtt_app host | PASS 115 checks |
| case10 ota_update host | PASS 310 checks |
| case11 dns_server host | PASS 166 checks |
| case12 sensor_lux host | PASS 42 checks |

主机侧 10 个用例（case1~4、case7~12）合计 1104 项断言，不需要任何硬件即可复现。
