# 测试案例总览（tests/）

本目录把工程按组件拆成可以在**主机（PC）上单独测试**的用例，再加两例集成验证
（构建产物 + 板端整机）。所有用例都可重复运行、有明确的预期输出与退出码。

| 用例 | 目录 | 被测对象（组件） | 需要硬件 | 运行方式 |
|---|---|---|---|---|
| case1 | `case1_light_core_host/` | `components/light_core`（色温算法 / 日出日落 / 定时窗口 / 时段判断 / 情景预设解析） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case2 | `case2_ld2420_host/` | `components/ld2420`（64 字节协议帧解析、命令收发、存在去抖、GPIO 回退） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case3 | `case3_sensor_pir_host/` | `components/sensor_pir`（GPIO 中断→队列→任务→回调、使能/禁用语义） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case4 | `case4_cp_codec_host/` | `components/captive_portal/cp_timers_codec.c`（定时列表编解码、v1 兼容、非法输入） | 否，只要 gcc | `run.bat` 或 `./run.sh` |
| case5 | `case5_build_check/` | 整包固件构建产物（target/工程名/bin 体积 vs 分区） | 否，需 ESP-IDF v6.1 | IDF 环境中 `run.bat` / `run.sh` |
| case6 | `case6_device_selftest/` | 整机集成（串口命令行 + 灯控/雷达/设置链路，可选 HTTP 配网页） | **是**（ESP32-C3 板 + 串口） | `python device_selftest.py --port COM6 [--host IP]` |

## 环境准备

- **gcc**（case1~4）：Windows 装 MinGW-w64 / TDM-GCC，Linux/macOS 自带 clang/gcc 即可，
  保证 `gcc` 在 `PATH` 中。
- **ESP-IDF v6.1**（case5）：在 ESP-IDF 命令行（`export.bat` 后）或 ESP-IDF PowerShell 中运行。
- **Python 3 + pyserial**（case6 串口部分）：`pip install pyserial`；仅 `--host` 时不需要 pyserial。
- 主机用例用的 stub 头文件在 `tests/stubs/`（最小 FreeRTOS 队列/任务、GPIO、esp_err、esp_log）。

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
实测：`night_light.bin` 1,374,656 bytes（0x14f9c0），余量 591,424 bytes（30.1%）。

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
实测（COM6，v1.0.3）：min heap 114,208 B，`radar=ready`，on/off 切换正常，无异常日志。

## 最近一次全量结果（2027-01-01，板子 = ESP32-C3 + LD2420 + PIR）

| 用例 | 结果 |
|---|---|
| case1 light_core host | PASS 74 checks |
| case2 ld2420 host | PASS 75 checks |
| case3 sensor_pir host | PASS 23 checks |
| case4 cp_timers codec host | PASS 50 checks |
| case5 build check | PASS 6 checks（0 warning，余量 30.1%） |
| case6 device selftest | PASS 10 checks |

主机侧 4 个用例合计 222 项断言，不需要任何硬件即可复现。
