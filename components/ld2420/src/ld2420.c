/**
 * @file    ld2420.c
 * @brief   HLK-LD2420 通用非阻塞驱动实现
 *
 * @par 内部结构
 *  - 字节级解析状态机：串口字节由调用方从平台接收缓冲区
 *    （ESP32 的 FreeRTOS ringbuf / STM32 的 lwrb 等）中取出后
 *    逐字节喂入，驱动内部不保存接收缓冲、无窥读
 *  - 帧类型：能量帧 / 调试帧 / 命令应答帧 / 文本行
 *  - 命令状态机：单命令槽，支持"进入配置模式"的两次发送时序
 *  - 存在状态合成：串口数据优先，串口中断时回退到存在 IO
 */
#include "ld2420.h"

#include <string.h>
#include <stdlib.h> /* atoi */

/* ==================== 内部参数 ==================== */

#define LD2420_CMD_TIMEOUT_MS 500    /* 普通命令超时时间（毫秒） */
#define LD2420_ENTER_TIMEOUT_MS 1000 /* 进入配置模式超时（含两次发送间隔） */
#define LD2420_ENTER_GAP_MS 50       /* 进入配置模式两次发送的间隔（协议要求连发） */
#define LD2420_DATA_VALID_MS 1000    /* 串口数据有效窗口：1 秒内无数据帧视为串口中断 */

/* 帧长度常量 */
#define LD2420_ENERGY_FRAME_LEN 45  /* 能量帧总长：4 头 + 2 长 + 1 状态 + 2 距离 + 32 能量 + 4 尾 */
#define LD2420_DEBUG_FRAME_LEN 1288 /* 调试帧总长：4 头 + 20*16*4 数据 + 4 尾 */
#define LD2420_DEBUG_PAYLOAD 1280   /* 调试帧数据区长度 = 20*16*4 */

/* 命令码（小端传输） */
#define CMD_READ_VERSION 0x0000    /* 读固件版本 */
#define CMD_WRITE_REGISTER 0x0001  /* 写寄存器（实测只读，通常报错 0x0001） */
#define CMD_READ_REGISTER 0x0002   /* 读寄存器 */
#define CMD_WRITE_ABD 0x0007       /* 写 ABD 参数（实际配置通道） */
#define CMD_READ_ABD 0x0008        /* 读 ABD 参数 */
#define CMD_WRITE_SYS_PARAM 0x0012 /* 写系统参数 */
#define CMD_RESTART 0x0068         /* 重启（无应答） */
#define CMD_DISABLE_CONF 0x00FE    /* 退出配置模式 */
#define CMD_ENABLE_CONF 0x00FF     /* 进入配置模式（需连发两次，携带协议版本号） */

/* ABD 参数地址 */
#define ABD_REG_ROI_MIN 0x0000    /* 检测起始门 */
#define ABD_REG_ROI_MAX 0x0001    /* 检测结束门 */
#define ABD_REG_TIMEOUT 0x0004    /* 无人保持秒数 */
#define ABD_REG_MOVE_BASE 0x0010  /* 门 i 运动阈值 = 0x0010 + i */
#define ABD_REG_STILL_BASE 0x0020 /* 门 i 静止阈值 = 0x0020 + i */

/* 系统参数地址 */
#define SYS_PARAM_MODE 0x0000 /* 系统输出模式 */

#define LD2420_PROTO_VER 0x0002 /* 配置协议版本 */
#define LD2420_FW_VER_MAX 15    /* 固件版本字符串最大长度 */

#define LD2420_RX_CHUNK 64 /* 每次从平台缓冲区读取的字节数 */
#define LD2420_LOG_ENERGY_EVERY 300 /* 能量模式：每 300 帧打印一行能量数据（约 5 分钟一行；
                                     * 实时 16 门能量看 `raw` 命令或 /api/state 的 radar_gates，
                                     * 不必每秒刷一行占串口/USB 带宽） */

/* 底噪校准参数（参考 ESPHome 官方 ld2420 组件 auto_calibrate_sensitivity）：
 * 运动门限 = 峰值 × (1 + 1.5) = 2.5×peak
 * 静止门限 = 峰值 × (1 + 1.25) = 2.25×peak
 * 比原先的 5×/2× 更贴合真实底噪：静止门限略抬高，减少风扇/窗帘等引起的"静止存在"误报 */
#define CAL_MOVE_PCT_DEFAULT 250U
#define CAL_STILL_PCT_DEFAULT 225U

/* 校准门限下限(ESPHome 官方出厂表, fw v1.6.1 实测稳定):
 * 安静环境下噪声峰值很低, 直接按 250% 算出的远门门限仅 60~110,
 * 偶发噪声尖峰就会触发并(配合模块超时)长时间锁成"有人";
 * 校准结果只允许高于出厂表, 噪声大时按峰值抬高, 不把门限压低到出厂值以下 */
static const uint32_t CAL_FACTORY_MOVE[LD2420_GATE_NUM] = {
    60000, 30000, 400, 250, 250, 250, 250, 250,
    250, 250, 250, 250, 250, 250, 250, 250};
static const uint32_t CAL_FACTORY_STILL[LD2420_GATE_NUM] = {
    40000, 20000, 200, 200, 200, 200, 200, 150,
    150, 100, 100, 100, 100, 100, 100, 100};

/* 存在状态去抖默认参数（帧级滑窗占比，避免零星单帧误报把"有人"无限续命） */
#define PRESENCE_ON_MS_DEFAULT 300U    /* 无人->有人：最短稳定时间 */
#define PRESENCE_HOLD_MS_DEFAULT 3000U /* 有人->无人：连续 3s 无原始有人帧才确认 */
#define PRESENCE_ON_HITS 3             /* 近 5 帧中至少 3 帧原始有人才确认 */
#define PRESENCE_ON_RECENT 5
#define PRESENCE_KEEP_PCT 30U          /* 滑窗内原始有人帧占比 <30% 判无人 */
#define PRESENCE_MIN_SAMPLES 16        /* 至少 16 帧样本才按占比撤销 */

/* ==================== 内部工具函数 ====================
 * （内部类型 cmd_type_t / rx_state_t / struct ld2420 已移到
 *   ld2420.h 中，供使用者静态声明 ld2420_t 存储） */

/**
 * @brief 读取平台毫秒时间
 * @param dev 设备句柄（实际调用 port->now_ms(user_ctx)）
 * @return 当前毫秒计数（32 位，回绕由 elapsed_ms() 处理）
 * @note 内部工具函数，只在驱动自己调用时使用
 */
static uint32_t now_ms(const ld2420_t *dev)
{
    return dev->port->now_ms(dev->user_ctx);
}

/**
 * @brief 计算两个毫秒时间戳的差值
 * @param from 起始时间戳
 * @param now  当前时间戳
 * @return now - from（无符号减法，32 位溢出回绕时仍得到正确的小间隔）
 */
static uint32_t elapsed_ms(uint32_t from, uint32_t now)
{
    return now - from;
}

/**
 * @brief 通过端口层把一帧数据发到串口
 * @param dev  设备句柄
 * @param data 待发送字节
 * @param len  字节数
 * @note 直接转调 port->uart_write()，是否阻塞由平台实现决定（ESP32 端口层拷入 TX 缓冲即返回）
 */
static void port_write(ld2420_t *dev, const uint8_t *data, uint16_t len)
{
    dev->port->uart_write(data, len, dev->user_ctx);
}

/**
 * @brief 构建命令帧
 *
 * 帧格式（全部小端）：
 *   FD FC FB FA | len(2) | cmd(2) | data(n) | 04 03 02 01
 *   其中 len = data 长度 + 2（命令码占 2 字节）
 *
 * @param buf      输出缓冲（调用方保证至少 4+2+2+data_len+4 字节）
 * @param cmd_code 命令码（如 CMD_ENABLE_CONF = 0x00FF）
 * @param data     命令数据段，可为 NULL（data_len = 0 时）
 * @param data_len 数据段长度
 * @return 帧总长度
 */
static uint16_t build_cmd_frame(uint8_t *buf, uint16_t cmd_code, const uint8_t *data, uint16_t data_len)
{
    uint16_t len = (uint16_t)(data_len + 2);
    uint16_t p = 0;

    buf[p++] = 0xFD;
    buf[p++] = 0xFC;
    buf[p++] = 0xFB;
    buf[p++] = 0xFA;
    buf[p++] = (uint8_t)(len & 0xFF);
    buf[p++] = (uint8_t)(len >> 8);
    buf[p++] = (uint8_t)(cmd_code & 0xFF);
    buf[p++] = (uint8_t)(cmd_code >> 8);
    if (data_len > 0)
    {
        memcpy(&buf[p], data, data_len);
        p = (uint16_t)(p + data_len);
    }
    buf[p++] = 0x04;
    buf[p++] = 0x03;
    buf[p++] = 0x02;
    buf[p++] = 0x01;
    return p;
}

/**
 * @brief 构建 ABD 参数数据段：每对 = 寄存器地址(2B 小端) + 数值(4B 小端)
 * @param buf  输出缓冲（至少 n*6 字节）
 * @param regs 寄存器地址数组（长度 >= n）
 * @param vals 数值数组（长度 >= n，32 位、按小端拆字节）
 * @param n    寄存器个数
 * @return 数据段长度（= n * 6）
 */
static uint16_t build_abd_data(uint8_t *buf, const uint16_t *regs, const uint32_t *vals, uint8_t n)
{
    uint16_t p = 0;
    for (uint8_t i = 0; i < n; i++)
    {
        buf[p++] = (uint8_t)(regs[i] & 0xFF);
        buf[p++] = (uint8_t)(regs[i] >> 8);
        buf[p++] = (uint8_t)(vals[i] & 0xFF);
        buf[p++] = (uint8_t)((vals[i] >> 8) & 0xFF);
        buf[p++] = (uint8_t)((vals[i] >> 16) & 0xFF);
        buf[p++] = (uint8_t)((vals[i] >> 24) & 0xFF);
    }
    return p;
}

/* ==================== 调试日志 ====================
 * 所有日志走 LD2420_LOGI 宏（默认 printf → 平台重定向的 fputc；
 * ESP32 可覆盖为 ESP_LOGI，见 ld2420.h 尾部"调试日志"一节）。
 * 需全工程以 -DLD2420_LOG_ENABLE=1 编译启用。
 */

#if LD2420_LOG_ENABLE
/**
 * @brief 命令类型的可读名字（仅日志用）
 * @param t 命令类型枚举
 * @return 静态字符串，未知类型返回 "?"
 * @note 只在 LD2420_LOG_ENABLE = 1 时参与编译
 */
static const char *cmd_type_name(cmd_type_t t)
{
    switch (t)
    {
    case CT_ENTER_CONF:   return "ENTER_CFG";
    case CT_EXIT_CONF:    return "EXIT_CFG";
    case CT_READ_VERSION: return "READ_VER";
    case CT_SET_MODE:     return "SET_MODE";
    case CT_WRITE_ABD:    return "WRITE_ABD";
    case CT_READ_ABD:     return "READ_ABD";
    case CT_READ_REG:     return "READ_REG";
    case CT_RESTART:      return "RESTART";
    case CT_NONE:         return "NONE";
    default:              return "?";
    }
}
#endif /* LD2420_LOG_ENABLE */

/**
 * @brief 发起一条命令（内部入口：预构建帧并进入命令状态机）
 * @param dev      设备句柄
 * @param type     命令类型（决定 cmd_tick() 里的发送时序与结果判定）
 * @param cmd_code 协议命令码（应答帧 [6] 字节需与之匹配）
 * @param data     命令数据段，可为 NULL
 * @param data_len 数据段长度
 * @return true = 命令已发起；false = 有命令在执行中，本次忽略
 * @note 只做"预构建帧 + 占槽"，真正的发送由下一次 cmd_tick() 完成（非阻塞）；
 *       校准流程内部直接调用本函数，绕过 cal_active() 的保护
 */
static bool start_cmd_raw(ld2420_t *dev, cmd_type_t type, uint16_t cmd_code, const uint8_t *data, uint16_t data_len)
{
    if (dev->cmd_type != CT_NONE)
    {
        return false; /* 已有命令在执行 */
    }
    dev->cmd_type = type;
    dev->cmd_status = LD2420_CMD_BUSY;
    dev->cmd_got_ack = false;
    dev->cmd_ack_error = 0;
    dev->cmd_step = 0;
    dev->cmd_code = cmd_code;
    dev->cmd_frame_len = build_cmd_frame(dev->cmd_frame, cmd_code, data, data_len);
    dev->cmd_start_ms = now_ms(dev);
    dev->cmd_last_send_ms = 0; /* 置 0 保证第一次 update 立即发送 */
    LD2420_LOGI("[CMD] send: %s code=0x%04x len=%u\n",
                cmd_type_name(type), (unsigned)cmd_code, (unsigned)dev->cmd_frame_len);
    return true;
}

/**
 * @brief 底噪校准是否正占用命令槽
 * @param dev 设备句柄
 * @return true = 正在校准（命令槽归校准状态机）；false = IDLE/DONE/FAIL，可接受外部命令
 */
static bool cal_active(const ld2420_t *dev)
{
    return dev->cal_phase != CPH_IDLE && dev->cal_phase != CPH_DONE && dev->cal_phase != CPH_FAIL;
}

/**
 * @brief 命令入口（公共 API 用）：校准流程运行期间拒绝
 * @param dev      设备句柄
 * @param type     命令类型
 * @param cmd_code 协议命令码
 * @param data     命令数据段，可为 NULL
 * @param data_len 数据段长度
 * @return true = 命令已发起；false = 正在校准或有命令在执行
 */
static bool start_cmd(ld2420_t *dev, cmd_type_t type, uint16_t cmd_code, const uint8_t *data, uint16_t data_len)
{
    if (cal_active(dev))
    {
        return false; /* 命令槽被底噪校准占用 */
    }
    return start_cmd_raw(dev, type, cmd_code, data, data_len);
}

/* ==================== 初始化 ==================== */

/**
 * @brief 初始化驱动（静态内存，无堆分配）
 * @param dev 设备存储（由使用者静态声明 ld2420_t 后传入，整块被 memset 清零）
 * @param cfg 配置：port 必填，且 uart_write / uart_read / now_ms 三个接口都不能为 NULL
 * @return 0 = 成功；-1 = dev/cfg/port 为空或必选接口缺失
 * @note 初始化后存在滤波参数为默认值（on 300ms / hold 3000ms，系数 250%/225%）；
 *       存在 IO 回退只在 read_presence_io 非 NULL 时可用
 */
int ld2420_init(ld2420_t *dev, const ld2420_config_t *cfg)
{
    /* 参数检查：设备存储、端口层及其必选接口缺一不可 */
    if (dev == NULL || cfg == NULL || cfg->port == NULL)
    {
        return -1;
    }
    if (cfg->port->uart_write == NULL || cfg->port->uart_read == NULL || cfg->port->now_ms == NULL)
    {
        return -1;
    }

    memset(dev, 0, sizeof(*dev));
    dev->port = cfg->port;
    dev->user_ctx = cfg->user_ctx;
    dev->on_energy = cfg->on_energy;
    dev->on_debug = cfg->on_debug;
    dev->on_text = cfg->on_text;
    dev->on_presence = cfg->on_presence;
    dev->on_cmd_done = cfg->on_cmd_done;
    dev->state = LD2420_STATE_NONE;
    dev->cmd_status = LD2420_CMD_IDLE;
    dev->fw_version[0] = '\0';
    dev->present_on_ms = PRESENCE_ON_MS_DEFAULT;
    dev->present_hold_ms = PRESENCE_HOLD_MS_DEFAULT;
    dev->cal_move_pct = CAL_MOVE_PCT_DEFAULT;
    dev->cal_still_pct = CAL_STILL_PCT_DEFAULT;
    LD2420_LOGI("[LD2420] init ok (presence filter on=%u ms hold=%u ms, cal factors %u%%/%u%%)\n",
                (unsigned)PRESENCE_ON_MS_DEFAULT, (unsigned)PRESENCE_HOLD_MS_DEFAULT,
                (unsigned)CAL_MOVE_PCT_DEFAULT, (unsigned)CAL_STILL_PCT_DEFAULT);
    return 0;
}

/* ==================== 数据帧解析（字节级状态机） ====================
 *
 * 串口字节由调用方从平台接收缓冲区（ESP32 的 FreeRTOS ringbuf /
 * STM32 的 lwrb 等）中读出后逐字节喂入 rx_feed_byte()，
 * 驱动内部不保存接收缓冲。
 *
 * 帧类型与帧头：
 *   能量帧：   F4 F3 F2 F1 ... F8 F7 F6 F5            共 45 字节
 *   调试帧：   AA BF 10 14 ... FD FC FB FA            共 1288 字节
 *   命令应答： FD FC FB FA len(2) ... 04 03 02 01     长度可变
 *   文本行：   ON / OFF / Range XXXX（以换行结束）
 */

/* 各帧头 / 帧尾（用于逐字节校验） */
static const uint8_t ENERGY_HDR[4] = {0xF4, 0xF3, 0xF2, 0xF1};
static const uint8_t ENERGY_FTR[4] = {0xF8, 0xF7, 0xF6, 0xF5};
static const uint8_t DEBUG_HDR[4] = {0xAA, 0xBF, 0x10, 0x14};
static const uint8_t DEBUG_FTR[4] = {0xFD, 0xFC, 0xFB, 0xFA};
static const uint8_t ACK_HDR[4] = {0xFD, 0xFC, 0xFB, 0xFA};
static const uint8_t ACK_FTR[4] = {0x04, 0x03, 0x02, 0x01};

/* 收到数据帧后更新最近数据（三种模式统一调用） */
static void update_presence(ld2420_t *dev);

/**
 * @brief 收到一帧有效数据后刷新"最近数据"并喂一次存在判定
 * @param dev         设备句柄
 * @param state       本帧检测状态（NONE / MOVE / STILL）
 * @param distance_cm 本帧目标距离（cm）
 * @note 能量帧 / 文本帧解析成功后统一调用；这里负责更新 last_data_ms、
 *       state、distance_cm、rx_frames，然后调 update_presence() 压入一个滑窗样本。
 *       前 3 帧每帧打一条 [RX] 心跳，之后每 100 帧一条 —— 没有 [RX] 行说明串口没通。
 */
static void on_data_frame(ld2420_t *dev, ld2420_state_t state, uint16_t distance_cm)
{
    dev->has_data = true;
    dev->last_data_ms = now_ms(dev);
    dev->state = state;
    dev->distance_cm = distance_cm;
    dev->rx_frames++;
    /* 每帧喂一次存在判定：帧级滑窗，杜绝 10ms 轮询把同一帧重复计入 */
    update_presence(dev);
    if (dev->rx_frames <= 3 || (dev->rx_frames % 100) == 0)
    {
        /* 接收路径心跳：前 3 帧每帧打一次，之后每 100 帧一次 —— 没有 [RX] 行说明串口接收没通 */
        LD2420_LOGI("[RX] data frame #%u state=%u dist=%u\n",
                    (unsigned)dev->rx_frames, (unsigned)state, (unsigned)distance_cm);
    }
}

/**
 * @brief 解析命令应答帧（frame 为完整应答帧）
 *
 * 应答帧格式（全部小端）：
 *   [0..3]  FD FC FB FA
 *   [4..5]  len（载荷字节数）
 *   [6]     命令码低字节（与发送时一致）
 *   [7]     状态位（应答固定 0x01）
 *   [8..9]  错误码（0 = 成功）
 *   [10..]  命令相关数据：
 *       读版本：[10]=长度, [12..]=ASCII 版本字符串
 *       读寄存器：每寄存器 2 字节
 *       读 ABD：每寄存器 4 字节
 * @param dev   设备句柄
 * @param frame 完整应答帧（至少 6+len+4 字节，帧尾已校验过）
 * @note 只处理与当前 cmd_code 低字节匹配的应答，其余（迟到的旧应答）直接丢弃；
 *       读版本结果写进 dev->fw_version，读寄存器写 cmd_result，
 *       读 ABD 批量结果写 cmd_results[]/cmd_result_count
 */
static void on_cmd_ack(ld2420_t *dev, const uint8_t *frame)
{
    /* 只处理当前正在执行的命令的应答，其余忽略（防串扰） */
    if (dev->cmd_type == CT_NONE || frame[6] != (uint8_t)(dev->cmd_code & 0xFF))
    {
        return;
    }
    dev->cmd_got_ack = true;
    dev->cmd_ack_error = (uint16_t)(frame[8] | (frame[9] << 8));

    const uint8_t *p = &frame[10]; /* 命令数据区起点 */
    if (dev->cmd_type == CT_READ_VERSION)
    {
        /* [10] = 版本长度，[12..] = ASCII 字符串（[11] 为填充，忽略） */
        uint8_t ver_len = p[0];
        if (ver_len > LD2420_FW_VER_MAX)
        {
            ver_len = LD2420_FW_VER_MAX;
        }
        memcpy(dev->fw_version, &p[2], ver_len);
        dev->fw_version[ver_len] = '\0';
    }
    else if (dev->cmd_type == CT_READ_REG)
    {
        dev->cmd_result = (uint32_t)(p[0] | (p[1] << 8));
    }
    else if (dev->cmd_type == CT_READ_ABD)
    {
        /* 支持单条命令批量读多个 ABD 寄存器：每个结果 4 字节小端 */
        uint16_t payload = (uint16_t)(frame[4] | (frame[5] << 8));
        uint16_t n = (payload >= 4) ? (uint16_t)((payload - 4) / 4) : 0;
        if (n > LD2420_ABD_MAX_REGS)
            n = LD2420_ABD_MAX_REGS;
        /* 防止应答帧实际字节数不足 */
        uint16_t avail = (uint16_t)(dev->rx_ack_total - 4 - 10);
        if (avail / 4 < n)
            n = (uint16_t)(avail / 4);
        for (uint16_t i = 0; i < n; i++)
        {
            const uint8_t *q = &p[i * 4];
            dev->cmd_results[i] = (uint32_t)q[0] | ((uint32_t)q[1] << 8) |
                                  ((uint32_t)q[2] << 16) | ((uint32_t)q[3] << 24);
        }
        dev->cmd_result_count = (uint8_t)n;
        dev->cmd_result = (n > 0) ? dev->cmd_results[0] : 0;
    }
}

/**
 * @brief 解析一行已收完的文本（简单文本模式的 ON / OFF / Range XXXX）
 * @param dev 设备句柄（行内容已在 dev->rx_frame 中，且已去掉 \r\n）
 * @note 行内容无法识别时直接返回，不更新状态；
 *       ON 行不带距离，沿用上一次 Range 的距离（避免距离在 16/0 之间跳）
 */
static void parse_text_line(ld2420_t *dev)
{
    char *line = (char *)dev->rx_frame;
    ld2420_text_t t;

    if (strcmp(line, "ON") == 0)
    {
        t.state = LD2420_STATE_STILL;
        t.distance_cm = dev->distance_cm; /* ON 行不带距离：保留最近一次 Range 的距离，避免状态查询值在 16/0 间跳动 */
    }
    else if (strcmp(line, "OFF") == 0)
    {
        t.state = LD2420_STATE_NONE;
        t.distance_cm = 0; /* 无人 */
    }
    else if (strncmp(line, "Range", 5) == 0)
    {
        t.state = LD2420_STATE_MOVE; /* 运动目标，XXXX = 距离 cm */
        t.distance_cm = (uint16_t)atoi(line + 6);
    }
    else
    {
        return; /* 无法识别的行，忽略 */
    }
    on_data_frame(dev, t.state, t.distance_cm);
    if (dev->on_text)
    {
        dev->on_text(&t, dev->user_ctx);
    }
}

/**
 * @brief 字节级解析状态机：每读到一个字节调用一次
 *
 * 同步策略：收到疑似帧头即进入对应接收状态，逐字节校验帧头，
 * 不符则退回同步态并重新处理当前字节（避免误吞后续帧头）；
 * 帧尾不符或长度非法则丢弃整帧回到同步态。
 * @param dev 设备句柄（rx_state / rx_pos / rx_frame 等解析状态都在其中）
 * @param b   本次收到的一个字节
 * @note 内部 while(guard<8) 保证"退回同步态后重新处理当前字节"不会死循环；
 *       载荷中会逐字节检测新帧头，用于从截断/损坏的帧里自动重同步
 */
static void rx_feed_byte(ld2420_t *dev, uint8_t b)
{
    int guard = 0; /* 防止异常输入导致死循环 */
    while (guard++ < 8)
    {
        switch (dev->rx_state)
        {

        case RX_SYNC:
            dev->rx_match = 0;
            if (b == 0xF4)
            {
                dev->rx_state = RX_ENERGY;
                dev->rx_pos = 1;
                dev->rx_frame[0] = b;
            }
            else if (b == 0xAA)
            {
                dev->rx_state = RX_DEBUG;
                dev->rx_pos = 1;
                dev->rx_frame[0] = b;
            }
            else if (b == 0xFD)
            {
                dev->rx_state = RX_ACK;
                dev->rx_pos = 1;
                dev->rx_frame[0] = b;
                dev->rx_ack_total = 0;
            }
            else if (b == 'O' || b == 'R')
            {
                dev->rx_state = RX_TEXT;
                dev->rx_pos = 1;
                dev->rx_frame[0] = b;
            }
            /* 其余字节（噪声）直接忽略 */
            return;

        case RX_ENERGY:
            /* 前 4 字节校验帧头 */
            if (dev->rx_pos < 4 && b != ENERGY_HDR[dev->rx_pos])
            {
                dev->rx_state = RX_SYNC;
                continue; /* 重新处理本字节（可能是新帧头） */
            }
            if (dev->rx_pos >= 4)
            {
                /* 载荷中逐字节检测新的帧头：旧帧判为损坏，丢弃并重新同步到新帧
                 * （帧头 4 字节不存储，rx_frame[0..3] 保留的同值帧头仍然有效） */
                if (b == ENERGY_HDR[dev->rx_match])
                {
                    if (++dev->rx_match == 4)
                    {
                        dev->rx_pos = 4;
                        dev->rx_match = 0;
                        return;
                    }
                }
                else if (b == ENERGY_HDR[0])
                {
                    dev->rx_match = 1;
                }
                else
                {
                    dev->rx_match = 0;
                }
            }
            dev->rx_frame[dev->rx_pos++] = b;
            if (dev->rx_pos == LD2420_ENERGY_FRAME_LEN)
            {
                /* 整帧收齐：校验帧尾并解析 */
                if (memcmp(&dev->rx_frame[41], ENERGY_FTR, 4) != 0)
                {
                    dev->rx_state = RX_SYNC; /* 帧尾不符，丢弃整帧 */
                    return;
                }
                dev->energy.state = (ld2420_state_t)dev->rx_frame[6];
                dev->energy.distance_cm = (uint16_t)(dev->rx_frame[7] | (dev->rx_frame[8] << 8));
                for (int i = 0; i < LD2420_GATE_NUM; i++)
                {
                    dev->energy.energy[i] = (uint16_t)(dev->rx_frame[9 + i * 2] |
                                                       (dev->rx_frame[10 + i * 2] << 8));
                }
                if (dev->cal_phase == CPH_COLLECT)
                {
                    /* 底噪校准（ESPHome 64 帧滑窗）：避免单帧尖峰直接抬高门限 */
                    for (int i = 0; i < LD2420_GATE_NUM; i++)
                        dev->cal_window[i][dev->cal_wpos] = dev->energy.energy[i];
                    dev->cal_wpos++;
                    if (dev->cal_wpos >= LD2420_CAL_WINDOW)
                        dev->cal_wpos = 0;
                    if (dev->cal_wcount < LD2420_CAL_WINDOW)
                        dev->cal_wcount++;

                    uint16_t w_peak[LD2420_GATE_NUM];
                    uint32_t w_sum[LD2420_GATE_NUM];
                    for (int i = 0; i < LD2420_GATE_NUM; i++)
                    {
                        w_peak[i] = dev->cal_window[i][0];
                        w_sum[i] = dev->cal_window[i][0];
                    }
                    for (uint8_t k = 1; k < dev->cal_wcount; k++)
                    {
                        for (int i = 0; i < LD2420_GATE_NUM; i++)
                        {
                            uint16_t v = dev->cal_window[i][k];
                            w_sum[i] += v;
                            if (v > w_peak[i])
                                w_peak[i] = v;
                        }
                    }
                    for (int i = 0; i < LD2420_GATE_NUM; i++)
                    {
                        dev->cal_avg[i] = (uint16_t)(w_sum[i] / dev->cal_wcount);
                        if (w_peak[i] > dev->cal_peak[i])
                            dev->cal_peak[i] = w_peak[i];
                    }
                    dev->cal_frames++;
                }
                /* 业务日志：每 10 帧打印一行能量数据（观察各门能量/目标距离） */
                if (dev->rx_frames % LD2420_LOG_ENERGY_EVERY == 0)
                {
                    LD2420_LOGI("[LD2420] energy: state=%u dist=%ucm e=[%u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u]\n",
                                (unsigned)dev->energy.state, (unsigned)dev->energy.distance_cm,
                                (unsigned)dev->energy.energy[0], (unsigned)dev->energy.energy[1],
                                (unsigned)dev->energy.energy[2], (unsigned)dev->energy.energy[3],
                                (unsigned)dev->energy.energy[4], (unsigned)dev->energy.energy[5],
                                (unsigned)dev->energy.energy[6], (unsigned)dev->energy.energy[7],
                                (unsigned)dev->energy.energy[8], (unsigned)dev->energy.energy[9],
                                (unsigned)dev->energy.energy[10], (unsigned)dev->energy.energy[11],
                                (unsigned)dev->energy.energy[12], (unsigned)dev->energy.energy[13],
                                (unsigned)dev->energy.energy[14], (unsigned)dev->energy.energy[15]);
                }
                on_data_frame(dev, dev->energy.state, dev->energy.distance_cm);
                if (dev->on_energy)
                {
                    dev->on_energy(&dev->energy, dev->user_ctx);
                }
                dev->rx_state = RX_SYNC;
            }
            return;

        case RX_DEBUG:
            if (dev->rx_pos < 4)
            {
                /* 前 4 字节校验帧头 */
                if (b != DEBUG_HDR[dev->rx_pos])
                {
                    dev->rx_state = RX_SYNC;
                    continue; /* 重新处理本字节 */
                }
                dev->rx_frame[dev->rx_pos++] = b;
                return;
            }
            if (dev->rx_pos < 4 + LD2420_DEBUG_PAYLOAD)
            {
                /* 数据区中逐字节检测新的帧头：旧帧判为损坏，丢弃并重新同步 */
                if (b == DEBUG_HDR[dev->rx_match])
                {
                    if (++dev->rx_match == 4)
                    {
                        dev->rx_pos = 4;
                        dev->rx_match = 0;
                        return;
                    }
                }
                else if (b == DEBUG_HDR[0])
                {
                    dev->rx_match = 1;
                }
                else
                {
                    dev->rx_match = 0;
                }
                /* 数据区：直接落进 debug_data（结构与字节流一致，无需搬移） */
                ((uint8_t *)&dev->debug_data)[dev->rx_pos - 4] = b;
                dev->rx_pos++;
                return;
            }
            /* 后 4 字节校验帧尾 */
            if (b != DEBUG_FTR[dev->rx_pos - 4 - LD2420_DEBUG_PAYLOAD])
            {
                dev->rx_state = RX_SYNC; /* 帧尾不符，丢弃整帧 */
                return;
            }
            dev->rx_pos++;
            if (dev->rx_pos == LD2420_DEBUG_FRAME_LEN)
            {
                /* 整帧收齐：数据已在 debug_data 中 */
                if (dev->on_debug)
                {
                    dev->on_debug(&dev->debug_data, dev->user_ctx);
                }
                dev->rx_state = RX_SYNC;
            }
            return;

        case RX_ACK:
            if (dev->rx_pos < 4)
            {
                /* 前 4 字节校验帧头 */
                if (b != ACK_HDR[dev->rx_pos])
                {
                    dev->rx_state = RX_SYNC;
                    continue; /* 重新处理本字节 */
                }
                dev->rx_frame[dev->rx_pos++] = b;
                return;
            }
            /* 载荷中逐字节检测新的帧头：旧帧判为损坏，丢弃并重新同步 */
            if (b == ACK_HDR[dev->rx_match])
            {
                if (++dev->rx_match == 4)
                {
                    dev->rx_pos = 4;
                    dev->rx_match = 0;
                    dev->rx_ack_total = 0;
                    return;
                }
            }
            else if (b == ACK_HDR[0])
            {
                dev->rx_match = 1;
            }
            else
            {
                dev->rx_match = 0;
            }
            dev->rx_frame[dev->rx_pos++] = b;
            /* 收满 6 字节后长度字段已知，可确定整帧总长 */
            if (dev->rx_pos == 6)
            {
                uint16_t len = (uint16_t)(dev->rx_frame[4] | (dev->rx_frame[5] << 8));
                dev->rx_ack_total = (uint16_t)(6 + len + 4);
                if (dev->rx_ack_total > sizeof(dev->rx_frame))
                {
                    dev->rx_state = RX_SYNC; /* 长度不合理，按垃圾丢弃 */
                    return;
                }
            }
            if (dev->rx_ack_total > 0 && dev->rx_pos == dev->rx_ack_total)
            {
                /* 整帧收齐：校验帧尾并派发 */
                if (memcmp(&dev->rx_frame[dev->rx_ack_total - 4], ACK_FTR, 4) != 0)
                {
                    dev->rx_state = RX_SYNC; /* 帧尾不符，丢弃整帧 */
                    return;
                }
                on_cmd_ack(dev, dev->rx_frame);
                dev->rx_state = RX_SYNC;
            }
            return;

        case RX_TEXT:
            if (b == '\n')
            {
                /* 行结束：去掉 \r\n 的 \r 后解析 */
                dev->rx_frame[dev->rx_pos] = '\0';
                if (dev->rx_pos > 0 && dev->rx_frame[dev->rx_pos - 1] == '\r')
                {
                    dev->rx_frame[dev->rx_pos - 1] = '\0';
                }
                parse_text_line(dev);
                dev->rx_state = RX_SYNC;
                return;
            }
            if (dev->rx_pos < sizeof(dev->rx_frame) - 1)
            {
                dev->rx_frame[dev->rx_pos++] = b;
            }
            else
            {
                dev->rx_state = RX_SYNC; /* 超长无换行 = 垃圾，丢弃 */
            }
            return;
        }
    }
}

/* ==================== 命令状态机 ==================== */

/**
 * @brief 结束当前命令：判定结果、清空命令槽、触发完成回调
 * @param dev 设备句柄
 * @note 结果判定：CT_RESTART 无应答 → 发出即 OK；收到应答且错误码 0 → OK；
 *       收到应答但错误码非 0 → FAIL_ERROR；完全没应答 → FAIL_TIMEOUT。
 *       结束后 cmd_status 保留本次结果（直到下一条命令发起），并同步调 on_cmd_done
 */
static void finish_cmd(ld2420_t *dev)
{
    ld2420_cmd_status_t st;
    if (dev->cmd_type == CT_RESTART)
    {
        st = LD2420_CMD_OK; /* 重启命令设计上无应答，发出即视为成功 */
    }
    else if (dev->cmd_got_ack && dev->cmd_ack_error == 0)
    {
        st = LD2420_CMD_OK;
    }
    else if (dev->cmd_got_ack)
    {
        st = LD2420_CMD_FAIL_ERROR;
    }
    else
    {
        st = LD2420_CMD_FAIL_TIMEOUT;
    }
    if (st == LD2420_CMD_OK)
    {
        LD2420_LOGI("[CMD] %s => OK\n", cmd_type_name(dev->cmd_type));
    }
    else if (st == LD2420_CMD_FAIL_TIMEOUT)
    {
        LD2420_LOGI("[CMD] %s => TIMEOUT (no ACK: check UART wiring/baud/DMA/power)\n",
                    cmd_type_name(dev->cmd_type));
    }
    else
    {
        LD2420_LOGI("[CMD] %s => ERROR (module ACK error code=0x%02x)\n",
                    cmd_type_name(dev->cmd_type), (unsigned)dev->cmd_ack_error);
    }
    dev->cmd_type = CT_NONE;
    dev->cmd_status = st;
    if (dev->on_cmd_done)
    {
        dev->on_cmd_done(st, dev->user_ctx);
    }
}

/**
 * @brief 推进命令状态机（每次 update 调用一次）
 * @param dev 设备句柄
 * @note  发送动作都在这里发生，start_cmd() 只负责预构建帧，
 *        因此整个驱动在任何调用路径上都不会阻塞。
 *        超时时间：普通命令 500ms，进配置模式 1000ms（含两次发送间隔 50ms）
 */
static void cmd_tick(ld2420_t *dev)
{
    if (dev->cmd_type == CT_NONE)
    {
        return;
    }
    uint32_t now = now_ms(dev);

    switch (dev->cmd_type)
    {
    case CT_ENTER_CONF:
        /* 进入配置模式：协议要求连发两次，间隔约 50ms */
        if (dev->cmd_step == 0)
        {
            port_write(dev, dev->cmd_frame, dev->cmd_frame_len);
            dev->cmd_step = 1;
            dev->cmd_last_send_ms = now;
        }
        else if (dev->cmd_step == 1 && elapsed_ms(dev->cmd_last_send_ms, now) >= LD2420_ENTER_GAP_MS)
        {
            port_write(dev, dev->cmd_frame, dev->cmd_frame_len);
            dev->cmd_step = 2;
            dev->cmd_last_send_ms = now;
        }
        if ((dev->cmd_step == 2 && dev->cmd_got_ack) ||
            elapsed_ms(dev->cmd_start_ms, now) >= LD2420_ENTER_TIMEOUT_MS)
        {
            finish_cmd(dev); /* 两次都发完且已收到应答：提前结束 */
        }
        break;

    case CT_RESTART:
        /* 重启无应答：发出后等固定时间判定成功 */
        if (dev->cmd_step == 0)
        {
            port_write(dev, dev->cmd_frame, dev->cmd_frame_len);
            dev->cmd_step = 1;
        }
        if (elapsed_ms(dev->cmd_start_ms, now) >= LD2420_CMD_TIMEOUT_MS)
        {
            finish_cmd(dev);
        }
        break;

    default:
        /* 普通命令：发送一次，等应答或超时 */
        if (dev->cmd_step == 0)
        {
            port_write(dev, dev->cmd_frame, dev->cmd_frame_len);
            dev->cmd_step = 1;
        }
        if (dev->cmd_got_ack || elapsed_ms(dev->cmd_start_ms, now) >= LD2420_CMD_TIMEOUT_MS)
        {
            finish_cmd(dev); /* 收到应答即提前结束（结果按错误码判定） */
        }
        break;
    }
}

/* ==================== 存在状态合成 ==================== */

/**
 * @brief 把一个原始判定压入帧级滑窗
 * @param dev 设备句柄
 * @param raw true = 本帧原始判定"有人"
 * @param t   采样时刻（ms）
 * @note 环形缓冲满后以"减去被覆盖的老样本"方式维护 pres_ones，
 *       因此 pres_ratio 始终反映最近 LD2420_PRESENCE_WIN（32）帧的占比
 */
static void presence_push(ld2420_t *dev, bool raw, uint32_t t)
{
    uint8_t old = dev->pres_hist[dev->pres_pos];
    dev->pres_hist[dev->pres_pos] = raw ? 1 : 0;
    dev->pres_pos++;
    if (dev->pres_pos >= LD2420_PRESENCE_WIN)
        dev->pres_pos = 0;
    if (dev->pres_count < LD2420_PRESENCE_WIN)
        dev->pres_count++;
    else
        dev->pres_ones -= old;
    dev->pres_ones += raw ? 1 : 0;
    dev->pres_ratio = dev->pres_count ?
                      (uint8_t)((uint32_t)dev->pres_ones * 100 / dev->pres_count) : 0;
    if (raw)
    {
        dev->pres_last_pos_ms = t;
        dev->last_active_state = dev->state; /* 供页面显示与滤波后的 present 一致的状态 */
    }
}

/**
 * @brief 统计最近 n 帧中原始"有人"帧数
 * @param dev 设备句柄
 * @param n   回溯帧数（内部按已填样本数 pres_count 截断）
 * @return 这 n 帧里的有人帧个数
 */
static uint8_t presence_recent_ones(const ld2420_t *dev, uint8_t n)
{
    if (n > dev->pres_count)
        n = dev->pres_count;
    uint8_t ones = 0;
    for (uint8_t k = 1; k <= n; k++)
    {
        uint8_t idx = (dev->pres_pos >= k) ?
                      (uint8_t)(dev->pres_pos - k) :
                      (uint8_t)(LD2420_PRESENCE_WIN + dev->pres_pos - k);
        ones += dev->pres_hist[idx];
    }
    return ones;
}

/**
 * @brief 合成存在状态（帧级滑窗占比 + 保持时间，带去抖滤波）
 *
 * 仲裁规则：
 *  - 串口数据新鲜（1 秒内收到过数据帧）→ 以串口检测状态为准，每收到一帧采样一次
 *  - 串口数据中断/校准期间 → 持续喂 0 样本让窗口老化，超过 1s 可回退存在 IO
 *  - 两者都可用时以串口为准；都不可用 → 无人
 *
 * 去抖规则（修复"模块多数帧报无目标、零星单帧报有人却一直锁死有人"的 bug）：
 *  - 无人 -> 有人：近 5 帧至少 3 帧为有人，且距上次确认 >= present_on_ms
 *  - 有人 -> 无人：连续 present_hold_ms（3s）无原始有人帧，
 *                  或满 16 帧滑窗内有人帧占比 < 30%
 * 只有滤波后状态真正跳变时才触发一次 on_presence 回调；
 * 上层以该回调时刻作为"有人/无人时长"从 0 计数的起点。
 * @param dev 设备句柄
 * @note 同一帧只采样一次（pres_last_eval_frame 去重）：帧路径 on_data_frame()
 *       已经采过样，update() 里的 10ms 轮询不会把同一帧重复压窗
 */
static void update_presence(ld2420_t *dev)
{
    uint32_t t = now_ms(dev);
    bool serial_fresh = dev->has_data && elapsed_ms(dev->last_data_ms, t) < LD2420_DATA_VALID_MS;
    bool raw;
    const char *source;
    if (cal_active(dev))
    {
        raw = false;
        source = "calibrating";
    }
    else if (serial_fresh)
    {
        /* 帧路径(on_data_frame)已采样; 同一帧的 10ms 轮询不可重复压窗 */
        if (dev->rx_frames == dev->pres_last_eval_frame)
            return;
        dev->pres_last_eval_frame = dev->rx_frames;
        raw = (dev->state != LD2420_STATE_NONE);
        source = "serial";
    }
    else if (dev->port->read_presence_io != NULL)
    {
        raw = dev->port->read_presence_io(dev->user_ctx) != 0;
        source = "GPIO fallback";
    }
    else
    {
        raw = false;
        source = "no data";
    }
    dev->present_raw = raw;
    presence_push(dev, raw, t);

    if (dev->present)
    {
        bool timed_out = elapsed_ms(dev->pres_last_pos_ms, t) >= dev->present_hold_ms;
        bool low_ratio = (dev->pres_count >= PRESENCE_MIN_SAMPLES &&
                          (uint32_t)dev->pres_ones * 100 <
                          (uint32_t)PRESENCE_KEEP_PCT * dev->pres_count);
        if (!timed_out && !low_ratio)
            return;
        LD2420_LOGI("[LD2420] presence 1 -> 0 (source: %s, reason: %s, ratio=%u%%)\n",
                    source, timed_out ? "timeout" : "low-ratio", (unsigned)dev->pres_ratio);
        dev->present = false;
        if (dev->on_presence)
            dev->on_presence(false, dev->user_ctx);
    }
    else
    {
        bool stable = elapsed_ms(dev->pres_change_ms, t) >= dev->present_on_ms;
        if (!stable || presence_recent_ones(dev, PRESENCE_ON_RECENT) < PRESENCE_ON_HITS)
            return;
        LD2420_LOGI("[LD2420] presence 0 -> 1 (source: %s, ratio=%u%%)\n",
                    source, (unsigned)dev->pres_ratio);
        dev->present = true;
        if (dev->on_presence)
            dev->on_presence(true, dev->user_ctx);
    }
    dev->pres_change_ms = t;
}

/* ==================== 底噪自动校准状态机 ====================
 *
 * 用途：测量环境底噪（风扇 / 窗帘等固定干扰源），把各门门限写进模块，
 *      使后续存在检测不受这些干扰影响。
 * 全非阻塞：每步在 ld2420_update() 中推进，校准期间独占命令槽。
 *
 * 流程：进配置模式 → 切能量模式 → 退出配置模式 →
 *      连续 N 秒采集各门峰值能量 →
 *      进配置模式 → 逐门写运动/静止门限（32 条命令）→ 退出配置模式
 */

/**
 * @brief 把校准状态机置为失败（等用户重新 cal_start）
 * @param dev 设备句柄
 * @note 已写入模块的门限保持新值，不会回滚；具体失败原因看上面最后一条 [CMD] 日志
 */
static void cal_fail(ld2420_t *dev)
{
    dev->cal_phase = CPH_FAIL;
    dev->cal_status = LD2420_CAL_FAIL;
    LD2420_LOGI("[CAL] FAIL at phase=%u (see [CMD] log above)\n", (unsigned)dev->cal_phase);
}

/**
 * @brief 门限值钳位到 16 位
 * @param v 计算出的门限值
 * @return v <= 0xFFFF 时原样返回，否则 0xFFFF（等效屏蔽该门）
 */
static uint32_t cal_clamp_thresh(uint32_t v)
{
    return (v > 0xFFFFU) ? 0xFFFFU : v;
}

/**
 * @brief 发出"当前门"的运动 + 静止两条门限（一条命令写完，共 16 条）
 * @param dev 设备句柄（读 cal_gate / cal_move_t[] / cal_still_t[]）
 * @return true = 命令已发起；false = 命令槽被占用（调用方按失败处理）
 * @note 运动寄存器 0x0010+gate、静止寄存器 0x0020+gate，两对一起写入；
 *       最后一条门限发完即把阶段切到 CPH_PRE_EXIT，等它的应答到了再发"退出配置模式"
 */
static bool cal_apply_next(ld2420_t *dev)
{
    uint8_t data[12];
    uint16_t regs[2] = {(uint16_t)(ABD_REG_MOVE_BASE + dev->cal_gate),
                        (uint16_t)(ABD_REG_STILL_BASE + dev->cal_gate)};
    uint32_t vals[2] = {dev->cal_move_t[dev->cal_gate], dev->cal_still_t[dev->cal_gate]};

    LD2420_LOGI("[CAL] write gate=%u move=0x%04x still=0x%04x\n",
                (unsigned)dev->cal_gate, (unsigned)vals[0], (unsigned)vals[1]);
    if (!start_cmd_raw(dev, CT_WRITE_ABD, CMD_WRITE_ABD, data, build_abd_data(data, regs, vals, 2)))
    {
        return false;
    }
    dev->cal_gate++;
    if (dev->cal_gate >= LD2420_GATE_NUM)
    {
        /* 已是最后一条门限写入：等它的应答到了再发"退出配置模式" */
        dev->cal_phase = CPH_PRE_EXIT;
    }
    return true;
}

/**
 * @brief 推进校准状态机（每次 update 调用一次，须在 cmd_tick 之后）
 * @param dev 设备句柄
 * @note 通过 cmd_status 观察上一条命令结果：BUSY = 继续等，
 *       OK = 推进下一阶段，其它（超时/被拒）= cal_fail()
 */
static void cal_tick(ld2420_t *dev)
{
    switch (dev->cal_phase)
    {
    case CPH_IDLE:
    case CPH_DONE:
    case CPH_FAIL:
        return;

    case CPH_ENTER_CFG:
    case CPH_SET_MODE:
    case CPH_EXIT_CFG1:
    case CPH_EXIT_CFG2:
        /* 本阶段命令结束：成功 → 推进下一阶段；失败 → 中止校准 */
        if (dev->cmd_status == LD2420_CMD_BUSY)
        {
            return;
        }
        if (dev->cmd_status != LD2420_CMD_OK)
        {
            cal_fail(dev);
            return;
        }
        switch (dev->cal_phase)
        {
        case CPH_ENTER_CFG:
        {
            /* 切能量模式：写系统参数 0x0000 = 0x0004 */
            uint8_t mode_data[6] = {
                (uint8_t)(SYS_PARAM_MODE & 0xFF), (uint8_t)(SYS_PARAM_MODE >> 8),
                (uint8_t)(LD2420_MODE_ENERGY & 0xFF), (uint8_t)((LD2420_MODE_ENERGY >> 8) & 0xFF), 0, 0};
            dev->cal_phase = CPH_SET_MODE;
            LD2420_LOGI("[CAL] enter cfg mode OK -> set energy mode\n");
            if (!start_cmd_raw(dev, CT_SET_MODE, CMD_WRITE_SYS_PARAM, mode_data, 6))
            {
                cal_fail(dev);
            }
            break;
        }
        case CPH_SET_MODE:
            dev->cal_phase = CPH_EXIT_CFG1;
            LD2420_LOGI("[CAL] energy mode OK -> exit cfg (collect starting)\n");
            if (!start_cmd_raw(dev, CT_EXIT_CONF, CMD_DISABLE_CONF, NULL, 0))
            {
                cal_fail(dev);
            }
            break;
        case CPH_EXIT_CFG1:
            /* 模块已恢复数据输出（能量模式），开始采集窗口 */
            for (int i = 0; i < LD2420_GATE_NUM; i++)
            {
                dev->cal_peak[i] = 0;
                dev->cal_avg[i] = 0;
                for (uint8_t k = 0; k < LD2420_CAL_WINDOW; k++)
                    dev->cal_window[i][k] = 0;
            }
            dev->cal_wpos = 0;
            dev->cal_wcount = 0;
            dev->cal_frames = 0;
            dev->cal_start_ms = now_ms(dev);
            dev->cal_phase = CPH_COLLECT;
            dev->cal_status = LD2420_CAL_COLLECT;
            LD2420_LOGI("[CAL] collect start: %u s (move=%u%% peak, still=%u%% peak)\n",
                        (unsigned)dev->cal_seconds, (unsigned)dev->cal_move_pct,
                        (unsigned)dev->cal_still_pct);
            break;
        case CPH_EXIT_CFG2:
            dev->cal_phase = CPH_DONE;
            dev->cal_status = LD2420_CAL_DONE;
            LD2420_LOGI("[CAL] DONE: 32 thresholds written (retained after power off), module now in energy mode\n");
            break;
        default:
            break;
        }
        return;

    case CPH_COLLECT:
        if (elapsed_ms(dev->cal_start_ms, now_ms(dev)) >= (uint32_t)dev->cal_seconds * 1000U)
        {
            /* 采集结束：按 ESPHome 系数计算各门门限，并以出厂表为下限，
             * 超 16 位钳位；避免安静环境远门门限被压得过低而误触发。 */
            for (int i = 0; i < LD2420_GATE_NUM; i++)
            {
                uint32_t move = cal_clamp_thresh(((uint64_t)dev->cal_peak[i] * dev->cal_move_pct) / 100U);
                uint32_t still = cal_clamp_thresh(((uint64_t)dev->cal_peak[i] * dev->cal_still_pct) / 100U);
                if (move < CAL_FACTORY_MOVE[i]) move = CAL_FACTORY_MOVE[i];
                if (still < CAL_FACTORY_STILL[i]) still = CAL_FACTORY_STILL[i];
                dev->cal_move_t[i] = move;
                dev->cal_still_t[i] = still;
            }
            dev->cal_gate = 0;
            dev->cal_kind = 0;
            dev->cal_phase = CPH_APPLY;
            dev->cal_status = LD2420_CAL_APPLY;
            LD2420_LOGI("[CAL] collect end: frames=%u gate avg/peak:", (unsigned)dev->cal_frames);
            for (int i = 0; i < LD2420_GATE_NUM; i++)
            {
                LD2420_LOGI(" %u/%u", (unsigned)dev->cal_avg[i], (unsigned)dev->cal_peak[i]);
            }
            LD2420_LOGI("\n");
            if (!cal_apply_next(dev))
            {
                cal_fail(dev);
            }
        }
        break;

    case CPH_APPLY:
        if (dev->cmd_status != LD2420_CMD_BUSY)
        {
            if (dev->cmd_status != LD2420_CMD_OK)
            {
                cal_fail(dev);
            }
            else if (!cal_apply_next(dev))
            {
                cal_fail(dev);
            }
        }
        break;

    case CPH_PRE_EXIT:
        /* 最后一条门限写入完成 → 发"退出配置模式" */
        if (dev->cmd_status != LD2420_CMD_BUSY)
        {
            if (dev->cmd_status != LD2420_CMD_OK)
            {
                cal_fail(dev);
            }
            else
            {
                dev->cal_phase = CPH_EXIT_CFG2;
                LD2420_LOGI("[CAL] 32 writes done -> exit cfg mode\n");
                if (!start_cmd_raw(dev, CT_EXIT_CONF, CMD_DISABLE_CONF, NULL, 0))
                {
                    cal_fail(dev);
                }
            }
        }
        break;

    default:
        break;
    }
}

/* ==================== 驱动主入口 ==================== */

/**
 * @brief 驱动主入口（拉模式，建议每 5~20ms 调用一次）
 * @param dev 设备句柄
 * @note 四步顺序固定：① 读空平台接收缓冲并逐字节解析（含装配命令应答）
 *       ② 推进命令状态机 ③ 推进底噪校准状态机 ④ 合成存在状态。
 *       回调都在本函数的调用上下文中触发，回调里不要再调用 ld2420_xxx()。
 */
void ld2420_update(ld2420_t *dev)
{
    /* ① 拉取串口数据：从平台接收缓冲区（ESP32 FreeRTOS ringbuf /
     *    STM32 lwrb 等）循环读出直到读空，逐字节喂给解析状态机 */
    uint8_t chunk[LD2420_RX_CHUNK];
    int n;
    do
    {
        n = dev->port->uart_read(chunk, (uint16_t)sizeof(chunk), dev->user_ctx);
        if (n <= 0)
        {
            break; /* 平台缓冲区已读空 */
        }
        for (int i = 0; i < n; i++)
        {
            rx_feed_byte(dev, chunk[i]);
        }
    } while (1);

    cmd_tick(dev);        /* ② 推进命令状态机 */
    cal_tick(dev);        /* ③ 推进底噪校准状态机 */
    update_presence(dev); /* ④ 合成存在状态 */
}

/**
 * @brief push 模式入口：喂入一批已收到的字节并推进状态机
 * @param dev  设备句柄
 * @param data 收到的字节
 * @param len  字节数
 * @note 适合"ISR/DMA 收数据 + 任务消费"的架构：数据来源换成参数，
 *       其余处理与 ld2420_update() 完全一致（同样推进命令/校准/存在状态）
 */
void ld2420_feed(ld2420_t *dev, const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
    {
        rx_feed_byte(dev, data[i]);
    }
    cmd_tick(dev);        /* ② 推进命令状态机 */
    cal_tick(dev);        /* ③ 推进底噪校准状态机 */
    update_presence(dev); /* ④ 合成存在状态 */
}

/* ==================== 数据查询 API ==================== */

/**
 * @brief 当前存在状态（去抖滤波后的结果）
 * @param dev 设备句柄
 * @return true = 有人；false = 无人
 * @note 由 update_presence() 合成，只有确认跳变时才会变化
 */
bool ld2420_present(const ld2420_t *dev)
{
    return dev->present;
}

/**
 * @brief 最近一帧的原始检测状态
 * @param dev 设备句柄
 * @return NONE / MOVE / STILL（单帧值，可能瞬时为 NONE，建议配合 ld2420_present 使用）
 */
ld2420_state_t ld2420_state(const ld2420_t *dev)
{
    return dev->state;
}

/**
 * @brief 最近一次"原始有人帧"的状态
 * @param dev 设备句柄
 * @return 最近一次 raw = true 帧的 MOVE / STILL
 * @note 供页面显示用，使界面状态与滤波后的 present 保持一致
 */
ld2420_state_t ld2420_last_active_state(const ld2420_t *dev)
{
    return dev->last_active_state;
}

/**
 * @brief 滑窗内原始"有人"帧占比
 * @param dev 设备句柄
 * @return 0..100（最近 LD2420_PRESENCE_WIN 帧中有人帧百分比，诊断抖动/误报用）
 */
uint8_t ld2420_presence_ratio(const ld2420_t *dev)
{
    return dev->pres_ratio;
}

/**
 * @brief 最近一帧的目标距离
 * @param dev 设备句柄
 * @return 距离（cm）；文本模式 OFF 行会把距离置 0
 */
uint16_t ld2420_distance_cm(const ld2420_t *dev)
{
    return dev->distance_cm;
}

/**
 * @brief 最近一次能量帧
 * @param dev 设备句柄
 * @return 能量帧指针；从未收到过数据帧时返回 NULL
 * @note 指针指向驱动内部缓存，下一次解析能量帧时内容会被覆盖
 */
const ld2420_energy_t *ld2420_energy(const ld2420_t *dev)
{
    return dev->has_data ? &dev->energy : NULL;
}

/**
 * @brief 距上一次收到数据帧的时长
 * @param dev 设备句柄
 * @return 毫秒数；从未收到过数据帧时返回 UINT32_MAX
 * @note 超过 LD2420_DATA_VALID_MS（1000ms）即视为串口数据中断，存在判定回退到 GPIO
 */
uint32_t ld2420_data_age_ms(const ld2420_t *dev)
{
    return dev->has_data ? elapsed_ms(dev->last_data_ms, now_ms(dev)) : UINT32_MAX;
}

/**
 * @brief 实时读模块存在输出 IO（不经滤波）
 * @param dev 设备句柄
 * @return true = 有人；false = 无人，或未配置 read_presence_io（此时直接返回 false）
 */
bool ld2420_gpio_present(const ld2420_t *dev)
{
    if (dev->port->read_presence_io == NULL)
    {
        return false;
    }
    return dev->port->read_presence_io(dev->user_ctx) != 0;
}

/**
 * @brief 固件版本字符串
 * @param dev 设备句柄
 * @return 字符串指针（未读过或读失败时为空串 ""）
 * @note 需先 ld2420_cmd_read_version() 且命令成功；长度上限 LD2420_FW_VER_MAX（15 字符）
 */
const char *ld2420_fw_version(const ld2420_t *dev)
{
    return dev->fw_version;
}

/* ==================== 配置命令 API（全部非阻塞） ==================== */

/**
 * @brief 上一条命令的执行结果
 * @param dev 设备句柄
 * @return IDLE / BUSY / OK / FAIL_TIMEOUT / FAIL_ERROR（结果保留到下一条命令发起）
 */
ld2420_cmd_status_t ld2420_cmd_status(const ld2420_t *dev)
{
    return dev->cmd_status;
}

/**
 * @brief 进入配置模式
 * @param dev 设备句柄
 * @return true = 命令已入队；false = 正在校准或已有命令在执行
 * @note 数据段是配置协议版本号 0x0002；协议要求连发两次（间隔 50ms），
 *       由 cmd_tick() 自动完成，超时 1000ms
 */
bool ld2420_cmd_enter_config(ld2420_t *dev)
{
    /* 数据 = 配置协议版本号（2），帧内实际连发两次 */
    uint8_t data[2] = {(uint8_t)(LD2420_PROTO_VER & 0xFF), (uint8_t)(LD2420_PROTO_VER >> 8)};
    return start_cmd(dev, CT_ENTER_CONF, CMD_ENABLE_CONF, data, 2);
}

/**
 * @brief 退出配置模式（模块恢复数据输出）
 * @param dev 设备句柄
 * @return true = 命令已入队；false = 正在校准或已有命令在执行
 */
bool ld2420_cmd_exit_config(ld2420_t *dev)
{
    return start_cmd(dev, CT_EXIT_CONF, CMD_DISABLE_CONF, NULL, 0);
}

/**
 * @brief 读取固件版本
 * @param dev 设备句柄
 * @return true = 命令已入队；false = 正在校准或已有命令在执行
 * @note 应答到达后结果写入内部缓冲，用 ld2420_fw_version() 取；命令码 0x0000
 */
bool ld2420_cmd_read_version(ld2420_t *dev)
{
    return start_cmd(dev, CT_READ_VERSION, CMD_READ_VERSION, NULL, 0);
}

/**
 * @brief 设置模块输出模式
 * @param dev  设备句柄
 * @param mode DEBUG(0x0000) / ENERGY(0x0004) / TEXT(0x0064)
 * @return true = 命令已入队；false = 正在校准或已有命令在执行
 * @note 需先进入配置模式；底层是写系统参数 0x0012，数据段 = 参数地址 0x0000 + 32 位模式值
 */
bool ld2420_cmd_set_mode(ld2420_t *dev, ld2420_mode_t mode)
{
    /* 写系统参数：参数地址 0x0000（系统模式）+ 32 位小端数值 */
    uint8_t data[6] = {
        (uint8_t)(SYS_PARAM_MODE & 0xFF), (uint8_t)(SYS_PARAM_MODE >> 8),
        (uint8_t)(mode & 0xFF), (uint8_t)((mode >> 8) & 0xFF), 0, 0};
    return start_cmd(dev, CT_SET_MODE, CMD_WRITE_SYS_PARAM, data, 6);
}

/**
 * @brief 设置检测范围与无人超时
 * @param dev       设备句柄
 * @param min_gate  起始门 0..15（每门 0.7m）
 * @param max_gate  结束门 0..15，必须 >= min_gate
 * @param timeout_s 无人后模块侧保持存在的秒数
 * @return true = 命令已入队；false = 门号越界 / 正在校准 / 已有命令在执行
 * @note 一条命令写三个全局 ABD 参数：0x0000 起始门、0x0001 结束门、0x0004 超时
 */
bool ld2420_cmd_set_roi(ld2420_t *dev, uint8_t min_gate, uint8_t max_gate, uint16_t timeout_s)
{
    if (max_gate >= LD2420_GATE_NUM || min_gate > max_gate)
    {
        return false; /* 参数越界 */
    }
    /* 一次帧写入三个全局 ABD 参数：起始门 / 结束门 / 超时 */
    uint8_t data[18];
    uint16_t regs[3] = {ABD_REG_ROI_MIN, ABD_REG_ROI_MAX, ABD_REG_TIMEOUT};
    uint32_t vals[3] = {min_gate, max_gate, timeout_s};
    return start_cmd(dev, CT_WRITE_ABD, CMD_WRITE_ABD, data, build_abd_data(data, regs, vals, 3));
}

/**
 * @brief 设置指定距离门的运动 / 静止阈值
 * @param dev         设备句柄
 * @param gate        门号 0..15
 * @param move_thresh 运动阈值（越大越不敏感；0xFFFF = 屏蔽该门运动检测）
 * @param still_thresh 静止阈值（越大越不敏感；0xFFFF = 屏蔽该门静止检测）
 * @return true = 命令已入队；false = 门号越界 / 正在校准 / 已有命令在执行
 * @note 一条命令写两对参数：0x0010+gate（运动）、0x0020+gate（静止）
 */
bool ld2420_cmd_set_gate_thresh(ld2420_t *dev, uint8_t gate, uint32_t move_thresh, uint32_t still_thresh)
{
    if (gate >= LD2420_GATE_NUM)
    {
        return false; /* 门号越界 */
    }
    /* 一次帧写入一个门的运动/静止两个阈值（门与门之间由命令间隔天然错开） */
    uint8_t data[12];
    uint16_t regs[2] = {(uint16_t)(ABD_REG_MOVE_BASE + gate), (uint16_t)(ABD_REG_STILL_BASE + gate)};
    uint32_t vals[2] = {move_thresh, still_thresh};
    return start_cmd(dev, CT_WRITE_ABD, CMD_WRITE_ABD, data, build_abd_data(data, regs, vals, 2));
}

/**
 * @brief 读一个 ABD 参数寄存器
 * @param dev 设备句柄
 * @param reg 寄存器地址（0x0000 起始门 / 0x0001 结束门 / 0x0004 超时 / 0x0010+i 门 i 运动 / 0x0020+i 门 i 静止）
 * @return true = 命令已入队；false = 正在校准或已有命令在执行
 * @note 单寄存器版本的简单包装，内部走批量读
 */
bool ld2420_cmd_read_abd(ld2420_t *dev, uint16_t reg)
{
    return ld2420_cmd_read_abd_multi(dev, &reg, 1, NULL);
}

/**
 * @brief 批量读 ABD 参数寄存器（一条命令读 1~16 个）
 * @param dev  设备句柄
 * @param regs 寄存器地址数组
 * @param n    个数，1..LD2420_ABD_MAX_REGS（16）
 * @param out  保留参数，未使用（传了也不会被写）
 * @return true = 命令已入队；false = 参数非法 / 正在校准 / 已有命令在执行
 * @note 非阻塞：结果要等应答，之后用 ld2420_cmd_result_count() /
 *       ld2420_cmd_result_at() 读取；发起时会把 cmd_result_count 清 0
 */
bool ld2420_cmd_read_abd_multi(ld2420_t *dev, const uint16_t *regs, uint8_t n, uint32_t *out)
{
    uint8_t data[LD2420_ABD_MAX_REGS * 2];
    if (dev == NULL || regs == NULL || n == 0 || n > LD2420_ABD_MAX_REGS)
        return false;
    for (uint8_t i = 0; i < n; i++)
    {
        data[i * 2] = (uint8_t)(regs[i] & 0xFF);
        data[i * 2 + 1] = (uint8_t)(regs[i] >> 8);
    }
    dev->cmd_result_count = 0;
    (void)out; /* 应答在后续 ld2420_update() 中异步到达，完成后用 ld2420_cmd_result_at() 读取 */
    return start_cmd(dev, CT_READ_ABD, CMD_READ_ABD, data, (uint16_t)(n * 2));
}

/**
 * @brief 写一个 ABD 参数寄存器
 * @param dev   设备句柄
 * @param reg   寄存器地址（0x0010+i 门 i 运动阈值 / 0x0020+i 门 i 静止阈值 等）
 * @param value 32 位数值（模块只保存低 16 位，超过 0xFFFF 需自行钳位）
 * @return true = 命令已入队；false = 正在校准或已有命令在执行
 */
bool ld2420_cmd_write_abd(ld2420_t *dev, uint16_t reg, uint32_t value)
{
    return ld2420_cmd_write_abd_multi(dev, &reg, &value, 1);
}

/**
 * @brief 批量写 ABD 参数寄存器（1~16 对一次写入）
 * @param dev  设备句柄
 * @param regs 寄存器地址数组
 * @param vals 数值数组
 * @param n    对数，1..LD2420_ABD_MAX_REGS（16）
 * @return true = 命令已入队；false = 参数非法 / 帧长度超出 cmd_frame / 正在校准或已有命令在执行
 */
bool ld2420_cmd_write_abd_multi(ld2420_t *dev, const uint16_t *regs, const uint32_t *vals, uint8_t n)
{
    uint8_t data[LD2420_ABD_MAX_REGS * 6];
    if (dev == NULL || regs == NULL || vals == NULL || n == 0 || n > LD2420_ABD_MAX_REGS)
        return false;
    uint16_t len = build_abd_data(data, regs, vals, n);
    if (len + 10 > sizeof(dev->cmd_frame))
        return false;
    return start_cmd(dev, CT_WRITE_ABD, CMD_WRITE_ABD, data, len);
}

/**
 * @brief 读普通寄存器（fw v1.6.1 实测为只读，写入口通常回错误码 0x0001）
 * @param dev 设备句柄
 * @param reg 寄存器地址（2 字节小端直接作为数据段）
 * @return true = 命令已入队；false = 正在校准或已有命令在执行
 * @note 结果（16 位）在应答后由 ld2420_cmd_result() 取；
 *       实际配置模块要走 ABD 参数（ld2420_cmd_write_abd）
 */
bool ld2420_cmd_read_reg(ld2420_t *dev, uint16_t reg)
{
    uint8_t data[2] = {(uint8_t)(reg & 0xFF), (uint8_t)(reg >> 8)};
    return start_cmd(dev, CT_READ_REG, CMD_READ_REGISTER, data, 2);
}

/**
 * @brief 读命令的结果值
 * @param dev 设备句柄
 * @return 读 ABD 时为第一个 32 位结果，读寄存器时为 16 位结果；未收到应答前为上一次的值
 */
uint32_t ld2420_cmd_result(const ld2420_t *dev)
{
    return dev->cmd_result;
}

/**
 * @brief 上一次批量读 ABD 得到的结果个数
 * @param dev 设备句柄
 * @return 结果个数（0 = 还没有结果或读失败）
 */
uint8_t ld2420_cmd_result_count(const ld2420_t *dev)
{
    return dev->cmd_result_count;
}

/**
 * @brief 批量读 ABD 的第 idx 个结果
 * @param dev 设备句柄
 * @param idx 下标 0..LD2420_ABD_MAX_REGS-1
 * @return 结果值；idx 越界返回 0（不校验是否真的读到过该下标）
 */
uint32_t ld2420_cmd_result_at(const ld2420_t *dev, uint8_t idx)
{
    if (idx >= LD2420_ABD_MAX_REGS)
        return 0;
    return dev->cmd_results[idx];
}

/**
 * @brief 配置存在状态去抖参数（并把滑窗清空重新起算）
 * @param dev     设备句柄（NULL 直接返回）
 * @param on_ms   0->1 最短稳定时间（默认 300ms）
 * @param hold_ms 1->0 连续无原始有人帧的确认时长（默认 3000ms）
 * @note 清空 pres_hist 并把"最近有人/最近跳变"时间戳重置为当前时刻，
 *       所以修改参数后需要重新积累满 hold_ms 才可能判无人
 */
void ld2420_set_presence_filter(ld2420_t *dev, uint32_t on_ms, uint32_t hold_ms)
{
    if (dev == NULL)
        return;
    dev->present_on_ms = on_ms;
    dev->present_hold_ms = hold_ms;
    memset(dev->pres_hist, 0, sizeof(dev->pres_hist));
    dev->pres_pos = 0;
    dev->pres_count = 0;
    dev->pres_ones = 0;
    dev->pres_ratio = 0;
    dev->pres_last_pos_ms = now_ms(dev);
    dev->pres_change_ms = dev->pres_last_pos_ms;
    dev->pres_last_eval_frame = dev->rx_frames;
}

/**
 * @brief 重启模块
 * @param dev 设备句柄
 * @return true = 命令已入队；false = 正在校准或已有命令在执行
 * @note 重启命令（0x0068）设计上无应答：发出后等 500ms 直接判成功，模块会重新启动
 */
bool ld2420_cmd_restart(ld2420_t *dev)
{
    return start_cmd(dev, CT_RESTART, CMD_RESTART, NULL, 0);
}

/* ==================== 底噪自动校准 API ==================== */

/**
 * @brief 启动底噪自动校准（默认系数 250%/225%）
 * @param dev     设备句柄
 * @param seconds 采集时长（秒，>= 5；建议 30）
 * @return true = 已启动；false = 参数错误 / 已在校准 / 有命令在执行
 * @note 等价的 ld2420_cal_start_ex(dev, seconds, CAL_MOVE_PCT_DEFAULT, CAL_STILL_PCT_DEFAULT)
 */
bool ld2420_cal_start(ld2420_t *dev, uint8_t seconds)
{
    return ld2420_cal_start_ex(dev, seconds, CAL_MOVE_PCT_DEFAULT, CAL_STILL_PCT_DEFAULT);
}

/**
 * @brief 自定义门限系数启动底噪校准
 * @param dev       设备句柄
 * @param seconds   采集时长（秒，< 5 直接拒绝）
 * @param move_pct  运动门限系数（百分比，取值 100~1000，越界回落到 250）
 * @param still_pct 静止门限系数（百分比，取值 100~1000，越界回落到 225）
 * @return true = 已启动；false = 参数错误 / 已在校准 / 有命令在执行（BUSY）
 * @note 非阻塞：立即发起"进入配置模式"命令，后续阶段由 cal_tick() 推进；
 *       采集窗口内应无人，干扰源（风扇/窗帘）保持运行
 */
bool ld2420_cal_start_ex(ld2420_t *dev, uint8_t seconds, uint16_t move_pct, uint16_t still_pct)
{
    if (dev == NULL || seconds < 5)
    {
        if (dev != NULL)
        {
            LD2420_LOGI("[CAL] start rejected: seconds=%u (need 5..255)\n", (unsigned)seconds);
        }
        return false;
    }
    if (cal_active(dev))
    {
        LD2420_LOGI("[CAL] start rejected: already calibrating (status=%u)\n", (unsigned)dev->cal_status);
        return false; /* 已在校准 */
    }
    if (dev->cmd_status == LD2420_CMD_BUSY)
    {
        LD2420_LOGI("[CAL] start rejected: command busy\n");
        return false; /* 等进行中的命令结束 */
    }
    dev->cal_seconds = seconds;
    dev->cal_move_pct = (move_pct >= 100 && move_pct <= 1000) ? move_pct : CAL_MOVE_PCT_DEFAULT;
    dev->cal_still_pct = (still_pct >= 100 && still_pct <= 1000) ? still_pct : CAL_STILL_PCT_DEFAULT;
    dev->cal_phase = CPH_ENTER_CFG;
    dev->cal_status = LD2420_CAL_CONFIG;
    LD2420_LOGI("[CAL] start: collect %u s (keep area empty, keep interference running)\n", (unsigned)seconds);
    {
        uint8_t data[2] = {(uint8_t)(LD2420_PROTO_VER & 0xFF), (uint8_t)(LD2420_PROTO_VER >> 8)};
        if (!start_cmd_raw(dev, CT_ENTER_CONF, CMD_ENABLE_CONF, data, 2))
        {
            cal_fail(dev);
            return false;
        }
    }
    return true;
}

/**
 * @brief 校准状态查询
 * @param dev 设备句柄
 * @return 当前校准状态（IDLE / CONFIG / COLLECT / APPLY / DONE / FAIL）
 */
ld2420_cal_status_t ld2420_cal_status(const ld2420_t *dev)
{
    return dev->cal_status;
}

/**
 * @brief 中止校准
 * @param dev 设备句柄（NULL 直接返回）
 * @note 只把阶段置回 IDLE，进行中的那条命令会自然结束（不会取消已发出的帧），
 *       因此中止后立刻发新命令可能仍然返回 false，等 cmd_status 不再是 BUSY 再试
 */
void ld2420_cal_abort(ld2420_t *dev)
{
    if (dev == NULL)
    {
        return;
    }
    LD2420_LOGI("[CAL] abort (was status=%u)\n", (unsigned)dev->cal_status);
    dev->cal_phase = CPH_IDLE;
    dev->cal_status = LD2420_CAL_IDLE;
}

/**
 * @brief 采集窗口内第 gate 门的峰值能量
 * @param dev  设备句柄（未做 NULL 检查，调用方保证非空）
 * @param gate 门号 0..15
 * @return 峰值能量；门号越界返回 0（DONE/FAIL 后仍可查）
 */
uint16_t ld2420_cal_gate_peak(const ld2420_t *dev, uint8_t gate)
{
    if (gate >= LD2420_GATE_NUM)
    {
        return 0;
    }
    return dev->cal_peak[gate];
}

/**
 * @brief 最近 64 帧滑窗内第 gate 门的平均能量（底噪参考）
 * @param dev  设备句柄
 * @param gate 门号 0..15
 * @return 平均能量；dev 为空或门号越界返回 0
 */
uint16_t ld2420_cal_gate_avg(const ld2420_t *dev, uint8_t gate)
{
    if (dev == NULL || gate >= LD2420_GATE_NUM)
        return 0;
    return dev->cal_avg[gate];
}

/**
 * @brief 校准算出的第 gate 门运动门限
 * @param dev  设备句柄（未做 NULL 检查，调用方保证非空）
 * @param gate 门号 0..15
 * @return 门限值（= 峰值 × cal_move_pct / 100，钳位到 0xFFFF）；门号越界返回 0
 */
uint32_t ld2420_cal_gate_move_thresh(const ld2420_t *dev, uint8_t gate)
{
    if (gate >= LD2420_GATE_NUM)
    {
        return 0;
    }
    return dev->cal_move_t[gate];
}

/**
 * @brief 校准算出的第 gate 门静止门限
 * @param dev  设备句柄（未做 NULL 检查，调用方保证非空）
 * @param gate 门号 0..15
 * @return 门限值（= 峰值 × cal_still_pct / 100，钳位到 0xFFFF）；门号越界返回 0
 */
uint32_t ld2420_cal_gate_still_thresh(const ld2420_t *dev, uint8_t gate)
{
    if (gate >= LD2420_GATE_NUM)
    {
        return 0;
    }
    return dev->cal_still_t[gate];
}
