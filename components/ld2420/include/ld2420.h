/**
 * @file    ld2420.h
 * @brief   HLK-LD2420 24GHz 人体存在雷达传感器 —— 通用非阻塞驱动（底层解耦，易移植）
 *
 * 设计要点：
 *  1. 底层解耦：驱动本身不依赖任何硬件平台、RTOS 或外设库。
 *     使用者只需实现 ld2420_port_t 中的 4 个简单接口
 *     （串口写 / 串口非阻塞读 / 系统时间 / 存在检测 IO）。
 *     调试日志：把 fputc 重定向到调试串口即可（或覆盖 LD2420_LOGI 宏，见文件尾）。
 *  2. 接收缓冲归平台：串口接收 FIFO 由平台侧管理
 *     （ESP32 用自带的 FreeRTOS ringbuf / UART 驱动队列，
 *     STM32 可移植 lwrb 等环形缓冲），驱动只从 uart_read()
 *     接口里把字节读出来逐字节解析，内部不留接收缓冲、无窥读。
 *  3. 全非阻塞：使用者只需周期性调用 ld2420_update()（建议 5~20ms），
 *     数据帧解析、配置命令收发、应答等待、超时处理均由驱动内部状态机完成，
 *     全程无 delay、无阻塞等待。
 *  3. 支持模块全部 3 种输出模式：简单文本 / 能量 / 调试。
 *  4. 支持全部常用配置命令：进/出配置模式、读版本、设模式、设检测门、
 *     设门限阈值、读参数、重启等。
 *  5. 支持模块专用存在输出引脚（GPIO）检测，可与串口数据融合仲裁。
 *
 * 协议依据（两者均经真实硬件验证）：
 *  - ESPHome 官方 ld2420 组件（esphome/components/ld2420）
 *  - LD2420GeoGab（gsieben/LD2420GeoGab，fw v1.6.1 实测）
 *
 * 典型移植步骤（以 ESP32 为例）：
 *  ① 打开串口：115200-8-N-1（固件 < v1.5.3 的老模块为 256000）
 *  ② 实现 ld2420_port_t 的 4 个接口
 *  ③ ld2420_init() 初始化，然后在主循环或任务里周期调用 ld2420_update()
 *
 * 接线（新固件 ≥ v1.5.3，市面常见）：
 *  LD2420 3V3 → 3.3V（必须 3.3V 供电，接 5V 会烧！）
 *  LD2420 GND → GND
 *  LD2420 OT1 → MCU 串口 RXD（串口数据输出）
 *  LD2420 RX  → MCU 串口 TXD
 *  LD2420 OT2 → MCU GPIO（存在输出，低电平有效/高电平有效以模块为准）
 *  老固件 < v1.5.3：串口数据在 OT2，存在输出在 OT1。
 */
#ifndef LD2420_H
#define LD2420_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* 传感器常量 */
#define LD2420_GATE_NUM 16      /* 距离门数量，每门 0.7m，最远约 11.2m */
#define LD2420_DOPPLER_NUM 20   /* 调试模式的多普勒周期数 */
#define LD2420_CAL_WINDOW 64    /* 底噪滑窗样本数（ESPHome 官方：64 帧 ≈ 6.4s） */
#define LD2420_ABD_MAX_REGS 16  /* 单帧批量读/写 ABD 寄存器上限 */
#define LD2420_PRESENCE_WIN 32  /* 存在判定滑窗帧数（能量模式 10Hz ≈ 3.2s） */

    /* ==================== 端口层接口（使用者必须实现的部分） ==================== */

    typedef struct ld2420_port_s
    {
        /**
         * @brief 串口写
         * @param[in] data  待写数据
         * @param[in] len   数据长度
         * @param[in] ctx   用户上下文（ld2420_config_t.user_ctx，原样回传）
         * @return 实际写入的字节数（失败返回 0）
         */
        int (*uart_write)(const uint8_t *data, uint16_t len, void *ctx);

        /**
         * @brief 串口非阻塞读（必须立即返回，不得阻塞！）
         * @param[in]  buf      接收缓冲区
         * @param[in]  max_len  最多读取的字节数
         * @param[in]  ctx      用户上下文
         * @return 实际读到的字节数，0 = 暂无数据
         * @note  驱动会循环调用本接口直到返回 0（把平台缓冲读空）；
         *        实现方只需从自己的接收 FIFO（ringbuf / lwrb 等）里
         *        取出已有字节返回即可
         */
        int (*uart_read)(uint8_t *buf, uint16_t max_len, void *ctx);

        /**
         * @brief 获取当前系统时间（毫秒）
         * @note  32 位溢出回绕无影响，驱动内部用无符号减法计算时间差
         */
        uint32_t (*now_ms)(void *ctx);

        /**
         * @brief 读取模块存在输出 GPIO（可选，可传 NULL）
         * @return 1 = 有人，0 = 无人
         * @note  串口数据正常时以串口为准；
         *        串口数据中断（超过 1 秒无数据帧）时，存在状态回退到本 IO 的电平
         */
        int (*read_presence_io)(void *ctx);
    } ld2420_port_t;

    /* ==================== 数据类型 ==================== */

    /** @brief 检测状态（三种输出模式通用） */
    typedef enum
    {
        LD2420_STATE_NONE = 0,  /* 无目标 */
        LD2420_STATE_MOVE = 1,  /* 运动目标 */
        LD2420_STATE_STILL = 2, /* 静止目标（人体存在，微动） */
    } ld2420_state_t;

    /** @brief 模块输出模式（可写入配置） */
    typedef enum
    {
        LD2420_MODE_DEBUG = 0x0000,  /* 调试模式：20 多普勒 × 16 门原始数据（1288 字节/帧） */
        LD2420_MODE_ENERGY = 0x0004, /* 能量模式：16 门能量值 + 目标距离（45 字节/帧，约 10 帧/秒） */
        LD2420_MODE_TEXT = 0x0064,   /* 简单文本模式：ON / OFF / Range XXXX（ASCII，状态变化时输出） */
    } ld2420_mode_t;

    /** @brief 能量模式数据帧内容 */
    typedef struct
    {
        ld2420_state_t state;             /* 检测状态 */
        uint16_t distance_cm;             /* 目标距离（cm） */
        uint16_t energy[LD2420_GATE_NUM]; /* 16 个距离门的能量值（门号 0 最近，每门 0.7m） */
    } ld2420_energy_t;

    /** @brief 模块完整门限配置（ROI + 16 门运动/静止阈值），用于备份/撤销/恢复出厂 */
    typedef struct
    {
        uint8_t min_gate;                  /* 检测起始门 0..15 */
        uint8_t max_gate;                  /* 检测结束门 0..15 */
        uint16_t timeout_s;                /* 模块侧无人保持秒数 */
        uint32_t move_th[LD2420_GATE_NUM]; /* 各门运动阈值（越大越不敏感） */
        uint32_t still_th[LD2420_GATE_NUM];/* 各门静止阈值 */
        bool valid;                        /* 是否已成功从模块读出 */
    } ld2420_cfg_t;

    /** @brief 调试模式数据帧内容（数据较大，驱动不缓存，仅在回调中有效） */
    typedef struct
    {
        uint32_t energy[LD2420_DOPPLER_NUM][LD2420_GATE_NUM]; /* [多普勒周期][距离门] 原始能量 */
    } ld2420_debug_t;

    /** @brief 简单文本模式数据帧内容 */
    typedef struct
    {
        ld2420_state_t state; /* NONE(OFF) / MOVE(Range) / STILL(ON) */
        uint16_t distance_cm; /* 目标距离（cm），仅 state == LD2420_STATE_MOVE 时有效 */
    } ld2420_text_t;

    /** @brief 命令执行状态 */
    typedef enum
    {
        LD2420_CMD_IDLE = 0,     /* 无命令进行中（初始状态） */
        LD2420_CMD_BUSY,         /* 命令进行中 */
        LD2420_CMD_OK,           /* 上一条命令执行成功（保持到下一条命令发起） */
        LD2420_CMD_FAIL_TIMEOUT, /* 上一条命令超时（未收到应答） */
        LD2420_CMD_FAIL_ERROR,   /* 上一条命令被模块拒绝（应答错误码非 0） */
    } ld2420_cmd_status_t;

    /** @brief 底噪校准状态（见 ld2420_cal_start） */
    typedef enum
    {
        LD2420_CAL_IDLE = 0, /* 未在校准 */
        LD2420_CAL_CONFIG,   /* 切换输出模式等配置中（数秒） */
        LD2420_CAL_COLLECT,  /* 正在采集底噪（时长 = 启动时的秒数） */
        LD2420_CAL_APPLY,    /* 正在把门限写入模块（约 5~10 秒，掉电保持） */
        LD2420_CAL_DONE,     /* 校准完成 */
        LD2420_CAL_FAIL,     /* 校准失败（命令超时/被拒；已写门限的门保持新值） */
    } ld2420_cal_status_t;

    /* ==================== 配置与回调 ==================== */

    typedef struct
    {
        const ld2420_port_t *port; /* 端口层（必填，前 3 个接口必须提供） */
        void *user_ctx;            /* 用户上下文，原样透传给端口层接口与所有回调 */

        /* 以下回调均可选（不用则传 NULL），最后一个参数均为 user_ctx */
        void (*on_energy)(const ld2420_energy_t *data, void *ctx);  /* 能量帧回调 */
        void (*on_debug)(const ld2420_debug_t *data, void *ctx);    /* 调试帧回调（指针仅在回调内有效） */
        void (*on_text)(const ld2420_text_t *data, void *ctx);      /* 文本帧回调 */
        void (*on_presence)(bool present, void *ctx);               /* 存在状态变化回调 */
        void (*on_cmd_done)(ld2420_cmd_status_t status, void *ctx); /* 配置命令完成回调 */
    } ld2420_config_t;

    /* ==================== 设备句柄 ====================
     * 结构体定义对外可见，方便像 lwrb 一样静态声明存储：
     *   static ld2420_t dev;  ld2420_init(&dev, &cfg);
     * 注意：以下内部类型与结构体字段均为驱动内部使用，
     *       使用者只应调用 ld2420_xxx() 接口，不要直接读写字段 */

    /* 内部命令种类（命令状态机用） */
    typedef enum
    {
        CT_NONE = 0,     /* 无命令 */
        CT_ENTER_CONF,   /* 进入配置模式（两次发送） */
        CT_EXIT_CONF,    /* 退出配置模式 */
        CT_READ_VERSION, /* 读固件版本 */
        CT_SET_MODE,     /* 写系统参数（输出模式） */
        CT_WRITE_ABD,    /* 写 ABD 参数 */
        CT_READ_ABD,     /* 读 ABD 参数 */
        CT_READ_REG,     /* 读寄存器 */
        CT_RESTART,      /* 重启（无应答） */
    } cmd_type_t;

    /* 字节级解析状态 */
    typedef enum
    {
        RX_SYNC = 0, /* 等待帧头 */
        RX_ENERGY,   /* 接收能量帧 */
        RX_DEBUG,    /* 接收调试帧 */
        RX_ACK,      /* 接收命令应答帧 */
        RX_TEXT,     /* 接收文本行 */
    } rx_state_t;

    /* 底噪校准状态机阶段（内部使用） */
    typedef enum
    {
        CPH_IDLE = 0,  /* 未在校准 */
        CPH_ENTER_CFG, /* 等"进入配置模式"应答 */
        CPH_SET_MODE,  /* 等"切能量模式"应答 */
        CPH_EXIT_CFG1, /* 等第一次"退出配置模式"应答 */
        CPH_COLLECT,   /* 底噪采集窗口 */
        CPH_APPLY,     /* 逐门写门限（32 条命令） */
        CPH_PRE_EXIT,  /* 等最后一条门限写入的应答 */
        CPH_EXIT_CFG2, /* 等第二次"退出配置模式"应答 */
        CPH_DONE,      /* 完成 */
        CPH_FAIL,      /* 失败 */
    } cph_t;

    struct ld2420
    {
        /* ---- 配置（来自 ld2420_config_t） ---- */
        const ld2420_port_t *port;
        void *user_ctx;
        void (*on_energy)(const ld2420_energy_t *, void *);
        void (*on_debug)(const ld2420_debug_t *, void *);
        void (*on_text)(const ld2420_text_t *, void *);
        void (*on_presence)(bool, void *);
        void (*on_cmd_done)(ld2420_cmd_status_t, void *);

        /* ---- 字节级解析状态机 ---- */
        rx_state_t rx_state;       /* 当前解析状态 */
        uint16_t rx_pos;           /* 当前帧内字节位置 */
        uint8_t rx_match;          /* 载荷中新帧头匹配进度（0~3，损坏帧自动重同步用） */
        uint16_t rx_ack_total;     /* 应答帧预期总长（RX_ACK 状态下有效，0 = 未确定） */
        uint8_t rx_frame[96];      /* 小帧暂存（能量帧 45 / 批量 ABD 应答最长 76 / 文本行） */
        ld2420_debug_t debug_data; /* 调试帧数据（接收期间兼作暂存区） */

        /* ---- 最近数据 ---- */
        uint32_t last_data_ms;  /* 最近数据帧时间（0 = 从未收到） */
        bool has_data;          /* 是否收到过数据帧 */
        ld2420_state_t state;   /* 最近检测状态 */
        uint16_t distance_cm;   /* 最近目标距离 */
        ld2420_energy_t energy; /* 最近能量帧缓存 */

        /* ---- 存在状态合成（滑窗占比去抖，抑制零星单帧误报锁死有人） ---- */
        bool present;                  /* 当前对外输出的存在状态（仅在确认跳变时变化） */
        bool present_raw;              /* 最近一次原始判定 */
        uint8_t pres_hist[LD2420_PRESENCE_WIN]; /* 最近 N 帧原始有人判定(0/1)环形缓冲 */
        uint8_t pres_pos;              /* 环形缓冲写指针 */
        uint8_t pres_count;            /* 已填帧数(<=LD2420_PRESENCE_WIN) */
        uint8_t pres_ones;             /* 窗口内有人帧总数 */
        uint8_t pres_ratio;            /* 窗口内有人帧占比 0..100(诊断用) */
        uint32_t pres_last_pos_ms;     /* 最近一次原始有人帧时间 */
        uint32_t pres_change_ms;       /* 最近一次确认跳变时间 */
        uint32_t pres_last_eval_frame; /* 已采样的帧序号，防止同帧被重复计入滑窗 */
        uint32_t present_on_ms;        /* 0->1 最短稳定时间（默认 300ms） */
        uint32_t present_hold_ms;      /* 1->0 连续无人的确认时长（默认 3000ms） */
        ld2420_state_t last_active_state; /* 最近一次原始有人帧的状态(MOVE/STILL) */

        /* ---- 命令状态机（单命令槽） ---- */
        cmd_type_t cmd_type;
        ld2420_cmd_status_t cmd_status;
        bool cmd_got_ack;          /* 是否收到应答帧 */
        uint16_t cmd_ack_error;    /* 应答中的错误码 */
        uint8_t cmd_step;          /* 子步骤（enter_config：0 未发 / 1 已发一次 / 2 已发两次） */
        uint32_t cmd_start_ms;     /* 命令发起时间 */
        uint32_t cmd_last_send_ms; /* 最近一次发送时间 */
        uint16_t cmd_code;         /* 命令码（应答匹配用） */
        uint8_t cmd_frame[112];    /* 预构建的命令帧（16 寄存器批量写 = 108 字节） */
        uint16_t cmd_frame_len;
        uint32_t cmd_result;                           /* 读命令首个结果值 */
        uint32_t cmd_results[LD2420_ABD_MAX_REGS];     /* 批量读 ABD 的结果数组 */
        uint8_t cmd_result_count;                      /* 本次应答解析出的结果个数 */

        /* ---- 固件版本 ---- */
        char fw_version[16];

        /* ---- 底噪自动校准（ld2420_cal_start 使用） ---- */
        cph_t cal_phase;                       /* 校准状态机阶段 */
        ld2420_cal_status_t cal_status;        /* 校准状态（对外查询） */
        uint8_t cal_gate;                      /* 当前写门限的门号 */
        uint8_t cal_kind;                      /* 0 = 运动门限 / 1 = 静止门限 */
        uint8_t cal_seconds;                   /* 采集时长（秒） */
        uint32_t cal_start_ms;                 /* 采集窗口起点时间 */
        uint32_t cal_frames;                   /* 采集到的能量帧数 */
        uint16_t cal_peak[LD2420_GATE_NUM];    /* 各门峰值能量（滑窗峰值的累计最大） */
        uint16_t cal_avg[LD2420_GATE_NUM];     /* 最近滑窗各门平均能量（底噪参考） */
        uint16_t cal_window[LD2420_GATE_NUM][LD2420_CAL_WINDOW]; /* 64 帧滑窗原始能量 */
        uint8_t cal_wpos;                      /* 滑窗写指针 */
        uint8_t cal_wcount;                    /* 滑窗已填样本数（<=64） */
        uint16_t cal_move_pct;                 /* 运动门限系数（百分比：250 = 2.5×peak） */
        uint16_t cal_still_pct;                /* 静止门限系数（百分比：225 = 2.25×peak） */
        uint32_t cal_move_t[LD2420_GATE_NUM];  /* 计算出的运动门限 */
        uint32_t cal_still_t[LD2420_GATE_NUM]; /* 计算出的静止门限 */

        /* ---- 统计（调试日志用） ---- */
        uint32_t rx_frames; /* 已收到的数据帧计数（心跳日志用） */
    };

    typedef struct ld2420 ld2420_t;

    /* ==================== API ==================== */

    /**
     * @brief 初始化驱动（静态内存，无堆分配）
     * @param[in] dev 使用者提供的设备存储，声明 `ld2420_t dev;` 即可（约 1.7KB）
     * @param[in] cfg 配置
     * @return 0 成功，-1 参数错误
     */
    int ld2420_init(ld2420_t *dev, const ld2420_config_t *cfg);

    /**
     * @brief 周期性调用 —— 驱动主入口（拉模式，建议周期 5~20ms）
     * @details 在主循环或独立任务中调用。内部依次完成：
     *          ① 拉取串口数据 ② 解析数据帧 / 命令应答
     *          ③ 推进命令状态机 ④ 合成存在状态并触发回调
     * @note    各回调在 ld2420_update() 的调用上下文中触发，
     *          不要在回调里再次调用本函数或其他 ld2420_xxx 函数
     */
    void ld2420_update(ld2420_t *dev);

    /**
     * @brief push 模式入口：喂入一批已收到的字节并推进状态机
     * @details 平台用中断/DMA 收到数据后直接调用（如 ESP-IDF 移植层：
     *          UHCI DMA → ringbuf → 任务取出后喂入），
     *          内部完成：逐字节解析 + 命令/校准状态机推进 + 存在状态合成，
     *          效果等价于 ld2420_update()（只是数据来源是参数而非 uart_read 回调）。
     * @param[in] data  已接收的字节
     * @param[in] len   字节数
     * @note    回调触发上下文与 ld2420_update() 相同；不要在回调里再调用本函数
     */
    void ld2420_feed(ld2420_t *dev, const uint8_t *data, uint16_t len);

    /* ---------- 数据查询（轮询式，可与回调搭配使用） ---------- */

    /** @brief 当前存在状态（串口数据 + 存在 IO 合成仲裁的结果） */
    bool ld2420_present(const ld2420_t *dev);

    /** @brief 最近一次检测状态（单帧原始值，可能瞬时为 NONE） */
    ld2420_state_t ld2420_state(const ld2420_t *dev);

    /** @brief 最近一次原始有人帧的状态（MOVE/STILL），用于与滤波后的 present 保持一致显示 */
    ld2420_state_t ld2420_last_active_state(const ld2420_t *dev);

    /** @brief 最近 LD2420_PRESENCE_WIN 帧内原始有人帧占比 0..100（用于诊断抖动/误报） */
    uint8_t ld2420_presence_ratio(const ld2420_t *dev);

    /** @brief 最近一次目标距离（cm） */
    uint16_t ld2420_distance_cm(const ld2420_t *dev);

    /** @brief 最近一次能量帧（仅能量模式下有效；从未收到过能量帧时返回 NULL） */
    const ld2420_energy_t *ld2420_energy(const ld2420_t *dev);

    /** @brief 距上一次收到数据帧的毫秒数（从未收到过返回 UINT32_MAX） */
    uint32_t ld2420_data_age_ms(const ld2420_t *dev);

    /** @brief 实时读取存在 GPIO（未配置该 IO 时返回 false） */
    bool ld2420_gpio_present(const ld2420_t *dev);

    /** @brief 固件版本字符串（需先执行 ld2420_cmd_read_version 且成功后有效） */
    const char *ld2420_fw_version(const ld2420_t *dev);

    /* ---------- 配置命令（全部非阻塞：调用后由 ld2420_update() 推进） ---------- */
    /* 注意：同一时间只能有一条命令在执行，有命令未结束时发起新命令会返回 false */

    /** @brief 命令状态查询 */
    ld2420_cmd_status_t ld2420_cmd_status(const ld2420_t *dev);

    /** @brief 进入配置模式（内部按协议要求自动连发两次） */
    bool ld2420_cmd_enter_config(ld2420_t *dev);

    /** @brief 退出配置模式，模块恢复数据输出 */
    bool ld2420_cmd_exit_config(ld2420_t *dev);

    /** @brief 读取固件版本，成功后用 ld2420_fw_version() 获取 */
    bool ld2420_cmd_read_version(ld2420_t *dev);

    /** @brief 设置输出模式（需先处于配置模式） */
    bool ld2420_cmd_set_mode(ld2420_t *dev, ld2420_mode_t mode);

    /**
     * @brief 设置检测范围与超时（需先处于配置模式）
     * @param[in] min_gate  起始距离门号（0~15，每门 0.7m）
     * @param[in] max_gate  结束距离门号（0~15，须 >= min_gate）
     * @param[in] timeout_s 无人后保持存在的秒数
     */
    bool ld2420_cmd_set_roi(ld2420_t *dev, uint8_t min_gate, uint8_t max_gate, uint16_t timeout_s);

    /**
     * @brief 设置指定距离门的触发阈值（需先处于配置模式）
     * @param[in] gate         门号（0~15）
     * @param[in] move_thresh  运动阈值（能量值，越大越不敏感；0xFFFF = 禁用该门运动检测）
     * @param[in] still_thresh 静止阈值（能量值，越大越不敏感；0xFFFF = 禁用该门静止检测）
     */
    bool ld2420_cmd_set_gate_thresh(ld2420_t *dev, uint8_t gate, uint32_t move_thresh, uint32_t still_thresh);

    /** @brief 读 ABD 参数寄存器（需先处于配置模式），成功后用 ld2420_cmd_result() 获取值
     *  常用地址：0x0000 起始门 / 0x0001 结束门 / 0x0004 超时秒数 /
     *  0x0010+i 门 i 运动阈值 / 0x0020+i 门 i 静止阈值（i = 0~15） */
    bool ld2420_cmd_read_abd(ld2420_t *dev, uint16_t reg);

    /** @brief 写 ABD 参数寄存器（需先处于配置模式） */
    bool ld2420_cmd_write_abd(ld2420_t *dev, uint16_t reg, uint32_t value);

    /**
     * @brief 读寄存器（需先处于配置模式），成功后用 ld2420_cmd_result() 获取值
     * @note  经实测（fw v1.6.1）寄存器为只读，写命令通常返回错误码 0x0001；
     *        实际配置路径是 ABD 参数（ld2420_cmd_write_abd）
     */
    bool ld2420_cmd_read_reg(ld2420_t *dev, uint16_t reg);

    /**
     * @brief 批量读 ABD 参数寄存器（需先处于配置模式，ESPHome 风格）
     * @param[in]  regs   寄存器地址数组（1~16 个，一条命令全部读出）
     * @param[in]  n      寄存器个数
     * @param[out] out    保留参数（未使用；命令完成后用 ld2420_cmd_result_at() 读取）
     */
    bool ld2420_cmd_read_abd_multi(ld2420_t *dev, const uint16_t *regs, uint8_t n, uint32_t *out);

    /** @brief 批量写 ABD 参数寄存器（需先处于配置模式，1~16 对一次写入） */
    bool ld2420_cmd_write_abd_multi(ld2420_t *dev, const uint16_t *regs, const uint32_t *vals, uint8_t n);

    /** @brief 读命令的结果值（read_abd 返回首个 32 位结果，read_reg 返回 16 位） */
    uint32_t ld2420_cmd_result(const ld2420_t *dev);

    /** @brief 批量读 ABD 的结果个数与数组（应答到达后有效） */
    uint8_t ld2420_cmd_result_count(const ld2420_t *dev);
    uint32_t ld2420_cmd_result_at(const ld2420_t *dev, uint8_t idx);

    /**
     * @brief 配置存在状态去抖滤波（默认 on_ms=300, hold_ms=3000）
     * @param[in] on_ms   原始"无人->有人"最短稳定毫秒数，抑制单帧毛刺误报
     * @param[in] hold_ms 原始"有人->无人"连续无人毫秒数，抑制瞬时掉帧/呼吸停顿
     * @note  采用帧级滑窗占比：无人->有人需近 5 帧中至少 3 帧有人；
     *        有人->无人需连续 hold_ms 无原始有人帧，或滑窗内有人帧占比低于 30%。
     *        零星单帧 STILL/MOVE 不会把"有人"状态无限续命。
     *        on_presence 回调只在滤波后的状态真正跳变时触发一次，
     *        上层可直接以该跳变时刻作为"有人/无人时长"的计时起点
     */
    void ld2420_set_presence_filter(ld2420_t *dev, uint32_t on_ms, uint32_t hold_ms);

    /** @brief 重启模块（无应答帧，发出后 500ms 判定成功，模块会重新启动） */
    bool ld2420_cmd_restart(ld2420_t *dev);

    /* ---------- 底噪自动校准（排除风扇 / 窗帘等固定干扰源） ---------- */

    /**
     * @brief 启动底噪自动校准（非阻塞，由 ld2420_update() 推进）
     * @details 自动流程：
     *          ① 进配置模式 ② 切能量模式 ③ 退出配置模式
     *          ④ 连续 seconds 秒采集各距离门峰值能量
     *          ⑤ 进配置模式 ⑥ 逐门写入 运动门限 = 峰值×2.5、静止门限 = 峰值×2.25
     *             （ESPHome 官方默认系数，写入模块、掉电保持，共 16 条命令）
     *          ⑦ 退出配置模式
     * @param[in] seconds 底噪采集时长（建议 30 秒，范围 5~255，越长越稳）
     * @return true = 已启动；false = 参数错误 / 有命令进行中 / 已在校准
     * @note  采集窗口内：检测范围内不要有人；要排除的干扰源（风扇、摆动窗帘等）
     *        保持运行，让它们的反射能量被量进底噪。
     *        某门若 峰值×2.5 超过 65535，该门门限写 0xFFFF（等效屏蔽该门）：
     *        人站在那个门内将检不出，属物理限制，
     *        此时应改用 ld2420_cmd_set_roi 缩短检测范围或调整安装位置。
     * @note  校准期间（状态非 IDLE/DONE/FAIL）所有 ld2420_cmd_* 接口返回 false。
     * @note  校准完成后模块停留在能量模式。
     */
    bool ld2420_cal_start(ld2420_t *dev, uint8_t seconds);

    /**
     * @brief 自定义门限系数启动校准（ESPHome 算法）
     * @param[in] seconds    采集时长（建议 30 秒，范围 5~255）
     * @param[in] move_pct   运动门限 = peak × move_pct/100（官方默认 250 = 2.5×）
     * @param[in] still_pct  静止门限 = peak × still_pct/100（官方默认 225 = 2.25×）
     */
    bool ld2420_cal_start_ex(ld2420_t *dev, uint8_t seconds, uint16_t move_pct, uint16_t still_pct);

    /** @brief 校准状态查询 */
    ld2420_cal_status_t ld2420_cal_status(const ld2420_t *dev);

    /** @brief 中止校准（进行中的那条命令会自然结束，状态机回 IDLE） */
    void ld2420_cal_abort(ld2420_t *dev);

    /** @brief 采集窗口内第 gate 门的峰值能量（0~15；DONE/FAIL 后仍可查） */
    uint16_t ld2420_cal_gate_peak(const ld2420_t *dev, uint8_t gate);

    /** @brief 最近 64 帧滑窗内第 gate 门的平均底噪能量（0~15；调门限时参考） */
    uint16_t ld2420_cal_gate_avg(const ld2420_t *dev, uint8_t gate);

    /** @brief 校准写入第 gate 门的运动门限（DONE 后有效） */
    uint32_t ld2420_cal_gate_move_thresh(const ld2420_t *dev, uint8_t gate);

    /** @brief 校准写入第 gate 门的静止门限（DONE 后有效） */
    uint32_t ld2420_cal_gate_still_thresh(const ld2420_t *dev, uint8_t gate);

    /* ---------- 调试日志（简单、可移植；日志字符串一律英文，防乱码） ----------
     *
     * 默认走标准 C printf（底层就是 fputc），平台只需把 fputc 重定向到调试串口：
     *   - STM32/Keil：在 main.c 里实现 int fputc(int ch, FILE *f)，
     *     把一个字符写到调试串口（如 USART3），驱动和工程里所有 printf 都从这里出
     *   - ESP32：printf 默认已走串口；想接入 ESP-IDF 日志系统，
     *     在本头文件包含前覆盖 LD2420_LOGI：
     *       #define LD2420_LOGI(...)  ESP_LOGI("LD2420", __VA_ARGS__)
     *
     * 开关：LD2420_LOG_ENABLE 1 = 启用，0 = 编译期移除（零开销，默认值）
     * 用全工程宏 -DLD2420_LOG_ENABLE=1 启用（命令行或工程 Define） */

#define LD2420_LOG_ENABLE 1

#ifndef LD2420_LOG_ENABLE
#define LD2420_LOG_ENABLE 0
#endif

#if LD2420_LOG_ENABLE
#ifndef LD2420_LOGI
#if defined(ESP_PLATFORM)
/** @brief ESP-IDF 平台默认日志实现：ESP_LOGI（无需额外配置，也可覆盖） */
#include "esp_log.h"
#define LD2420_LOGI(fmt, ...) ESP_LOGI("LD2420", fmt, ##__VA_ARGS__)
#else
#include <stdio.h>
/** @brief 默认日志实现：标准 printf（平台把 fputc 重定向到调试串口） */
#define LD2420_LOGI(fmt, ...) printf(fmt, ##__VA_ARGS__)
#endif
#endif
#else
#define LD2420_LOGI(...) \
    do                   \
    {                    \
        (void)0;         \
    } while (0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* LD2420_H */
