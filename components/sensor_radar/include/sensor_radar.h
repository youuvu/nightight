/**
 * @file sensor_radar.h
 * @brief HLK-LD2420 毫米波雷达业务封装(基于 components/ld2420)
 *
 * 移植自 uart_echo_ld2420/main/main.c 的上电引导与自愈策略:
 * - 阶段1: TX 脚设为高阻(等效拔串口线), 只收不发地等模块第一帧,
 *          避免 LD2420 上电窗口内 RX 被驱动而卡死;
 * - 阶段2: 收到数据后恢复 TX, 读版本号, 若非能量模式则 进配置→切能量模式→退配置;
 * - 阶段3: 稳态每 5s 打状态, 数据中断 >10s 发 exit-config 自愈(间隔 >=15s)。
 *
 * 本组件只负责雷达驱动生命周期, 不关心"检测到人后做什么"(通过 on_presence 抛给应用)。
 * init 非阻塞(引导流程在独立任务里跑), 不影响配网页/WiFi 启动;
 * deinit 后可用同样配置再次 init(配网页开关雷达时用)。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 雷达初始化配置 */
typedef struct {
    int tx_pin;      /**< MCU TX -> LD2420 RX(C3 默认 20) */
    int rx_pin;      /**< LD2420 OT1 -> MCU RX(C3 默认 21) */
    int presence_pin;/**< LD2420 OT2 存在输出引脚, -1 = 不用串口以外 IO */
    uint32_t baud_rate; /**< 串口波特率; 0 = 115200(老固件 <v1.5.3 用 256000) */

    /** 存在状态变化回调(运行于 ld2420 任务上下文, 勿阻塞) */
    void (*on_presence)(bool present, void *ctx);
    void *user_ctx;  /**< 透传给 on_presence 的用户上下文 */
} sensor_radar_config_t;

/**
 * @brief 启动雷达(初始化 ld2420_esp32 + 起引导任务)
 * @param cfg 配置
 * @return ESP_OK 成功; 其它见 esp_err.h
 * @note 非阻塞, 引导流程在独立任务中完成
 */
esp_err_t sensor_radar_init(const sensor_radar_config_t *cfg);

/**
 * @brief 停止雷达(结束引导任务、反初始化 UART/引脚)
 * @note 可再次调用 sensor_radar_init() 重新启动
 */
void sensor_radar_deinit(void);

/**
 * @brief 模块是否已进入能量模式并持续输出数据
 * @return true=已就绪
 */
bool sensor_radar_ready(void);

/**
 * @brief 最近收到的数据帧类型
 * @return 0=无 1=能量 2=调试 3=文本
 */
int sensor_radar_frame_kind(void);

/** @brief 距离门数量(LD2420 固定 16 门, 每门约 0.7m) */
#define SENSOR_RADAR_GATE_NUM 16

/** @brief 实时感应快照(任意上下文只读, 供配网页显示/调参用) */
typedef struct {
    bool     ready;          /**< 模块持续输出能量数据 */
    bool     present;        /**< 滑窗滤波后判定有人(与 on_presence/灯控一致) */
    uint8_t  state;          /**< 滤波一致的判定状态: present 时取最近有效 1=运动/2=静止, 否则 0=无目标 */
    uint8_t  raw_state;      /**< 模块最近一帧原始状态: 0=无目标 1=运动 2=静止 */
    uint8_t  presence_ratio; /**< 最近约 3.2s 窗口内原始有人帧占比 0..100(诊断抖动) */
    uint16_t distance_cm;    /**< 目标距离(cm), 0=无有效目标 */
    uint16_t peak_energy;    /**< 16 个距离门中的最大能量 */
    uint8_t  peak_gate;      /**< 峰值门号 0..15(每门约 0.7m) */
    uint16_t gate_energy[SENSOR_RADAR_GATE_NUM]; /**< 最近能量帧各门能量(柱图) */
    uint16_t gate_base[SENSOR_RADAR_GATE_NUM];   /**< 环境学习各门底噪均值(EMA) */
    uint32_t data_age_ms;    /**< 距最近数据帧毫秒数 */
} sensor_radar_info_t;

/**
 * @brief 获取实时感应快照
 * @param out 输出结构体
 * @note 未启动/未初始化时全 0
 */
void sensor_radar_info(sensor_radar_info_t *out);

/* ============ 底噪校准 / 撤销 / 恢复出厂(ESPHome 参考实现) ============ */

/** @brief 雷达配置操作类型 */
typedef enum {
    SENSOR_RADAR_OP_NONE = 0,
    SENSOR_RADAR_OP_CALIBRATE,   /**< 采集底噪并按系数写入门限 */
    SENSOR_RADAR_OP_REVERT,      /**< 撤销: 写回校准/修改前的配置快照 */
    SENSOR_RADAR_OP_FACTORY,     /**< 恢复出厂: 写入海凌科/ESPHome 默认门限表 */
    SENSOR_RADAR_OP_SET_RANGE,   /**< 感应距离档位: seconds 参数传 0=近 1=中 2=远 -> 写 LD2420 ROI */
    SENSOR_RADAR_OP_SET_SENS,    /**< 雷达灵敏度: seconds 参数传 0..100 -> 按基准缩放 16 门运动/静止门限 */
} sensor_radar_op_t;

/** @brief 雷达配置操作的状态机状态 */
typedef enum {
    SENSOR_RADAR_CAL_IDLE = 0,
    SENSOR_RADAR_CAL_PREP,       /**< 读当前配置并保存快照 */
    SENSOR_RADAR_CAL_COLLECT,    /**< 采集底噪中 */
    SENSOR_RADAR_CAL_APPLY,      /**< 写入门限中 */
    SENSOR_RADAR_CAL_REVERT,     /**< 撤销中 */
    SENSOR_RADAR_CAL_FACTORY,    /**< 恢复出厂中 */
    SENSOR_RADAR_CAL_DONE,       /**< 最近一次操作成功 */
    SENSOR_RADAR_CAL_FAIL,       /**< 最近一次操作失败 */
} sensor_radar_cal_state_t;

/** @brief 雷达配置操作的实时状态信息 */
typedef struct {
    sensor_radar_cal_state_t state; /**< 当前状态 */
    uint16_t left_s;        /**< 采集剩余秒数(仅 COLLECT 有效) */
    uint16_t total_s;       /**< 本次采集总时长 */
    bool backup_valid;      /**< NVS 中存在可撤销的配置快照 */
    uint8_t fail_phase;     /**< 失败阶段(便于排查: 1=读配置 2=校准 3=写门限) */
    uint16_t avg_peak_max;  /**< 最近一次采集的最大门平均底噪(参考) */
} sensor_radar_cal_info_t;

/**
 * @brief 请求执行校准/撤销/恢复出厂
 * @param[in] op      操作类型
 * @param[in] seconds CALIBRATE: 底噪采集时长 5..120 秒(建议 30); SET_SENS: 灵敏度 0..100
 * @return ESP_OK=已受理; ESP_ERR_INVALID_STATE=雷达未就绪或已有操作在执行
 * @note 异步执行, 由 radar 任务串行处理
 */
esp_err_t sensor_radar_request(sensor_radar_op_t op, uint8_t seconds);

/**
 * @brief 查询校准/撤销/恢复出厂状态
 * @param out 输出结构体
 * @note 任意上下文只读
 */
void sensor_radar_cal_info(sensor_radar_cal_info_t *out);

#ifdef __cplusplus
}
#endif
