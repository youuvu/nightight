/**
 * @file sensor_radar.c
 * @brief LD2420 毫米波雷达业务实现(移植自 uart_echo_ld2420 demo 的上电/自愈流程)
 *
 * @par 与 demo 的差异
 * 引导流程放在独立任务里, 不阻塞 app_main / 配网页启动;
 * 支持 deinit + 再次 init, 以便配网页随时开关雷达。
 *
 * @par 校准/撤销/恢复出厂(参考 ESPHome 官方 ld2420 组件)
 * - 校准前读回模块当前 ROI + 16 门运动/静止阈值并存 NVS 快照
 * - 开始校准: 采集底噪(64 帧滑窗) -> 按 2.5x/2.25x 系数写门限(掉电保持)
 * - 撤销: 把 NVS 快照写回模块
 * - 恢复出厂: 写入官方出厂门限表(同样先存快照, 因此恢复出厂也能撤销)
 *
 * 所有操作在 radar_task 中串行执行, 期间抑制存在事件, 避免门限变化误触发灯控。
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#include "ld2420.h"
#include "ld2420_esp32.h"
#include "sensor_radar.h"

static const char *TAG = "sensor_radar";

#define RADAR_DATA_LOST_MS   10000 /* 数据中断超过此时长算丢失 */
#define RADAR_DATA_BACK_MS   1000  /* 恢复判定迟滞: <1s 有数据才算恢复 */
#define RADAR_RECOVERY_GAP_MS 15000 /* 两次自愈命令的最小间隔 */
#define RADAR_ENERGY_WAIT_MS 10000 /* 切模式后等第一帧能量数据的时长 */
#define RADAR_PHASE1_RECOVER_MS 6000 /* phase1 高阻等待超过此时长仍无帧,主动发 exit-config 拉回能量模式 */
#define RADAR_PHASE1_RETRY_MS  15000 /* phase1 自愈重试间隔 */
#define RADAR_TASK_STACK     4096
#define RADAR_TASK_PRIO      4
/* 模块侧无人保持超时(秒): 该寄存器单位是秒, 之前误传 3000 导致一次误触发后
 * 状态字被"运动中"锁死 50 分钟; 应用层已有自身去抖与 idle_s, 模块保持 3 秒即可 */
#define RADAR_ROI_TIMEOUT_S  3

/* NVS 配置快照(供"撤销"使用) */
#define RADAR_CFG_NVS_NS   "radar_cfg"
#define RADAR_CFG_KEY      "backup"
#define RADAR_SENS_KEY     "sens_base" /* 灵敏度基准门限表(避开校准结果被反复缩放) */
#define RADAR_CFG_MAGIC    0x52444346U /* "RDCF" */

/* ABD 寄存器地址(与 ld2420.c 一致) */
#define ABD_ROI_MIN        0x0000
#define ABD_ROI_MAX        0x0001
#define ABD_TIMEOUT        0x0004
#define ABD_MOVE_BASE      0x0010
#define ABD_STILL_BASE     0x0020

/* ESPHome 官方出厂门限表(fw >= v1.5.3) */
static const uint32_t s_factory_move[LD2420_GATE_NUM] = {
    60000, 30000, 400, 250, 250, 250, 250, 250,
    250, 250, 250, 250, 250, 250, 250, 250};
static const uint32_t s_factory_still[LD2420_GATE_NUM] = {
    40000, 20000, 200, 200, 200, 200, 200, 150,
    150, 100, 100, 100, 100, 100, 100, 100};

typedef struct {
    uint32_t magic;
    uint8_t min_gate;
    uint8_t max_gate;
    uint16_t timeout_s;
    uint32_t move_th[LD2420_GATE_NUM];
    uint32_t still_th[LD2420_GATE_NUM];
} radar_cfg_blob_t;

static sensor_radar_config_t s_cfg;
static TaskHandle_t s_task = NULL;
static volatile bool s_stop = false;
static volatile bool s_ready = false;
static volatile bool s_cal_busy = false;
static volatile int s_frame_kind = 0; /* 0=无 1=能量 2=调试 3=文本 */
static volatile uint16_t s_peak_energy = 0; /* 最近能量帧 16 门峰值 */
static volatile uint8_t s_peak_gate = 0;    /* 峰值门号 0..15 */
static portMUX_TYPE s_gate_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint16_t s_gate_energy[SENSOR_RADAR_GATE_NUM]; /* 各门最近能量(柱图) */
static volatile uint16_t s_gate_base[SENSOR_RADAR_GATE_NUM];   /* 环境学习底噪 EMA */

static volatile sensor_radar_op_t s_pending_op = SENSOR_RADAR_OP_NONE;
static uint8_t s_pending_sec = 30;
static volatile sensor_radar_cal_state_t s_cal_state = SENSOR_RADAR_CAL_IDLE;
static volatile uint16_t s_cal_left_s = 0;
static volatile uint16_t s_cal_total_s = 0;
static volatile uint8_t s_cal_fail_phase = 0;
static volatile uint16_t s_cal_avg_peak_max = 0;
static volatile bool s_backup_valid = false;

/* ==================== 回调(ld2420 任务上下文) ==================== */

/**
 * @brief 能量帧回调(ld2420 任务上下文)
 * @param data 能量帧(16 门能量 + 状态 + 距离)
 * @param ctx  未使用
 * @note 标记帧类型为能量, 并统计 16 门中的峰值能量与峰值门号
 */
static void radar_on_energy(const ld2420_energy_t *data, void *ctx)
{
    (void)ctx;
    s_frame_kind = 1;
    if (data)
    {
        uint16_t peak = 0;
        uint8_t gate = 0;
        /* 环境学习: 底噪 EMA 上升慢(1/64)、下降稍快(1/32), 稳定反映各门背景能量 */
        portENTER_CRITICAL(&s_gate_mux);
        for (uint8_t i = 0; i < SENSOR_RADAR_GATE_NUM && i < LD2420_GATE_NUM; i++)
        {
            uint16_t e = data->energy[i];
            s_gate_energy[i] = e;
            uint32_t b = s_gate_base[i];
            if (b == 0)
                b = e;
            else if (e < (uint16_t)b)
                b = (b * 31 + e) / 32;
            else
                b = (b * 63 + e) / 64;
            s_gate_base[i] = (uint16_t)b;
            if (e > peak)
            {
                peak = e;
                gate = i;
            }
        }
        portEXIT_CRITICAL(&s_gate_mux);
        s_peak_energy = peak;
        s_peak_gate = gate;
    }
}

/**
 * @brief 调试帧回调
 * @param data 调试帧(不缓存, 仅在回调内有效)
 * @param ctx  未使用
 * @note 只记录当前帧类型为 2(调试)
 */
static void radar_on_debug(const ld2420_debug_t *data, void *ctx)
{
    (void)data;
    (void)ctx;
    s_frame_kind = 2;
}

/**
 * @brief 文本帧回调
 * @param data 文本帧内容
 * @param ctx  未使用
 * @note 只记录当前帧类型为 3(文本)
 */
static void radar_on_text(const ld2420_text_t *data, void *ctx)
{
    (void)data;
    (void)ctx;
    s_frame_kind = 3;
}

/**
 * @brief 存在状态变化回调(ld2420 任务上下文)
 * @param present 滤波后的存在状态
 * @param ctx     未使用
 * @note 校准/写配置期间屏蔽存在事件, 防止门限变化/停帧误触发灯;
 *       其余情况原样转发给应用注册的 on_presence
 */
static void radar_on_presence(bool present, void *ctx)
{
    (void)ctx;
    /* 校准/写配置期间屏蔽存在事件, 防止门限变化/停帧误触发灯 */
    if (s_cal_busy || s_stop)
        return;
    if (s_cfg.on_presence)
        s_cfg.on_presence(present, s_cfg.user_ctx);
}

/* ==================== 工具 ==================== */

/** @brief 轮询等一条命令结束; s_stop 置位时立即退出 */
static ld2420_cmd_status_t wait_cmd_done(ld2420_t *dev, uint32_t timeout_ms)
{
    int64_t t0 = esp_timer_get_time();
    while (!s_stop && ld2420_cmd_status(dev) == LD2420_CMD_BUSY)
    {
        if ((esp_timer_get_time() - t0) / 1000 > (int64_t)timeout_ms)
            return LD2420_CMD_BUSY;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return ld2420_cmd_status(dev);
}

/** @brief 进配置 → 设能量模式 → 退配置(模式掉电保持) */
static bool config_set_energy_mode(ld2420_t *dev)
{
    bool ok = true;

    if (!ld2420_cmd_enter_config(dev))
    {
        ESP_LOGW(TAG, "enter_config: rejected (busy)");
        return false;
    }
    if (wait_cmd_done(dev, 3000) != LD2420_CMD_OK)
    {
        ESP_LOGW(TAG, "enter_config: no ACK (module not ready?)");
        ok = false;
    }

    if (s_stop) return false;

    if (ld2420_cmd_set_mode(dev, LD2420_MODE_ENERGY))
    {
        if (wait_cmd_done(dev, 2000) != LD2420_CMD_OK)
        {
            ESP_LOGW(TAG, "set_mode(ENERGY): no ACK");
            ok = false;
        }
    }
    else
    {
        ESP_LOGW(TAG, "set_mode(ENERGY): rejected (busy)");
        ok = false;
    }

    if (s_stop) return false;

    if (ld2420_cmd_exit_config(dev))
    {
        if (wait_cmd_done(dev, 2000) != LD2420_CMD_OK)
        {
            ESP_LOGW(TAG, "exit_config: no ACK");
            ok = false;
        }
    }

    return ok;
}

/* ==================== 配置读写与 NVS 快照 ==================== */

/** @brief 读回模块 ROI + 16 门运动/静止阈值(3+2 条批量 ABD 读命令) */
static bool radar_cfg_read(ld2420_t *dev, ld2420_cfg_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    if (!ld2420_cmd_enter_config(dev) || wait_cmd_done(dev, 3000) != LD2420_CMD_OK)
    {
        ESP_LOGW(TAG, "cfg read: enter config failed");
        return false;
    }

    bool ok = false;
    uint16_t regs[LD2420_ABD_MAX_REGS];

    uint16_t roi_regs[3] = {ABD_ROI_MIN, ABD_ROI_MAX, ABD_TIMEOUT};
    if (ld2420_cmd_read_abd_multi(dev, roi_regs, 3, NULL) &&
        wait_cmd_done(dev, 2000) == LD2420_CMD_OK &&
        ld2420_cmd_result_count(dev) >= 3)
    {
        cfg->min_gate = (uint8_t)ld2420_cmd_result_at(dev, 0);
        cfg->max_gate = (uint8_t)ld2420_cmd_result_at(dev, 1);
        cfg->timeout_s = (uint16_t)ld2420_cmd_result_at(dev, 2);

        for (uint8_t i = 0; i < LD2420_GATE_NUM; i++)
            regs[i] = (uint16_t)(ABD_MOVE_BASE + i);
        if (ld2420_cmd_read_abd_multi(dev, regs, LD2420_GATE_NUM, NULL) &&
            wait_cmd_done(dev, 2000) == LD2420_CMD_OK &&
            ld2420_cmd_result_count(dev) >= LD2420_GATE_NUM)
        {
            for (uint8_t i = 0; i < LD2420_GATE_NUM; i++)
                cfg->move_th[i] = ld2420_cmd_result_at(dev, i);

            for (uint8_t i = 0; i < LD2420_GATE_NUM; i++)
                regs[i] = (uint16_t)(ABD_STILL_BASE + i);
            if (ld2420_cmd_read_abd_multi(dev, regs, LD2420_GATE_NUM, NULL) &&
                wait_cmd_done(dev, 2000) == LD2420_CMD_OK &&
                ld2420_cmd_result_count(dev) >= LD2420_GATE_NUM)
            {
                for (uint8_t i = 0; i < LD2420_GATE_NUM; i++)
                    cfg->still_th[i] = ld2420_cmd_result_at(dev, i);
                cfg->valid = true;
                ok = true;
            }
        }
    }

    /* 退出配置模式必须成功: 否则模块停在配置态不再输出能量帧(表现为"一直无人"),
     * 且 ESP32 复位不会复位模块, 只能靠 exit-config 自愈或给模块 3V3 断电 */
    bool exited = false;
    for (int retry = 0; retry < 3 && !s_stop; retry++)
    {
        if (ld2420_cmd_exit_config(dev) &&
            wait_cmd_done(dev, 2000) == LD2420_CMD_OK)
        {
            exited = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (!exited)
    {
        ESP_LOGE(TAG, "exit config failed (module may stay silent)");
        ok = false;
    }
    return ok;
}

/** @brief 写 ROI + 16 门阈值(1 + 16 条命令, 退配置后模块保存到 NVM) */
static bool radar_cfg_write(ld2420_t *dev, const ld2420_cfg_t *cfg)
{
    if (!cfg || !cfg->valid)
        return false;
    if (!ld2420_cmd_enter_config(dev) || wait_cmd_done(dev, 3000) != LD2420_CMD_OK)
    {
        ESP_LOGW(TAG, "cfg write: enter config failed");
        return false;
    }

    bool ok = true;
    uint16_t roi_regs[3] = {ABD_ROI_MIN, ABD_ROI_MAX, ABD_TIMEOUT};
    uint32_t roi_vals[3] = {cfg->min_gate, cfg->max_gate, RADAR_ROI_TIMEOUT_S};
    if (!ld2420_cmd_write_abd_multi(dev, roi_regs, roi_vals, 3) ||
        wait_cmd_done(dev, 2000) != LD2420_CMD_OK)
    {
        ESP_LOGW(TAG, "cfg write: ROI failed");
        ok = false;
    }

    for (uint8_t i = 0; ok && i < LD2420_GATE_NUM && !s_stop; i++)
    {
        if (!ld2420_cmd_set_gate_thresh(dev, i, cfg->move_th[i], cfg->still_th[i]) ||
            wait_cmd_done(dev, 2000) != LD2420_CMD_OK)
        {
            ESP_LOGW(TAG, "cfg write: gate %u failed", (unsigned)i);
            ok = false;
        }
    }

    /* 退出配置模式必须成功: 否则模块停在配置态不再输出能量帧(表现为"一直无人"),
     * 且 ESP32 复位不会复位模块, 只能靠 exit-config 自愈或给模块 3V3 断电 */
    bool exited = false;
    for (int retry = 0; retry < 3 && !s_stop; retry++)
    {
        if (ld2420_cmd_exit_config(dev) &&
            wait_cmd_done(dev, 2000) == LD2420_CMD_OK)
        {
            exited = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (!exited)
    {
        ESP_LOGE(TAG, "exit config failed (module may stay silent)");
        ok = false;
    }
    return ok;
}

/** @brief 把模块配置按指定 key 存入 NVS(供"撤销"与"灵敏度基准"共用) */
static bool radar_blob_save(const char *key, const ld2420_cfg_t *cfg)
{
    radar_cfg_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = RADAR_CFG_MAGIC;
    blob.min_gate = cfg->min_gate;
    blob.max_gate = cfg->max_gate;
    blob.timeout_s = cfg->timeout_s;
    memcpy(blob.move_th, cfg->move_th, sizeof(blob.move_th));
    memcpy(blob.still_th, cfg->still_th, sizeof(blob.still_th));

    nvs_handle_t h;
    if (nvs_open(RADAR_CFG_NVS_NS, NVS_READWRITE, &h) != ESP_OK)
        return false;
    esp_err_t err = nvs_set_blob(h, key, &blob, sizeof(blob));
    if (err == ESP_OK)
        err = nvs_commit(h);
    nvs_close(h);
    return err == ESP_OK;
}

/** @brief 从 NVS 按指定 key 读回模块配置(magic/长度校验) */
static bool radar_blob_load(const char *key, ld2420_cfg_t *cfg)
{
    nvs_handle_t h;
    if (nvs_open(RADAR_CFG_NVS_NS, NVS_READONLY, &h) != ESP_OK)
        return false;
    radar_cfg_blob_t blob;
    size_t len = sizeof(blob);
    esp_err_t err = nvs_get_blob(h, key, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(blob) || blob.magic != RADAR_CFG_MAGIC)
        return false;

    memset(cfg, 0, sizeof(*cfg));
    cfg->min_gate = blob.min_gate;
    cfg->max_gate = blob.max_gate;
    cfg->timeout_s = blob.timeout_s;
    memcpy(cfg->move_th, blob.move_th, sizeof(cfg->move_th));
    memcpy(cfg->still_th, blob.still_th, sizeof(cfg->still_th));
    cfg->valid = true;
    return true;
}

/** @brief 把当前模块配置存入 NVS 快照(供"撤销"使用) */
static bool radar_backup_save(const ld2420_cfg_t *cfg)
{
    bool ok = radar_blob_save(RADAR_CFG_KEY, cfg);
    if (ok) s_backup_valid = true;
    return ok;
}

/** @brief 从 NVS 读回配置快照 */
static bool radar_backup_load(ld2420_cfg_t *cfg)
{
    bool ok = radar_blob_load(RADAR_CFG_KEY, cfg);
    if (ok) s_backup_valid = true;
    return ok;
}

/** @brief 清除灵敏度基准: 校准/撤销/恢复出厂后调用, 下次调灵敏度以新门限为基准 */
static void radar_sens_base_clear(void)
{
    nvs_handle_t h;
    if (nvs_open(RADAR_CFG_NVS_NS, NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_erase_key(h, RADAR_SENS_KEY);
    nvs_commit(h);
    nvs_close(h);
}

/**
 * @brief 按灵敏度 0..100 缩放 16 门运动/静止门限(幂等, 基于固定基准表)
 * @param dev  雷达设备
 * @param sens 灵敏度 0..100(50=基准门限; 越高门限越低、越灵敏)
 * @return true=写入成功
 * @note 首次调节时把当前模块门限存为基准; 校准/恢复出厂/撤销会清基准,
 *       因此多次调灵敏度不会累积缩放, 也不会覆盖校准结果。
 */
static bool radar_do_set_sens(ld2420_t *dev, uint8_t sens)
{
    if (sens > 100) sens = 100;
    ld2420_cfg_t cur, base;
    bool had_base = radar_blob_load(RADAR_SENS_KEY, &base);
    /* 默认灵敏度 50 且从未调过: 模块门限本来就是出厂基准,
     * 只记录基准快照, 不再多一轮进出配置模式改写 16 门(避免模块卡配置态) */
    if (!had_base && sens == 50)
    {
        if (!radar_cfg_read(dev, &cur))
        {
            ESP_LOGW(TAG, "set_sens: read current config for base failed");
            return false;
        }
        if (!radar_blob_save(RADAR_SENS_KEY, &cur))
            ESP_LOGW(TAG, "set_sens: save base snapshot failed");
        ESP_LOGI(TAG, "sens=50 -> base saved, no gate rewrite needed");
        return true;
    }
    if (!radar_cfg_read(dev, &cur))
    {
        ESP_LOGW(TAG, "set_sens: read current config failed");
        return false;
    }
    if (!had_base)
    {
        base = cur;
        if (!radar_blob_save(RADAR_SENS_KEY, &base))
            ESP_LOGW(TAG, "set_sens: save base snapshot failed");
    }

    /* sens=0 → 145%(迟钝), sens=50 → 100%(基准), sens=100 → 55%(灵敏) */
    int num = 145 - (int)sens * 9 / 10;
    if (num < 55) num = 55;
    if (num > 145) num = 145;
    for (uint8_t i = 0; i < LD2420_GATE_NUM; i++)
    {
        uint32_t mv = base.move_th[i] * (uint32_t)num / 100;
        uint32_t st = base.still_th[i] * (uint32_t)num / 100;
        cur.move_th[i] = (mv < 50) ? 50 : mv;
        cur.still_th[i] = (st < 50) ? 50 : st;
    }
    bool ok = radar_cfg_write(dev, &cur);
    ESP_LOGI(TAG, "sens=%u -> gate threshold x%d%% %s",
             (unsigned)sens, num, ok ? "OK" : "FAIL");
    return ok;
}

/* ==================== 校准 / 撤销 / 恢复出厂执行体 ==================== */

/**
 * @brief 执行"底噪校准"全过程(阻塞, 运行于 radar_task)
 * @param dev     雷达设备
 * @param seconds 底噪采集秒数
 * @return true=校准完成且门限已写入模块
 * @note 流程: 读当前配置并存快照 -> 确保能量模式 -> 采集底噪 -> 驱动侧算门限并写入;
 *       失败时置 s_cal_fail_phase(1=读配置 2=校准 3=写门限)
 */
static bool radar_do_calibrate(ld2420_t *dev, uint8_t seconds)
{
    s_cal_state = SENSOR_RADAR_CAL_PREP;
    ld2420_cfg_t backup;
    if (!radar_cfg_read(dev, &backup))
    {
        ESP_LOGE(TAG, "calibrate: cannot read current thresholds");
        s_cal_fail_phase = 1;
        s_cal_state = SENSOR_RADAR_CAL_FAIL;
        return false;
    }
    if (!radar_backup_save(&backup))
        ESP_LOGW(TAG, "calibrate: backup to NVS failed (revert unavailable)");
    ESP_LOGI(TAG, "calibrate: backup saved (ROI %u-%u timeout=%u s)",
             (unsigned)backup.min_gate, (unsigned)backup.max_gate, (unsigned)backup.timeout_s);

    /* 确保处于能量模式, 才能采集各门能量 */
    if (s_frame_kind != 1)
    {
        config_set_energy_mode(dev);
        int64_t w0 = esp_timer_get_time();
        while (!s_stop && s_frame_kind != 1 &&
               (esp_timer_get_time() - w0) / 1000 < RADAR_ENERGY_WAIT_MS)
            vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (s_stop)
        return false;

    s_cal_state = SENSOR_RADAR_CAL_COLLECT;
    s_cal_total_s = seconds;
    s_cal_left_s = seconds;
    s_cal_avg_peak_max = 0;
    if (!ld2420_cal_start_ex(dev, seconds, 250, 225))
    {
        ESP_LOGE(TAG, "calibrate: start rejected");
        s_cal_fail_phase = 2;
        s_cal_state = SENSOR_RADAR_CAL_FAIL;
        return false;
    }

    int64_t t0 = esp_timer_get_time();
    for (;;)
    {
        if (s_stop)
        {
            ld2420_cal_abort(dev);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
        ld2420_cal_status_t st = ld2420_cal_status(dev);
        uint32_t elapsed_s = (uint32_t)((esp_timer_get_time() - t0) / 1000000);
        if (st == LD2420_CAL_COLLECT)
        {
            s_cal_left_s = (elapsed_s < seconds) ? (uint16_t)(seconds - elapsed_s) : 0;
        }
        else if (st == LD2420_CAL_APPLY || st == LD2420_CAL_CONFIG)
        {
            s_cal_state = SENSOR_RADAR_CAL_APPLY;
            s_cal_left_s = 0;
        }
        else if (st == LD2420_CAL_DONE)
        {
            uint16_t mx = 0;
            for (uint8_t i = 0; i < LD2420_GATE_NUM; i++)
            {
                uint16_t a = ld2420_cal_gate_avg(dev, i);
                if (a > mx) mx = a;
            }
            s_cal_avg_peak_max = mx;
            s_cal_state = SENSOR_RADAR_CAL_DONE;
            s_cal_left_s = 0;
            radar_sens_base_clear();
            ESP_LOGI(TAG, "calibrate: DONE, max gate avg=%u, thresholds persisted", (unsigned)mx);
            return true;
        }
        else if (st == LD2420_CAL_FAIL)
        {
            ESP_LOGE(TAG, "calibrate: driver reported FAIL");
            s_cal_fail_phase = 2;
            s_cal_state = SENSOR_RADAR_CAL_FAIL;
            s_cal_left_s = 0;
            return false;
        }
    }
}

/**
 * @brief 执行"撤销": 把 NVS 快照写回模块
 * @param dev 雷达设备
 * @return true=写回成功
 * @note 无有效快照时失败(fail_phase=3)
 */
static bool radar_do_revert(ld2420_t *dev)
{
    s_cal_state = SENSOR_RADAR_CAL_REVERT;
    ld2420_cfg_t cfg;
    if (!radar_backup_load(&cfg))
    {
        ESP_LOGW(TAG, "revert: no valid backup in NVS");
        s_cal_fail_phase = 3;
        s_cal_state = SENSOR_RADAR_CAL_FAIL;
        return false;
    }
    bool ok = radar_cfg_write(dev, &cfg);
    if (ok) radar_sens_base_clear();
    ESP_LOGI(TAG, "revert: %s", ok ? "OK (restored pre-calibration thresholds)" : "FAILED");
    s_cal_state = ok ? SENSOR_RADAR_CAL_DONE : SENSOR_RADAR_CAL_FAIL;
    if (!ok) s_cal_fail_phase = 3;
    return ok;
}

/**
 * @brief 执行"恢复出厂": 写入 ESPHome/HLK 默认门限表
 * @param dev 雷达设备
 * @return true=写入成功
 * @note 写入前同样存一份当前配置快照, 因此误点恢复出厂仍可撤销
 */
static bool radar_do_factory(ld2420_t *dev)
{
    s_cal_state = SENSOR_RADAR_CAL_FACTORY;
    /* 恢复出厂前也存一份快照, 这样误点恢复出厂仍可撤销 */
    ld2420_cfg_t cur;
    if (radar_cfg_read(dev, &cur))
    {
        if (!radar_backup_save(&cur))
            ESP_LOGW(TAG, "factory: backup to NVS failed");
    }

    ld2420_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.min_gate = 1;
    cfg.max_gate = 12;
    cfg.timeout_s = RADAR_ROI_TIMEOUT_S;
    memcpy(cfg.move_th, s_factory_move, sizeof(cfg.move_th));
    memcpy(cfg.still_th, s_factory_still, sizeof(cfg.still_th));
    cfg.valid = true;

    bool ok = radar_cfg_write(dev, &cfg);
    if (ok) radar_sens_base_clear();
    ESP_LOGI(TAG, "factory reset: %s", ok ? "OK (ESPHome/HLK default thresholds)" : "FAILED");
    s_cal_state = ok ? SENSOR_RADAR_CAL_DONE : SENSOR_RADAR_CAL_FAIL;
    if (!ok) s_cal_fail_phase = 3;
    return ok;
}

/**
 * @brief 取出待处理操作并串行执行(校准/撤销/恢复出厂)
 * @note 执行前先向上层发一次"无人", 避免模块停帧期间灯控一直保持亮;
 *       期间 s_cal_busy=true, 屏蔽存在事件
 */
static void radar_process_op(void)
{
    sensor_radar_op_t op = s_pending_op;
    uint8_t sec = s_pending_sec;
    s_pending_op = SENSOR_RADAR_OP_NONE;
    if (op == SENSOR_RADAR_OP_NONE)
        return;

    /* 感应距离档位 -> LD2420 ROI(每门约 0.7m); 不改校准状态机/不屏蔽存在事件 */
    if (op == SENSOR_RADAR_OP_SET_RANGE)
    {
        uint8_t max_gate = (sec == 0) ? 3 : ((sec >= 2) ? 8 : 5);
        ld2420_t *dev = ld2420_esp32_get_dev();
        bool ok = (dev != NULL) && ld2420_cmd_set_roi(dev, 0, max_gate, RADAR_ROI_TIMEOUT_S);
        ESP_LOGI(TAG, "sens_range=%u -> ROI gate 0..%u (<=%u.%um) %s",
                 (unsigned)sec, (unsigned)max_gate, (unsigned)(max_gate + 1) * 7 / 10,
                 (unsigned)((max_gate + 1) * 7 % 10), ok ? "OK" : "FAIL");
        return;
    }

    /* 雷达灵敏度 -> 按固定基准缩放 16 门阈值; 不改校准状态机/不屏蔽存在事件 */
    if (op == SENSOR_RADAR_OP_SET_SENS)
    {
        ld2420_t *dev = ld2420_esp32_get_dev();
        if (dev) radar_do_set_sens(dev, sec);
        return;
    }

    s_cal_busy = true;
    s_cal_fail_phase = 0;
    s_cal_left_s = 0;
    /* 操作开始前清一次"有人", 避免模块停帧期间灯控保持亮 */
    if (s_cfg.on_presence)
        s_cfg.on_presence(false, s_cfg.user_ctx);

    ld2420_t *dev = ld2420_esp32_get_dev();
    bool ok = false;
    if (dev)
    {
        switch (op)
        {
        case SENSOR_RADAR_OP_CALIBRATE:
            ok = radar_do_calibrate(dev, sec);
            break;
        case SENSOR_RADAR_OP_REVERT:
            ok = radar_do_revert(dev);
            break;
        case SENSOR_RADAR_OP_FACTORY:
            ok = radar_do_factory(dev);
            break;
        default:
            break;
        }
    }
    if (!ok && s_cal_state != SENSOR_RADAR_CAL_FAIL)
        s_cal_state = SENSOR_RADAR_CAL_FAIL;
    s_cal_busy = false;
    s_cal_left_s = 0;
    ESP_LOGI(TAG, "operation %u done (ok=%d, state=%u)", (unsigned)op, (int)ok, (unsigned)s_cal_state);
}

/* ==================== 引导 + 稳态任务 ==================== */

/**
 * @brief 雷达引导 + 稳态任务
 * @param arg 未使用
 * @note 阶段1: TX 高阻等待模块出第一帧(等效拔串口线, 避免上电窗口卡死);
 *       阶段2: 恢复 TX, 读版本, 必要时切能量模式;
 *       阶段3: 稳态 200ms 轮询, 处理校准请求 + 断流自愈 + 每 5s 状态日志
 */
static void radar_task(void *arg)
{
    (void)arg;
    ld2420_t *dev = ld2420_esp32_get_dev();
    if (!dev)
    {
        ESP_LOGE(TAG, "ld2420_esp32_get_dev() returned NULL");
        s_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    /* ── 阶段1: 先 TX 高阻等待上电窗口(等效拔串口线),避免上电期间驱动 RX 卡死模块;
     *    超过 RADAR_PHASE1_RECOVER_MS 仍无帧时恢复 TX 并周期发 exit-config 自愈,
     *    把误留在配置模式的模块拉回能量输出。若仍无响应才需给模块 3V3 断电 2~3s。 */
    ld2420_esp32_set_tx_high_z();
    ESP_LOGI(TAG, "phase1: waiting for module data, TX line FLOATING...");
    int64_t t0 = esp_timer_get_time();
    int64_t last_warn_us = t0;
    int64_t last_recover_us = t0;
    bool tx_enabled = false;
    while (s_frame_kind == 0 && !s_stop)
    {
        vTaskDelay(pdMS_TO_TICKS(100));
        int64_t now_us = esp_timer_get_time();
        int64_t elapsed_ms = (now_us - t0) / 1000;
        if (elapsed_ms >= RADAR_PHASE1_RECOVER_MS)
        {
            if (!tx_enabled)
            {
                ld2420_esp32_enable_tx();
                tx_enabled = true;
                last_recover_us = now_us;
                ESP_LOGW(TAG, "phase1: no data in %llu ms - TX enabled, sending exit-config recovery",
                         (unsigned long long)elapsed_ms);
                ld2420_cmd_exit_config(dev);
                wait_cmd_done(dev, 1500);
            }
            else if (now_us - last_recover_us >= (int64_t)RADAR_PHASE1_RETRY_MS * 1000)
            {
                last_recover_us = now_us;
                ESP_LOGW(TAG, "phase1: retry exit-config recovery (%llu ms elapsed, "
                              "or power-cycle MODULE 3V3 2-3s)",
                         (unsigned long long)elapsed_ms);
                ld2420_cmd_exit_config(dev);
                wait_cmd_done(dev, 1500);
            }
        }
        else if (now_us - last_warn_us >= 5000000)
        {
            last_warn_us = now_us;
            ESP_LOGW(TAG, "still waiting for module data (%llu ms elapsed) - "
                          "power-cycle the MODULE 3V3 2-3s (cable stays plugged, TX is high-Z)",
                     (unsigned long long)elapsed_ms);
        }
    }
    if (s_stop)
    {
        s_task = NULL;
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "module data seen: kind=%d after %llu ms",
             s_frame_kind, (unsigned long long)(esp_timer_get_time() - t0) / 1000);

    /* 模块已出数据,恢复 TX 驱动(后续才能发命令) */
    ld2420_esp32_enable_tx();

    /* ── 阶段2: 读版本(TX 自检),若不是能量模式则切过去 */
    if (ld2420_cmd_read_version(dev))
    {
        ld2420_cmd_status_t st = wait_cmd_done(dev, 2000);
        if (st == LD2420_CMD_OK)
            ESP_LOGI(TAG, "firmware version: %s (TX path OK)", ld2420_fw_version(dev));
        else
            ESP_LOGW(TAG, "read version: no ACK - continuing");
    }

    if (!s_stop && s_frame_kind != 1)
    {
        ESP_LOGI(TAG, "switching to ENERGY mode (persisted in module)...");
        bool ok = config_set_energy_mode(dev);
        int64_t w0 = esp_timer_get_time();
        while (!s_stop && s_frame_kind != 1 &&
               (esp_timer_get_time() - w0) / 1000 < RADAR_ENERGY_WAIT_MS)
        {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        if (s_frame_kind == 1)
            ESP_LOGI(TAG, "energy mode active, energy frames flowing");
        else
            ESP_LOGW(TAG, "energy mode switch %s, but no energy frame in %d ms (still kind=%d)",
                     ok ? "sent OK" : "FAILED", RADAR_ENERGY_WAIT_MS, s_frame_kind);
    }
    else
    {
        ESP_LOGI(TAG, "module already in energy mode");
    }

    /* ── 阶段3: 稳态。优先处理校准/撤销/出厂操作;
     *    数据中断 >10s 发一次 exit-config 自愈(间隔 >=15s), <1s 才判恢复(迟滞)。 */
    int64_t last_recovery_us = 0;
    int64_t last_status_us = esp_timer_get_time();
    while (!s_stop)
    {
        vTaskDelay(pdMS_TO_TICKS(200));
        if (s_pending_op != SENSOR_RADAR_OP_NONE)
        {
            radar_process_op();
            continue;
        }
        if (s_cal_busy)
            continue;

        uint32_t age = ld2420_data_age_ms(dev);
        int64_t now_us = esp_timer_get_time();
        if (age > RADAR_DATA_LOST_MS)
        {
            s_ready = false;
            if (now_us - last_recovery_us > (int64_t)RADAR_RECOVERY_GAP_MS * 1000)
            {
                last_recovery_us = now_us;
                ESP_LOGW(TAG, "no data for %lu ms - sending exit-config recovery "
                              "(or power-cycle the module)", (unsigned long)age);
                ld2420_cmd_exit_config(dev);
            }
        }
        else
        {
            if (age < RADAR_DATA_BACK_MS)
                s_ready = true;
            if (now_us - last_status_us >= 5000000)
            {
                last_status_us = now_us;
                ESP_LOGI(TAG, "status: present=%d state=%d raw=%d ratio=%u%% dist=%u cm age=%lu ms kind=%d fw=%s",
                         (int)ld2420_present(dev), (int)ld2420_last_active_state(dev),
                         (int)ld2420_state(dev), (unsigned)ld2420_presence_ratio(dev),
                         (unsigned)ld2420_distance_cm(dev), (unsigned long)age,
                         s_frame_kind, ld2420_fw_version(dev));
            }
        }
    }

    s_ready = false;
    s_frame_kind = 0;
    s_task = NULL;
    vTaskDelete(NULL);
}

/* ==================== 对外接口 ==================== */

/**
 * @brief 启动雷达(初始化 ld2420_esp32 + 起引导任务)
 * @param cfg 配置(引脚/波特率/回调)
 * @return ESP_OK 成功; ESP_ERR_INVALID_ARG cfg 为空; ESP_ERR_INVALID_STATE 已启动;
 *         ESP_ERR_NO_MEM 任务创建失败
 * @note 非阻塞: 上电引导在 radar_task 里做
 */
esp_err_t sensor_radar_init(const sensor_radar_config_t *cfg)
{
    if (!cfg)
        return ESP_ERR_INVALID_ARG;
    if (s_task != NULL)
        return ESP_ERR_INVALID_STATE;

    ld2420_esp32_config_t rcfg = {
        .uart_num = 0, /* C3: UART0, 控制台已走内置 USB */
        .tx_pin = (cfg->tx_pin >= 0) ? cfg->tx_pin : 20,
        .rx_pin = (cfg->rx_pin >= 0) ? cfg->rx_pin : 21,
        .presence_pin = cfg->presence_pin,
        .baud_rate = cfg->baud_rate,
        .on_energy = radar_on_energy,
        .on_debug = radar_on_debug,
        .on_text = radar_on_text,
        .on_presence = radar_on_presence,
    };
    esp_err_t err = ld2420_esp32_init(&rcfg);
    if (err != ESP_OK)
        return err;

    s_cfg = *cfg;
    s_stop = false;
    s_ready = false;
    s_cal_busy = false;
    s_frame_kind = 0;
    s_pending_op = SENSOR_RADAR_OP_NONE;
    s_cal_state = SENSOR_RADAR_CAL_IDLE;
    s_cal_left_s = 0;
    s_cal_total_s = 0;
    s_cal_fail_phase = 0;
    s_task = NULL;
    /* 启动时读取 NVS 中是否已有撤销快照 */
    {
        nvs_handle_t h;
        s_backup_valid = false;
        if (nvs_open(RADAR_CFG_NVS_NS, NVS_READONLY, &h) == ESP_OK)
        {
            size_t len = 0;
            if (nvs_get_blob(h, RADAR_CFG_KEY, NULL, &len) == ESP_OK && len == sizeof(radar_cfg_blob_t))
                s_backup_valid = true;
            nvs_close(h);
        }
    }
    if (xTaskCreate(radar_task, "radar_init", RADAR_TASK_STACK, NULL,
                    RADAR_TASK_PRIO, &s_task) != pdPASS)
    {
        ld2420_esp32_deinit();
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/**
 * @brief 停止雷达并反初始化 UART/引脚
 * @note 先置 s_stop 让任务自行退出(最多等 3s), 超时则强删任务; 之后可再次 init
 */
void sensor_radar_deinit(void)
{
    TaskHandle_t t = s_task;
    if (t == NULL)
        return;

    s_stop = true;
    s_pending_op = SENSOR_RADAR_OP_NONE;
    /* 等待引导任务自行退出(循环里 100~200ms 检查一次 s_stop) */
    int64_t t0 = esp_timer_get_time();
    while (s_task != NULL && (esp_timer_get_time() - t0) / 1000 < 3000)
        vTaskDelay(pdMS_TO_TICKS(50));
    if (s_task != NULL)
    {
        vTaskDelete(t);
        s_task = NULL;
    }
    ld2420_esp32_deinit();
    s_ready = false;
    s_cal_busy = false;
    s_frame_kind = 0;
    s_peak_energy = 0;
    s_peak_gate = 0;
    portENTER_CRITICAL(&s_gate_mux);
    memset((void *)s_gate_energy, 0, sizeof(s_gate_energy));
    memset((void *)s_gate_base, 0, sizeof(s_gate_base));
    portEXIT_CRITICAL(&s_gate_mux);
    s_cal_state = SENSOR_RADAR_CAL_IDLE;
    s_cal_left_s = 0;
    s_cal_total_s = 0;
    s_stop = false;
    ESP_LOGI(TAG, "radar stopped");
}

bool sensor_radar_ready(void)
{
    return s_ready && !s_stop;
}

int sensor_radar_frame_kind(void)
{
    return s_frame_kind;
}

/**
 * @brief 获取实时感应快照(任意上下文只读)
 * @param out 输出结构体; NULL 时忽略
 * @note 未启动/未初始化/校准中都输出全 0(present 恒 false)
 */
void sensor_radar_info(sensor_radar_info_t *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof(*out));
    ld2420_t *dev = ld2420_esp32_get_dev();
    if (!dev || s_stop)
        return;
    out->ready = s_ready;
    out->present = s_cal_busy ? false : ld2420_present(dev);
    out->raw_state = (uint8_t)ld2420_state(dev);
    out->state = out->present ? (uint8_t)ld2420_last_active_state(dev) : 0;
    out->presence_ratio = ld2420_presence_ratio(dev);
    out->distance_cm = ld2420_distance_cm(dev);
    out->peak_energy = s_peak_energy;
    out->peak_gate = s_peak_gate;
    portENTER_CRITICAL(&s_gate_mux);
    memcpy(out->gate_energy, (const void *)s_gate_energy, sizeof(out->gate_energy));
    memcpy(out->gate_base, (const void *)s_gate_base, sizeof(out->gate_base));
    portEXIT_CRITICAL(&s_gate_mux);
    out->data_age_ms = ld2420_data_age_ms(dev);
}

/**
 * @brief 请求执行校准/撤销/恢复出厂
 * @param op      操作类型
 * @param seconds 采集秒数(仅校准有效, 夹到 5..120)
 * @return ESP_OK=已受理; ESP_ERR_INVALID_ARG 非法操作; ESP_ERR_INVALID_STATE 未就绪/忙
 * @note 只置标志, 由 radar_task 串行执行
 */
esp_err_t sensor_radar_request(sensor_radar_op_t op, uint8_t seconds)
{
    if (op == SENSOR_RADAR_OP_NONE || op > SENSOR_RADAR_OP_SET_SENS)
        return ESP_ERR_INVALID_ARG;
    if (!s_task || !s_ready || s_cal_busy || s_stop || s_pending_op != SENSOR_RADAR_OP_NONE)
        return ESP_ERR_INVALID_STATE;
    if (op == SENSOR_RADAR_OP_CALIBRATE)
    {
        if (seconds < 5) seconds = 5;
        if (seconds > 120) seconds = 120;
        s_pending_sec = seconds;
    }
    else if (op == SENSOR_RADAR_OP_SET_RANGE)
    {
        s_pending_sec = (seconds > 2) ? 2 : seconds;
    }
    else if (op == SENSOR_RADAR_OP_SET_SENS)
    {
        s_pending_sec = (seconds > 100) ? 100 : seconds;
    }
    s_pending_op = op;
    return ESP_OK;
}

/**
 * @brief 查询校准/撤销/恢复出厂的实时状态
 * @param out 输出结构体; NULL 时忽略
 */
void sensor_radar_cal_info(sensor_radar_cal_info_t *out)
{
    if (!out)
        return;
    out->state = s_cal_state;
    out->left_s = s_cal_left_s;
    out->total_s = s_cal_total_s;
    out->backup_valid = s_backup_valid;
    out->fail_phase = s_cal_fail_phase;
    out->avg_peak_max = s_cal_avg_peak_max;
}
