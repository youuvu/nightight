/**
 * @file led_dual.c
 * @brief 双色温 LED 驱动实现(LEDC 双通道 + 软件/硬件渐变 + 呼吸/节拍动画)
 *
 * @par 通道分配(同一低速定时器)
 * CH2 -> GPIO4 正白(冷白), CH3 -> GPIO5 暖白
 *
 * @par 三种驱动路径
 * - 伽马模式: 任务每 10ms 在"逻辑亮度"空间步进, 查 LUT 映射成占空比直写, 视觉均匀
 * - 线性模式: LEDC 硬件 fade 引擎在占空比空间推进, CPU 不参与
 * - 动画场景: 任务按相位算亮度/色温后直写占空比
 *
 * @par 并发约定
 * fade API 非线程安全, 所有 LEDC 操作由 s_lock 串行化;
 * apply_duty()/stop_fades()/apply() 要求"调用方已持有 s_lock"(内部不再加锁)
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/ledc.h"
#include "esp_clk_tree.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"
#include "led_dual.h"

static const char *TAG = "led_dual";

/* 双路 LEDC:同一低速定时器,两个通道
 *   CH2 -> GPIO4 正白
 *   CH3 -> GPIO5 暖白
 */
#define LEDC_TIMER LEDC_TIMER_1
#define LEDC_MODE LEDC_LOW_SPEED_MODE
/* 可调亮度下限: 20% 以下肉眼几乎不可见(0% = 关灯, 渐变过程仍可穿过低占空比) */
#define LED_MIN_BRIGHT 20

#define CH_COOL LEDC_CHANNEL_2 /* 正白 */
#define CH_WARM LEDC_CHANNEL_3 /* 暖白 */
#define GPIO_COOL (4)
#define GPIO_WARM (5)

/* [LOW_POWER] 轻睡眠期间要维持 PWM 时只能用 RC_FAST(约 17.5MHz, 轻睡眠保活) + KEEP_ALIVE:
 * #if CONFIG_PM_ENABLE
 * #define LEDC_CLK_SRC LEDC_USE_RC_FAST_CLK
 * #else
 * #define LEDC_CLK_SRC LEDC_AUTO_CLK
 * #endif
 * 当前硬件版本常插 USB 供电, 未开 PM, 直接用 APB(80MHz, 精确无漂移) */
#define LEDC_CLK_SRC LEDC_AUTO_CLK
/* 高频 PWM 抑制肉眼频闪与手机拍摄条纹; 分辨率按实测时钟在启动时自动选最高可用值 */
#define LEDC_FREQ CONFIG_NIGHT_LIGHT_PWM_FREQ

/* 伽马矫正 LUT: 逻辑亮度 0..100 -> 占空比万分比 0..10000
 * (参考"伽马校正渐变";低亮度段更细腻, 视觉亮度均匀)
 * 软件渐变(伽马模式)每步查这张表, 渐变过程本身沿伽马曲线走。 */
static const uint16_t s_gamma_lut[101] = {
    0, 0, 0, 1, 2, 4, 7, 10, 14, 19,
    25, 32, 40, 50, 60, 72, 85, 100, 116, 133,
    152, 173, 195, 219, 245, 272, 301, 332, 365, 400,
    437, 476, 517, 560, 605, 652, 702, 754, 808, 865,
    923, 985, 1048, 1114, 1183, 1254, 1328, 1404, 1483, 1565,
    1649, 1737, 1826, 1919, 2015, 2113, 2215, 2319, 2426, 2536,
    2650, 2766, 2885, 3008, 3134, 3263, 3395, 3530, 3669, 3811,
    3956, 4105, 4257, 4412, 4571, 4733, 4899, 5068, 5241, 5418,
    5598, 5782, 5969, 6160, 6355, 6554, 6756, 6962, 7172, 7386,
    7604, 7825, 8051, 8280, 8514, 8751, 8993, 9239, 9488, 9742,
    10000};

static uint16_t s_level = 0;            /* 逻辑亮度: 软件渐变=任务实时步进值, 其余=目标值 */
static uint16_t s_ct = 50;              /* 色温 0=纯暖 .. 100=纯正 */
static uint16_t s_base_level = 0;       /* 动画启动前的常态亮度(退出动画时恢复) */
static uint16_t s_base_ct = 50;         /* 动画启动前的常态色温(退出动画时恢复) */
static uint8_t  s_duty_res = 13;        /* 实际占空比分辨率(按实测时钟自动选) */
static uint32_t s_duty_max = 8191;      /* 实际满占空比 = (1<<s_duty_res)-1 */
static uint32_t s_cool_hpoint = 0;      /* 正白通道相位偏移(与暖白交错 180°, 降低浪涌电流/纹波) */
static uint32_t s_cur_warm, s_cur_cool; /* 最近一次下发的占空比计数值 */
static bool s_gamma = true;             /* true=软件渐变(伽马 LUT) false=硬件渐变(线性) */

/* 软件渐变(伽马模式)状态: led_dual_task 在 level 空间步进 + LUT 映射直写 */
static uint16_t s_from_level, s_to_level;
static int64_t s_fade_start_us, s_fade_us;
static bool s_fading; /* 软件渐变进行中(锁内读写) */

/* 硬件渐变(线性模式): LEDC fade 引擎在占空比空间推进, fade 结束 ISR 清位 */
static volatile uint8_t s_fade_bits = 0; /* bit0=暖 bit1=正 */

/* 动画(呼吸/节拍): led_dual_task 每 10ms 按相位推进 亮度/色温 并直写占空比。
 * 正弦 LUT: 0..354° 每 6° 一步, 值 = round(1000*sin), 负值表示下半周 */
static const int16_t s_sin_lut[60] = {
      0,  105,  208,  309,  407,  500,  588,  669,  743,  809,
    866,  914,  951,  978,  995, 1000,  995,  978,  951,  914,
    866,  809,  743,  669,  588,  500,  407,  309,  208,  105,
      0, -105, -208, -309, -407, -500, -588, -669, -743, -809,
   -866, -914, -951, -978, -995,-1000, -995, -978, -951, -914,
   -866, -809, -743, -669, -588, -500, -407, -309, -208, -105,
};

static led_dual_anim_t s_anim = LED_DUAL_ANIM_NONE;
static uint8_t s_anim_speed = 5;
static int64_t s_anim_t0_us = 0;

static SemaphoreHandle_t s_lock = NULL; /* 串行化 LEDC 操作(fade API 非线程安全) */

/**
 * @brief 逻辑亮度换算成单路占空比计数值
 * @param level 逻辑亮度 0..100(>100 按 100 处理)
 * @param cool  true=正白通道(占空比按 s_ct), false=暖白通道(按 100-s_ct)
 * @return 该通道的占空比计数值 0..s_duty_max
 * @note 先算总亮度万分比(伽马模式查 LUT, 线性模式 level*100), 再按色温比例分到两路;
 *       s_ct=100 时正白满、暖白 0, s_ct=0 时暖白满、正白 0
 */
static uint32_t level_to_duty(uint16_t level, bool cool)
{
    if (level > 100)
        level = 100;
    uint32_t permyriad = s_gamma ? s_gamma_lut[level] : (uint32_t)level * 100u;
    uint32_t pct = cool ? (uint32_t)s_ct : (uint32_t)(100 - s_ct);
    uint32_t ch_perm = permyriad * pct / 100u; /* 该路总亮度(万分比), ≤10000 */
    return ch_perm * s_duty_max / 10000u;
}

/**
 * @brief 把 s_cur_warm / s_cur_cool 直写进 LEDC 两路通道并立即生效
 * @note 调用方必须已持有 s_lock
 */
static void apply_duty(void)
{
    /* 参考 Tasmota support_pwm.ino 的 auto-phase: 两路共用同一定时器时
     * 把正白通道脉冲平移半个周期, 避免同一时刻双路 MOSFET 同时翻转,
     * 双色混光时峰值电流与电源纹波/EMI 约减半, 亮度与色温完全不变。 */
    ledc_set_duty(LEDC_MODE, CH_WARM, s_cur_warm);
    ledc_set_duty_with_hpoint(LEDC_MODE, CH_COOL, s_cur_cool, s_cool_hpoint);
    ledc_update_duty(LEDC_MODE, CH_WARM);
    ledc_update_duty(LEDC_MODE, CH_COOL);
}

/**
 * @brief 停掉进行中的渐变(软件 + 硬件)
 * @note 无渐变时为空操作; 调用方必须已持有 s_lock
 */
static void stop_fades(void)
{
    s_fading = false;
    ledc_fade_stop(LEDC_MODE, CH_WARM);
    ledc_fade_stop(LEDC_MODE, CH_COOL);
    s_fade_bits = 0;
}

/**
 * @brief LEDC 硬件渐变结束回调(ISR 上下文)
 * @param param    回调参数(事件类型与通道号)
 * @param user_arg 注册时的用户参数(未使用)
 * @return 恒 false(不需要唤醒某任务)
 * @note 硬件渐变完成时清对应通道的 s_fade_bits 位
 */
static IRAM_ATTR bool fade_end_cb(const ledc_cb_param_t *param, void *user_arg)
{
    (void)user_arg;
    if (param->event == LEDC_FADE_END_EVT)
    {
        if (param->channel == CH_WARM)
            s_fade_bits &= ~(1u << 0);
        else if (param->channel == CH_COOL)
            s_fade_bits &= ~(1u << 1);
    }
    return false;
}

/**
 * @brief 软件渐变引擎 + 动画引擎(10ms 步进)
 * @param arg 未使用
 * @note 伽马模式渐变: 在 level 空间线性插值 -> LUT 映射 -> 直写, 视觉均匀;
 *       呼吸/节拍动画: 按相位算亮度/色温 -> LUT 映射 -> 直写;
 *       硬件渐变期间本任务空转(CPU 不参与), 空闲时 100ms 醒一次给 light sleep 让路
 */
void led_dual_task(void *arg)
{
    (void)arg;
    for (;;)
    {
        if (s_anim != LED_DUAL_ANIM_NONE || s_fading)
        {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (s_anim != LED_DUAL_ANIM_NONE)
            {
                int64_t el = esp_timer_get_time() - s_anim_t0_us;
                int64_t period_us = (s_anim == LED_DUAL_ANIM_BREATH)
                    ? (int64_t)(11 - s_anim_speed) * 1000000    /* (11-speed) 秒 */
                    : (int64_t)(11 - s_anim_speed) * 100000;    /* (11-speed)*100ms */
                uint32_t p1000 = (uint32_t)((el % period_us) * 1000 / period_us); /* 相位 0..999 */
                uint32_t idx = ((uint32_t)((p1000 * 60 + 500) / 1000)) % 60;
                if (s_anim == LED_DUAL_ANIM_BREATH)
                {
                    /* 呼吸: (1-cos)/2 曲线, 亮度 20%->100%->20%(低于 20% 看不见),
                     * 色温反相(暖<->正可见变化) */
                    int32_t c = s_sin_lut[(idx + 15) % 60]; /* cos = sin(θ+90°) */
                    s_level = (uint16_t)(LED_MIN_BRIGHT + ((1000 - c) * (100 - LED_MIN_BRIGHT)) / 1000);
                    s_ct = (uint16_t)((1000 + c) / 20);
                }
                else
                {
                    /* 节拍: 前半周亮满/后半周灭, 色温逐拍交替 正/暖 */
                    s_level = (p1000 < 500) ? 100 : 0;
                    s_ct = (((uint32_t)(el / period_us)) & 1u) ? 0 : 100;
                }
                s_cur_warm = level_to_duty(s_level, false);
                s_cur_cool = level_to_duty(s_level, true);
                apply_duty();
            }
            else if (s_fading) /* 锁内复查: 期间可能已被新请求取消 */
            {
                int64_t el = esp_timer_get_time() - s_fade_start_us;
                int32_t pos = (el >= s_fade_us) ? 1000 : (int32_t)(el * 1000 / s_fade_us);
                if (pos < 0)
                    pos = 0;
                s_level = (uint16_t)(s_from_level + (int32_t)((int32_t)(s_to_level - s_from_level) * pos / 1000));
                s_cur_warm = level_to_duty(s_level, false);
                s_cur_cool = level_to_duty(s_level, true);
                apply_duty();
                if (pos >= 1000)
                    s_fading = false;
            }
            xSemaphoreGive(s_lock);
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        else
        {
            vTaskDelay(pdMS_TO_TICKS(100)); /* 空闲睡长一点, 给 light sleep 让路 */
        }
    }
}

/**
 * @brief 把目标亮度应用到硬件
 * @param level   目标逻辑亮度 0..100
 * @param fade_ms 渐变时长(毫秒; 0 = 立即)
 * @note 调用方必须已持有 s_lock。路径选择:
 *       - 伽马模式或 fade_ms>30s 且 fade_ms>0: 软件渐变(任务沿 LUT 步进, 视觉均匀)
 *       - 线性模式且 fade_ms>0: 硬件 fade 引擎推进, CPU 不参与(实际时长因硬件取整有偏差)
 *       - fade_ms=0: 立即写入
 */
static void apply(uint16_t level, uint32_t fade_ms)
{
    stop_fades();
    /* 长渐变(>30s)恒走软件步进: 硬件 fade 速率在分钟级时长下分辨率不足
     * (线性模式走软件路径时 level 映射仍查伽马 LUT, 高亮度段接近线性, 视觉无感) */
    if ((s_gamma || fade_ms > 30000) && fade_ms > 0)
    {
        s_from_level = s_level; /* 软件渐变期间 s_level 由任务逐步推进 */
        s_to_level = level;
        s_fade_start_us = esp_timer_get_time();
        s_fade_us = (int64_t)fade_ms * 1000;
        if (s_fade_us <= 0)
            s_fade_us = 1;
        s_fading = true;
    }
    else if (fade_ms > 0)
    {
        s_level = level;
        s_cur_warm = level_to_duty(level, false);
        s_cur_cool = level_to_duty(level, true);
        ledc_set_fade_with_time(LEDC_MODE, CH_WARM, s_cur_warm, (int)fade_ms);
        ledc_set_fade_with_time(LEDC_MODE, CH_COOL, s_cur_cool, (int)fade_ms);
        ledc_fade_start(LEDC_MODE, CH_WARM, LEDC_FADE_NO_WAIT);
        ledc_fade_start(LEDC_MODE, CH_COOL, LEDC_FADE_NO_WAIT);
        s_fade_bits = 0x03; /* 双路渐变中(fade 结束 ISR 各清各的位) */
    }
    else
    {
        s_level = level;
        s_cur_warm = level_to_duty(level, false);
        s_cur_cool = level_to_duty(level, true);
        apply_duty();
    }
}

/**
 * @brief 初始化 LEDC 双通道 + 互斥锁 + 渐变引擎 + 驱动任务
 * @note 应用启动调一次; 期间会按实测时钟频率自动选择最高的占空比分辨率
 */
void led_dual_init(void)
{
    /* PWM 频率与占空比分辨率互斥: 按实测时钟源频率选最高可用分辨率。
     * [LOW_POWER] 开启 PM 时 RC_FAST 约 17.5MHz(±7%), 需校准出精确频率:
     *   if (esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_RC_FAST,
     *                                    ESP_CLK_TREE_SRC_FREQ_PRECISION_EXACT, &clk_hz) != ESP_OK || clk_hz == 0)
     *       clk_hz = SOC_CLK_RC_FAST_FREQ_APPROX;
     * 当前 USB 常供电版本用 APB(80MHz 精确), 16kHz 可得 12bit 左右,
     * 20%~100% 亮度区间灰阶细腻且无时钟漂移。 */
    uint32_t clk_hz = 0;
    if (esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_APB,
                                     ESP_CLK_TREE_SRC_FREQ_PRECISION_EXACT, &clk_hz) != ESP_OK || clk_hz == 0)
        clk_hz = 80000000;
    int res = (int)ledc_find_suitable_duty_resolution(clk_hz, LEDC_FREQ);
    if (res > 13) res = 13; /* C3 硬件上限 14bit, 保守留一档余量 */
    if (res < 6)  res = 6;  /* 至少 64 级 */
    s_duty_res = (uint8_t)res;
    s_duty_max = (1u << res) - 1;
    s_cool_hpoint = (s_duty_max + 1u) / 2u; /* 与暖白通道错开 180° */

    ledc_timer_config_t timer = {
        .speed_mode = LEDC_MODE,
        .timer_num = LEDC_TIMER,
        .duty_resolution = s_duty_res,
        .freq_hz = LEDC_FREQ,
        .clk_cfg = LEDC_CLK_SRC,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t ch = {
        .speed_mode = LEDC_MODE,
        .timer_sel = LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
        .flags.output_invert = 0,
        /* [LOW_POWER] 开 PM 且需要轻睡眠保活 PWM 时恢复下一行: */
        /* .sleep_mode = LEDC_SLEEP_MODE_KEEP_ALIVE, */
    };
    ch.channel = CH_COOL;
    ch.gpio_num = GPIO_COOL;
    ch.hpoint = s_cool_hpoint;
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
    ch.channel = CH_WARM;
    ch.gpio_num = GPIO_WARM;
    ch.hpoint = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&ch));

    s_lock = xSemaphoreCreateMutex();

    /* 安装 LEDC 硬件 fade 引擎(占用 LEDC 中断, 装一次) + 注册 fade 结束回调 */
    ESP_ERROR_CHECK(ledc_fade_func_install(0));
    ledc_cbs_t cbs = {.fade_cb = fade_end_cb};
    ledc_cb_register(LEDC_MODE, CH_WARM, &cbs, NULL);
    ledc_cb_register(LEDC_MODE, CH_COOL, &cbs, NULL);

    s_level = 0;
    s_ct = 50;
    s_gamma = true;
    s_fading = false;
    s_fade_bits = 0;
    s_cur_warm = s_cur_cool = 0;
    apply_duty();

    xTaskCreate(led_dual_task, "led_task", 4096, NULL, 3, NULL);
    ESP_LOGI(TAG, "LEDC 就绪: 正白=G%d 暖白=G%d  freq=%dHz clk=%uHz res=%ubit(%u级) 相位交错=%u 亮度=20..100%%",
             GPIO_COOL, GPIO_WARM, LEDC_FREQ, (unsigned)clk_hz,
             (unsigned)s_duty_res, (unsigned)(s_duty_max + 1), (unsigned)s_cool_hpoint);
}

/**
 * @brief 切换调光模式
 * @param on true=软件调光(伽马曲线), false=直接硬件调(线性)
 * @note 不打断进行中的渐变; 空闲时立即按新曲线校正当前占空比
 */
void led_dual_set_gamma(bool on)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_gamma != on)
    {
        s_gamma = on;
        ESP_LOGI(TAG, "调光模式: %s", on ? "软件(伽马曲线)" : "硬件(线性)");
        if (!s_fading && s_fade_bits == 0)
            apply(s_level, 0); /* 当前占空比按新曲线校正; 渐变进行中不打断 */
    }
    xSemaphoreGive(s_lock);
}

/**
 * @brief 设置亮度与色温(会退出动画)
 * @param bright     亮度 0..100(0=关灯; 1..19 钳到 20, 20 以下肉眼几乎不可见)
 * @param color_temp 色温 0=纯暖白 .. 100=纯正白
 * @param fade_ms    渐变时长(毫秒; 0 = 立即)
 */
void led_dual_set(uint8_t bright, uint8_t color_temp, uint32_t fade_ms)
{
    if (bright > 100)
        bright = 100;
    else if (bright > 0 && bright < LED_MIN_BRIGHT)
        bright = LED_MIN_BRIGHT; /* 20% 以下几乎不可见, 统一钳到最小可见亮度 */
    if (color_temp > 100)
        color_temp = 100;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_ct = color_temp;
    s_anim = LED_DUAL_ANIM_NONE; /* 显式 set 即退出动画 */
    s_base_level = bright;
    s_base_ct = color_temp;
    apply(bright, fade_ms);
    xSemaphoreGive(s_lock);
}

/**
 * @brief 关灯(会退出动画)
 * @param fade_ms 渐变时长(毫秒; 0 = 立即)
 */
void led_dual_off(uint32_t fade_ms)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_anim = LED_DUAL_ANIM_NONE; /* 显式 off 即退出动画 */
    s_base_level = 0;
    apply(0, fade_ms);
    xSemaphoreGive(s_lock);
}

/**
 * @brief 启停动画(呼吸/节拍)
 * @param anim  LED_DUAL_ANIM_NONE = 停动画, 其他见 led_dual_anim_t
 * @param speed 速度 1..10(内部夹紧; 越大周期越短)
 * @note 启动新动画会先停掉进行中的渐变
 */
void led_dual_anim(led_dual_anim_t anim, uint8_t speed)
{
    if (speed < 1)
        speed = 1;
    if (speed > 10)
        speed = 10;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (anim != LED_DUAL_ANIM_NONE)
    {
        if (s_anim == LED_DUAL_ANIM_NONE)
        {
            s_base_level = s_level; /* 进入动画前记住常态亮度/色温 */
            s_base_ct = s_ct;
        }
        stop_fades();
        s_anim = anim;
        s_anim_speed = speed;
        s_anim_t0_us = esp_timer_get_time();
    }
    else if (s_anim != LED_DUAL_ANIM_NONE)
    {
        /* 退出动画立刻恢复常态占空比, 避免停在动画最后一帧的亮度/色温
         * (参考 WLED/AmbiSense: 特效退出后回落基础灯态, 调用方无需重复 set) */
        s_anim = LED_DUAL_ANIM_NONE;
        s_level = s_base_level;
        s_ct = s_base_ct;
        s_cur_warm = level_to_duty(s_level, false);
        s_cur_cool = level_to_duty(s_level, true);
        apply_duty();
    }
    xSemaphoreGive(s_lock);
}
