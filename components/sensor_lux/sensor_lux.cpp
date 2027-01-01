/**
 * @file sensor_lux.cpp
 * @brief 光敏电阻(LDR)环境光 ADC 原始值采集
 *
 * @par 采样方案
 * ADC oneshot 采样 + espp 一阶低通(时间常数 2s),直接输出 0..4095 原始 AD 值。
 * 不再做分段插值换算 lux:阈值设置、亮暗判断与网页实时读数统一用 AD 原始值。
 *
 * @par prime 说明
 * registry 官方 espp 1.3.10 的 SimpleLowpassFilter 没有 prime(),
 * 参考工程是手改 managed_components 补的(依赖重拉会丢);
 * 这里用 protected 成员子类实现等价 prime, 不依赖对第三方组件的修改。
 *
 * @note 本文件只产数据, 不做"该不该亮"的判断(那是 light_ctl 的事);
 *       采样在独立 lux_task 里跑, 读侧只用 sensor_lux_get_raw()。
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"

#include "simple_lowpass_filter.hpp"

#include "sensor_lux.h"

namespace
{

/**
 * @brief 带 prime 的一阶低通
 * @note 官方 espp 1.3.10 无 prime(), 但 prev_output_/prev_time_ 是 protected 成员,
 *       用子类直接补一个等价实现; 好处是不用改 managed_components 里的第三方源码
 *       (改过的话依赖一重拉就丢)
 */
class PrimedLowpassFilter : public espp::SimpleLowpassFilter
{
public:
    using espp::SimpleLowpassFilter::SimpleLowpassFilter;
    /**
     * @brief 把滤波器状态预热到 init_value
     * @param init_value 预热值, 通常取第一个原始样本
     * @note 同时把 prev_time_ 打到当前时刻, 使紧随其后的 update() 的 dt≈0,
     *       于是首帧输出就是原值直通, 而不是从 0 慢慢爬上来(否则会误判为"变暗")
     */
    void prime(float init_value)
    {
        prev_output_ = init_value;
        prev_time_ = esp_timer_get_time();
    }
};

} // namespace

static const char *TAG = "sensor_lux";

/* 光敏电阻 LDR -> ADC_UNIT_1 / CHANNEL_2(C3 的 GPIO2) */
#define LUX_ADC_UNIT ADC_UNIT_1
#define LUX_ADC_CHAN ADC_CHANNEL_2
#define LUX_ATTEN ADC_ATTEN_DB_12 /* 12dB 衰减 = 最宽量程, 光敏分压摆动大必须用它 */
#define LUX_SAMPLE_MS 500         /* 采样周期 5Hz; 与 τ=2s 配合, 阶跃响应约 2~4s 到位 */

/* 一阶低通,时间常数 2s */
static PrimedLowpassFilter s_lpf(espp::SimpleLowpassFilter::Config{2.0f});

/* ADC oneshot 单元句柄, sensor_lux_init() 里创建 */
static adc_oneshot_unit_handle_t s_unit;
/* 跨任务共享: lux_task 写, light_ctl/配网页/米家读。
 * C3 单核 32 位: 对齐 int 读写是单条指令, 天然原子不会撕裂;
 * volatile 防止编译器把 getter 内联进无屏障循环后把值缓存进寄存器。 */
static volatile int s_ad_raw;
/* 是否已用第一个样本预热过低通; init 时清零, 采样任务里只用一次 */
static bool s_primed;

/**
 * @brief 取当前滤波后的 AD 原始值
 * @return 0..4095(已四舍五入); 采样任务还没跑过时为 0
 * @note 无锁读: C3 单核上对齐 int 的读是单条指令, 读到的一定是新旧之一,
 *       不会是撕裂的半个值
 */
int sensor_lux_get_raw(void)
{
    return s_ad_raw;
}

/**
 * @brief 初始化 ADC oneshot 单元与通道, 并把共享读数清零
 * @note 必须在 sensor_lux_task 启动之前调用一次; 内部用 ESP_ERROR_CHECK,
 *       ADC 创建/配置失败会直接 abort(此时整机也不该继续跑)
 * @note 会把 s_ad_raw 重置为 0、s_primed 复位, 因此不支持运行期重复 init:
 *       重复调用会再建一个 ADC 单元(旧句柄泄漏), 读数还会瞬间掉到 0 再跳回真值
 */
void sensor_lux_init(void)
{
    adc_oneshot_unit_init_cfg_t init = {
        .unit_id = LUX_ADC_UNIT,
        .clk_src = ADC_DIGI_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init, &s_unit));

    adc_oneshot_chan_cfg_t cfg = {
        .atten = LUX_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_unit, LUX_ADC_CHAN, &cfg));

    s_primed = false;
    s_ad_raw = 0;
    ESP_LOGI(TAG, "光敏 ADC 就绪: UNIT1 CHAN2 (GPIO2), 直接输出 AD 原始值");
}

/**
 * @brief 采样任务: 每 LUX_SAMPLE_MS(500ms) 读一次 ADC, 低通后发布到 s_ad_raw
 * @param arg 未使用
 * @note 死循环, 永不返回; 由 app_main 用 xTaskCreate 创建(栈 4096, 优先级 3)
 * @note 读取失败走 ESP_ERROR_CHECK 直接 abort, 不会静默跳过采样
 * @note 首个样本只用来 prime 低通(原值直通), 之后才真正做一阶滤波,
 *       所以上电后立刻读到的值就是真实值, 不是从 0 爬升的过渡值
 */
void sensor_lux_task(void *arg)
{
    (void)arg;
    while (1)
    {
        int raw = 0;
        ESP_ERROR_CHECK(adc_oneshot_read(s_unit, LUX_ADC_CHAN, &raw));
        if (!s_primed)
        {
            s_primed = true;
            s_lpf.prime((float)raw); /* 首样本预热: 紧随的 update dt≈0, 原值直通 */
        }
        float filtered = s_lpf.update((float)raw);
        if (filtered < 0.0f) filtered = 0.0f;
        if (filtered > 4095.0f) filtered = 4095.0f;
        s_ad_raw = (int)(filtered + 0.5f);
        vTaskDelay(pdMS_TO_TICKS(LUX_SAMPLE_MS));
    }
}
