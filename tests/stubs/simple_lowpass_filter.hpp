/**
 * @file tests/stubs/simple_lowpass_filter.hpp
 * @brief 主机侧测试用 espp::SimpleLowpassFilter 桩
 *
 * 复刻 espp 1.3.10 的一阶低通算法与 protected 成员名(prev_output_/prev_time_),
 * 使被测代码里的 PrimedLowpassFilter::prime() 可以直接编译并验证预热行为。
 * 额外提供 force 控制接口用于测试输出钳位/四舍五入。
 */
#pragma once

#include <cstdint>

#include "esp_timer.h"

namespace espp
{

class SimpleLowpassFilter
{
public:
    struct Config
    {
        float tau;
    };

    explicit SimpleLowpassFilter(Config config) : config_(config) {}
    virtual ~SimpleLowpassFilter() = default;

    float update(float input)
    {
        if (force_enabled)
            return forced_value;

        int64_t now = esp_timer_get_time();
        float dt = (float)(now - prev_time_) / 1000000.0f;
        if (dt < 0.0f)
            dt = 0.0f;
        float alpha = dt / (config_.tau + dt);
        prev_output_ += alpha * (input - prev_output_);
        prev_time_ = now;
        return prev_output_;
    }

    /* 测试控制: 强制 update 返回固定值(验证钳位/取整) */
    static inline bool force_enabled = false;
    static inline float forced_value = 0.0f;

    /* 测试查询: 当前内部状态 */
    float peek_output() const { return prev_output_; }
    int64_t peek_time() const { return prev_time_; }

protected:
    Config config_;
    float prev_output_ = 0.0f;
    int64_t prev_time_ = 0;
};

} // namespace espp
