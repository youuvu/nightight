/*
 * led_dual —— 双色温 LED 驱动(正白 G4 / 暖白 G5)
 *
 * LEDC 双通道 + 双渐变引擎(led_dual_set_gamma 选择):
 *   gamma=1 (软件调光): led_dual_task 在"逻辑亮度"空间步进, 每步查伽马 LUT
 *      (参考"伽马校正渐变3"), 渐变过程视觉亮度均匀
 *   gamma=0 (硬件调光): LEDC 硬件 fade 引擎(ledc_set_fade_with_time),
 *      占空比空间线性推进, CPU 不参与; 实际时长因硬件取整有 ±2 倍以内误差
 *   fade_ms=0 两种模式都是立即生效
 *
 * 上层不关心 LEDC 细节,只调:
 *   led_dual_init()          初始化(应用启动调一次)
 *   led_dual_set_gamma(on)   选调光模式(1=软件/伽马 0=硬件/线性)
 *   led_dual_set(b,ct,ms)    调到目标亮度/色温;ms>0 按模式渐变,否则立即
 *   led_dual_off(ms)         渐灭;ms>0 按模式渐变,否则立即
 *   led_dual_anim(anim,s)    呼吸/节拍动画(led_dual_task 每 10ms 步进驱动);
 *                            任何 led_dual_set/off 调用会自动停止动画
 *   led_dual_task()          软件渐变引擎任务入口(xTaskCreate 创建)
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LED_DUAL_ANIM_NONE = 0,
    LED_DUAL_ANIM_BREATH, /* 呼吸: 亮度平滑 0->满->0, 色温反相(可见颜色变化) */
    LED_DUAL_ANIM_BEAT,   /* 节拍: 方波脉冲, 色温逐拍交替 暖/正 */
} led_dual_anim_t;

/**
 * @brief 初始化双色温 LED 驱动(应用启动时调用一次)
 *
 * 配置 LEDC 双通道(正白 G4 / 暖白 G5)、按实测 APB 时钟选择最高占空比分辨率、
 * 安装硬件 fade 引擎、创建软件渐变任务。初始状态: 亮度 0、色温 50、伽马模式。
 */
void led_dual_init(void);

/**
 * @brief 切换调光模式
 *
 * @param on true=软件渐变(伽马曲线, 视觉均匀) false=硬件渐变(线性, CPU 不参与)
 * @note 渐变进行中调用不打断当前渐变; 空闲时按新曲线重算当前占空比
 */
void led_dual_set_gamma(bool on);

/**
 * @brief 调到目标亮度与色温
 *
 * @param bright     目标亮度 0..100, 其中 1..19 会被钳到 20(20% 以下肉眼不可见), 0 表示灭
 * @param color_temp 目标色温 0..100, 0=纯暖, 100=纯正白, 中间值按比例混合两路
 * @param fade_ms    渐变时长(ms), 0=立即生效; 伽马模式恒走软件步进, 线性模式走硬件 fade
 * @note 调用后自动退出呼吸/节拍动画
 */
void led_dual_set(uint8_t bright, uint8_t color_temp, uint32_t fade_ms);

/**
 * @brief 渐灭 LED(亮度归零)
 *
 * @param fade_ms 渐变时长(ms), 0=立即熄灭
 * @note 调用后自动退出呼吸/节拍动画
 */
void led_dual_off(uint32_t fade_ms);

/**
 * @brief 启动/停止呼吸或节拍动画
 *
 * @param anim  动画类型, LED_DUAL_ANIM_NONE 表示停止
 * @param speed 速度 1(慢)..10(快), 超出范围自动钳位;
 *              呼吸周期 = (11-speed) 秒, 节拍周期 = (11-speed) × 100ms
 * @note 由 led_dual_task 每 10ms 推进; 任何 led_dual_set/led_dual_off 都会自动停止动画
 */
void led_dual_anim(led_dual_anim_t anim, uint8_t speed);

/**
 * @brief 软件渐变/动画引擎任务入口(xTaskCreate 创建, 勿直接调用)
 *
 * @param arg 未使用
 * @note 无动画且无渐变时每 100ms 空转一次, 为轻睡眠让路
 */
void led_dual_task(void *arg);

#ifdef __cplusplus
}
#endif
