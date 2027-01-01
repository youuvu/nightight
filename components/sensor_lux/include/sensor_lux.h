/*
 * sensor_lux —— 光敏电阻(LDR)环境光 ADC 原始值采集
 *
 * ADC oneshot 采样 + espp 一阶低通,直接输出 0..4095 的 AD 原始值,
 * 不做 lux 换算:光强阈值设置与判断统一使用 AD 原始值。
 * 只产数据,不判断"该不该亮"(那是 light_ctl 的事)。
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void sensor_lux_init(void);     /* 配 ADC(应用启动调一次) */
void sensor_lux_task(void *arg);/* 采样任务入口(xTaskCreate 创建) */
int  sensor_lux_get_raw(void);  /* 当前滤波后的 AD 原始值(0..4095,四舍五入) */

#ifdef __cplusplus
}
#endif
