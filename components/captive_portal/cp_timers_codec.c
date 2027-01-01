/**
 * @file cp_timers_codec.c
 * @brief 配网组件定时列表编解码(纯字符串处理, 无 ESP-IDF 运行时依赖)
 *
 * 从 captive_portal.c 拆出的独立编译单元: 只依赖 captive_portal.h 里的
 * cp_timer_item_t / cp_timer_list_t 类型与常量, 便于在主机侧单独单元测试。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "captive_portal.h"

/* ---------------- 定时列表紧凑字符串 ---------------- */
/* 新格式: "v2:en,kind,act,act_end,min,min2,days,sun_ref,sun_off,stage;..." (1 分钟粒度)
 * 旧格式: "en,act,min,days;..." (自动迁移为定点任务, 兼容旧网页/API/CLI) */

/**
 * @brief 把定时任务列表序列化成紧凑字符串(1 分钟粒度)
 * @param list    定时列表, 为 NULL 时直接返回
 * @param out     输出缓冲; 为 NULL 或 out_len==0 时直接返回
 * @param out_len 缓冲容量, 建议用 CP_TIMERS_STR_MAX
 * @note 写入前自行钳位: minute/minute2 上限 1439, days 只保留低 7 位(星期位),
 *       sun_ref 超过 CP_SUN_NIGHT 归零, sun_offset 限制在 ±120
 * @note 缓冲不足时在最后一个完整条目处截断并补 '\0', 不会写越界
 * @note 条数超过 CP_MAX_TIMERS 时只输出前 CP_MAX_TIMERS 条
 */
void cp_timers_to_str(const cp_timer_list_t *list, char *out, size_t out_len)
{
    if (!list || !out || out_len == 0)
        return;
    int n = snprintf(out, out_len, "v2:");
    if (n < 0 || (size_t)n >= out_len) {
        out[0] = '\0';
        return;
    }
    size_t pos = (size_t)n;
    uint8_t count = list->count > CP_MAX_TIMERS ? CP_MAX_TIMERS : list->count;
    for (uint8_t i = 0; i < count; i++) {
        const cp_timer_item_t *it = &list->items[i];
        int m = snprintf(out + pos, out_len - pos, "%s%u,%u,%u,%u,%u,%u,%u,%u,%d,%u",
                         i ? ";" : "",
                         it->enable ? 1u : 0u,
                         it->kind == CP_TIMER_RANGE ? 1u : 0u,
                         (unsigned)(it->action <= CP_ACT_MAX ? it->action : CP_ACT_OFF),
                         (unsigned)(it->act_end <= CP_ACT_MAX ? it->act_end : CP_ACT_OFF),
                         (unsigned)(it->minute > 1439 ? 1439 : it->minute),
                         (unsigned)(it->minute2 > 1439 ? 1439 : it->minute2),
                         (unsigned)(it->days & 0x7Fu),
                         (unsigned)(it->sun_ref > CP_SUN_NIGHT ? CP_SUN_NONE : it->sun_ref),
                         (int)(it->sun_offset < -120 ? -120 :
                               (it->sun_offset > 120 ? 120 : it->sun_offset)),
                         it->stage ? 1u : 0u);
        if (m <= 0 || (size_t)m >= out_len - pos)
            break;
        pos += (size_t)m;
    }
    out[pos] = '\0';
}

/**
 * @brief 从 *pp 起解析 fields 个逗号分隔的十进制整数
 * @param pp       输入输出指针: 入参为当前位置, 出参为最后一个字段之后(不含逗号)
 * @param fields   要解析的字段个数
 * @param signed_f 每个字段是否有符号; 为 NULL 时全部按无符号解析
 * @param v        输出数组, 至少 fields 项
 * @return true 解析成功; false 遇到非法字符或缺少逗号
 * @note 只负责切分与转换, 不校验取值区间(区间由 cp_timers_from_str 负责)
 */
static bool cp_parse_fields(const char **pp, int fields, const bool *signed_f, int *v)
{
    const char *p = *pp;
    for (int k = 0; k < fields; k++) {
        char *end = NULL;
        long x = signed_f && signed_f[k] ? strtol(p, &end, 10)
                                         : (long)strtoul(p, &end, 10);
        if (end == p || (k < fields - 1 && *end != ','))
            return false;
        v[k] = (int)x;
        p = end;
        if (k < fields - 1) p++;
    }
    *pp = p;
    return true;
}

/**
 * @brief 解析紧凑字符串为定时列表(同时兼容 v2 与 v1 两种格式)
 * @param str 输入字符串: 带 "v2:" 前缀按 10 字段解析, 否则按旧 4 字段解析并迁移为定点任务
 * @param out 输出列表, 函数入口即 memset 清零
 * @return true 合法(空串也算合法, 表示空列表); false 字段缺失或取值越界
 * @note 最多解析 CP_MAX_TIMERS 条, 超出的部分被静默丢弃(此时返回值仍可能是 true)
 * @note v2 的额外约束: 日出/日落锚点(rise/set)只能用于定点任务,
 *       白天/夜晚(DAY/NIGHT)只能用于时段任务, 不符合即判为非法
 * @note 容忍前端误传的前导/重复分隔符 ';'
 */
bool cp_timers_from_str(const char *str, cp_timer_list_t *out)
{
    if (!str || !out)
        return false;
    memset(out, 0, sizeof(*out));
    bool v2 = (strncmp(str, "v2:", 3) == 0);
    if (v2) str += 3;
    while (*str == ';') str++; /* 容忍前端误传前导分隔符 */
    if (*str == '\0')
        return true; /* 空列表合法 */
    const char *p = str;
    while (*p && out->count < CP_MAX_TIMERS) {
        cp_timer_item_t *it = &out->items[out->count];
        if (v2) {
            const bool sgn[10] = {false,false,false,false,false,false,false,false,true,false};
            int v[10];
            if (!cp_parse_fields(&p, 10, sgn, v) ||
                v[0] > 1 || v[1] > 1 || v[2] > CP_ACT_MAX || v[3] > CP_ACT_MAX ||
                v[4] < 0 || v[4] > 1439 || v[5] < 0 || v[5] > 1439 ||
                v[6] < 0 || v[6] > 127 || v[7] < 0 || v[7] > CP_SUN_NIGHT ||
                v[8] < -120 || v[8] > 120 || v[9] > 1)
                return false;
            /* 合法性: 日出/日落仅定点, 白天/夜晚仅时段 */
            if ((v[1] == CP_TIMER_POINT && v[7] >= CP_SUN_DAY) ||
                (v[1] == CP_TIMER_RANGE && v[7] == CP_SUN_RISE))
                return false;
            it->enable = (uint8_t)v[0];
            it->kind = (uint8_t)v[1];
            it->action = (uint8_t)v[2];
            it->act_end = (uint8_t)v[3];
            it->minute = (uint16_t)v[4];
            it->minute2 = (uint16_t)v[5];
            it->days = (uint8_t)v[6];
            it->sun_ref = (uint8_t)v[7];
            it->sun_offset = (int8_t)v[8];
            it->stage = (uint8_t)v[9];
        } else {
            const bool sgn[4] = {false,false,false,false};
            int v[4];
            if (!cp_parse_fields(&p, 4, sgn, v) ||
                v[0] > 1 || v[1] > 1 || v[2] < 0 || v[2] > 1439 || v[3] < 0 || v[3] > 127)
                return false;
            it->enable = (uint8_t)v[0];
            it->kind = CP_TIMER_POINT;
            it->action = (uint8_t)v[1];
            it->minute = (uint16_t)v[2];
            it->days = (uint8_t)v[3];
        }
        out->count++;
        if (*p == ';') {
            p++;
            while (*p == ';') p++;
        } else if (*p != '\0') {
            return false;
        }
    }
    return *p == '\0';
}
