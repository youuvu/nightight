/**
 * @file light_core.c
 * @brief 夜灯纯逻辑计算实现(无 ESP-IDF 依赖)
 */
#include "light_core.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/** @brief 双色宽域算法色温修正表(y = 100*(x/100)^1.5, 查表免浮点) */
static const uint8_t s_ct_wide[LC_CT_MAX + 1] = {
    0,0,0,1,1,1,1,2,2,3,3,4,4,5,5,6,6,7,8,8,9,10,10,11,12,12,13,14,15,16,16,17,18,19,20,
    21,22,23,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,39,40,41,42,43,44,45,46,48,49,50,
    51,52,54,55,56,57,59,60,61,62,64,65,66,68,69,70,72,73,74,76,77,78,80,81,83,84,85,87,88,
    90,91,93,94,96,97,99,100
};

uint8_t lc_ct_apply(int ct, uint8_t algo)
{
    if (ct < 0)
        ct = 0;
    if (ct > LC_CT_MAX)
        ct = LC_CT_MAX;
    return algo ? s_ct_wide[ct] : (uint8_t)ct;
}

void lc_sun_events(double lat_deg, double lon_deg, int yday0,
                   int *rise_min, int *set_min)
{
    const double rad = M_PI / 180.0;
    /* 以当地正午近似求太阳赤纬与均时差 */
    double gamma = 2.0 * M_PI / 365.0 * (yday0 + 0.5);
    double eqtime = 229.18 * (0.000075 + 0.001868 * cos(gamma) - 0.032077 * sin(gamma)
                              - 0.014615 * cos(2 * gamma) - 0.040849 * sin(2 * gamma));
    double decl = 0.006918 - 0.399912 * cos(gamma) + 0.070257 * sin(gamma)
                  - 0.006758 * cos(2 * gamma) + 0.000907 * sin(2 * gamma)
                  - 0.002697 * cos(3 * gamma) + 0.00148 * sin(3 * gamma);
    double cos_ha = (cos(90.833 * rad) - sin(lat_deg * rad) * sin(decl)) /
                    (cos(lat_deg * rad) * cos(decl));
    if (cos_ha < -1.0)
        cos_ha = -1.0;
    if (cos_ha > 1.0)
        cos_ha = 1.0;
    double ha_deg = acos(cos_ha) / rad;
    int sunrise_utc = (int)(720.0 - 4.0 * (lon_deg + ha_deg) - eqtime + 0.5);
    int sunset_utc  = (int)(720.0 - 4.0 * (lon_deg - ha_deg) - eqtime + 0.5);
    int rise = sunrise_utc + 480; /* UTC+8 */
    int set  = sunset_utc + 480;
    if (rise_min)
        *rise_min = (rise < 0) ? 0 : ((rise > 1439) ? 1439 : rise);
    if (set_min)
        *set_min = (set < 0) ? 0 : ((set > 1439) ? 1439 : set);
}

void lc_timer_window(uint8_t kind, uint8_t sun_ref, int minute, int minute2,
                     int sun_offset, int rise_min, int set_min,
                     int *start_min, int *end_min, bool *cross)
{
    int st = minute, en = minute2;
    bool cr = false;
    switch (sun_ref)
    {
    case LC_SUN_RISE:  st = rise_min + sun_offset; break;
    case LC_SUN_SET:   st = set_min + sun_offset; break;
    case LC_SUN_DAY:   st = rise_min; en = set_min; break;
    case LC_SUN_NIGHT: st = set_min; en = rise_min; cr = true; break;
    default: break;
    }
    if (kind == LC_TIMER_RANGE && en < st)
        cr = true;
    if (st < 0)
        st = 0;
    if (st > 1439)
        st = 1439;
    if (en < 0)
        en = 0;
    if (en > 1439)
        en = 1439;
    if (start_min)
        *start_min = st;
    if (end_min)
        *end_min = en;
    if (cross)
        *cross = cr;
}

bool lc_minute_in_range(int minute, int start_min, int end_min)
{
    if (start_min == end_min)
        return false;
    if (start_min < end_min)
        return minute >= start_min && minute < end_min;
    return minute >= start_min || minute < end_min; /* 跨午夜 */
}

bool lc_scene_presets_parse(const char *str, uint8_t out_b[LC_SCENE_PRESETS],
                            uint8_t out_ct[LC_SCENE_PRESETS])
{
    if (!str || !*str)
        return false;
    uint8_t nb[LC_SCENE_PRESETS], nct[LC_SCENE_PRESETS];
    int idx = 0;
    const char *p = str;
    while (*p && idx < LC_SCENE_PRESETS)
    {
        char *end;
        long b = strtol(p, &end, 10);
        if (end == p || *end != ',')
            return false;
        long ct = strtol(end + 1, &end, 10);
        if (*end != '\0' && *end != ';')
            return false;
        if (b < LC_SCENE_BRIGHT_MIN || b > LC_SCENE_BRIGHT_MAX || ct < 0 || ct > LC_CT_MAX)
            return false;
        nb[idx] = (uint8_t)b;
        nct[idx] = (uint8_t)ct;
        idx++;
        p = (*end == ';') ? end + 1 : end;
    }
    if (idx != LC_SCENE_PRESETS || *p != '\0')
        return false;
    for (int i = 0; i < LC_SCENE_PRESETS; i++)
    {
        out_b[i] = nb[i];
        out_ct[i] = nct[i];
    }
    return true;
}
