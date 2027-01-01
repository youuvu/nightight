/**
 * @file tests/stubs/time_compat.h
 * @brief 主机侧测试兼容垫片: 旧版 MinGW(mingw.org 32bit) 的 time.h 没有 localtime_r
 * @note 用 gcc -include tests/stubs/time_compat.h 强制包含; 非 MinGW32 下只include <time.h>
 */
#pragma once

#include <time.h>

#if defined(__MINGW32__) && !defined(__MINGW64__)
static inline struct tm *nl_localtime_r(const time_t *t, struct tm *out)
{
    struct tm *p = localtime(t);
    if (p && out)
        *out = *p;
    return out;
}
#define localtime_r nl_localtime_r
#endif
