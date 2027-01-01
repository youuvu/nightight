/**
 * @file tests/stubs/strlcpy_compat.h
 * @brief 主机侧测试兼容垫片: 旧版 MinGW libc 没有 strlcpy
 * @note 用 gcc -include tests/stubs/strlcpy_compat.h 强制包含
 */
#pragma once

#include <stddef.h>
#include <string.h>

static inline size_t nl_strlcpy(char *dst, const char *src, size_t size)
{
    size_t len = strlen(src);
    if (size > 0)
    {
        size_t n = (len >= size) ? size - 1 : len;
        memcpy(dst, src, n);
        dst[n] = '\0';
    }
    return len;
}

#ifndef strlcpy
#define strlcpy nl_strlcpy
#endif
