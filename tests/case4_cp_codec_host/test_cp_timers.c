/**
 * @file test_cp_timers.c
 * @brief 测试案例 4: 配网组件定时列表编解码(cp_timers_codec.c)主机侧测试
 *
 * 被测文件 components/captive_portal/cp_timers_codec.c 只做字符串处理,
 * 不依赖 WiFi/HTTP/NVS, 所以可以直接在 PC 上编译测试(只需 esp_err.h 桩)。
 *
 * 覆盖: v2 往返一致 / 数值钳位 / v1 旧格式兼容 / 非法输入拒绝 / 缓冲截断安全。
 * 编译运行: 见同目录 run.bat / run.sh
 * 预期结果: 末尾打印 "RESULT: PASS (N checks)" 且退出码为 0
 */
#include <stdio.h>
#include <string.h>

#include "captive_portal.h"

static int s_checks = 0;
static int s_failed = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        s_checks++;                                                        \
        if (!(cond)) {                                                     \
            s_failed++;                                                    \
            printf("  [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);     \
        }                                                                  \
    } while (0)

#define CHECK_EQ(got, want)                                                \
    do {                                                                   \
        long _g = (long)(got), _w = (long)(want);                          \
        s_checks++;                                                        \
        if (_g != _w) {                                                    \
            s_failed++;                                                    \
            printf("  [FAIL] %s:%d  %s = %ld, 期望 %ld\n", __FILE__, __LINE__, \
                   #got, _g, _w);                                          \
        }                                                                  \
    } while (0)

static cp_timer_item_t mk(uint8_t en, uint8_t kind, uint8_t act, uint8_t act_end,
                          uint16_t m1, uint16_t m2, uint8_t days,
                          uint8_t sun_ref, int8_t sun_off, uint8_t stage)
{
    cp_timer_item_t it;
    memset(&it, 0, sizeof(it));
    it.enable = en;
    it.kind = kind;
    it.action = act;
    it.act_end = act_end;
    it.minute = m1;
    it.minute2 = m2;
    it.days = days;
    it.sun_ref = sun_ref;
    it.sun_offset = sun_off;
    it.stage = stage;
    return it;
}

static void test_roundtrip(void)
{
    printf("[TEST] v2 序列化 -> 反序列化 往返一致\n");
    cp_timer_list_t in;
    memset(&in, 0, sizeof(in));
    in.count = 3;
    in.items[0] = mk(1, CP_TIMER_POINT, CP_ACT_ON, CP_ACT_OFF, 1320, 0, 0x7F, CP_SUN_NONE, 0, 0);
    in.items[1] = mk(1, CP_TIMER_RANGE, CP_ACT_OFF, CP_ACT_SCENE_BASE + 7, 1410, 375, 0x1F,
                     CP_SUN_NONE, 0, 0);
    in.items[2] = mk(0, CP_TIMER_POINT, CP_ACT_SCENE_EXIT, CP_ACT_OFF, 450, 0, 0x7F,
                     CP_SUN_RISE, -30, 0);

    char buf[CP_TIMERS_STR_MAX];
    cp_timers_to_str(&in, buf, sizeof(buf));
    CHECK(strncmp(buf, "v2:", 3) == 0);
    CHECK(strstr(buf, "1,0,1,0,1320,0,127,0,0,0") != NULL);

    cp_timer_list_t out;
    CHECK(cp_timers_from_str(buf, &out));
    CHECK_EQ(out.count, 3);
    CHECK(memcmp(out.items, in.items, sizeof(cp_timer_item_t) * 3) == 0);

    /* 空列表: 序列化成 "v2:", 再解析回来 count=0 且合法 */
    cp_timer_list_t empty;
    memset(&empty, 0, sizeof(empty));
    cp_timers_to_str(&empty, buf, sizeof(buf));
    CHECK(strcmp(buf, "v2:") == 0);
    CHECK(cp_timers_from_str(buf, &out));
    CHECK_EQ(out.count, 0);
    CHECK(cp_timers_from_str("", &out));
    CHECK_EQ(out.count, 0);
}

static void test_clamp(void)
{
    printf("[TEST] 序列化数值钳位\n");
    cp_timer_list_t in;
    memset(&in, 0, sizeof(in));
    in.count = 2;
    /* 故意越界的字段: 分钟 >1439 / days 高位 / sun_offset 超 ±120 / action 超上限 / stage 非 0/1 */
    in.items[0] = mk(1, CP_TIMER_POINT, 99, 99, 5000, 5000, 0xFF, 9, 127, 5);
    in.items[1] = mk(1, CP_TIMER_RANGE, CP_ACT_ON, CP_ACT_OFF, 0, 0, 0x7F, CP_SUN_NONE, -128, 0);

    char buf[CP_TIMERS_STR_MAX];
    cp_timers_to_str(&in, buf, sizeof(buf));
    cp_timer_list_t out;
    CHECK(cp_timers_from_str(buf, &out));
    CHECK_EQ(out.count, 2);
    CHECK_EQ(out.items[0].kind, CP_TIMER_POINT);
    CHECK_EQ(out.items[0].action, CP_ACT_OFF);   /* 99 -> 0 */
    CHECK_EQ(out.items[0].minute, 1439);
    CHECK_EQ(out.items[0].minute2, 1439);
    CHECK_EQ(out.items[0].days, 0x7F);           /* 只留低 7 位 */
    CHECK_EQ(out.items[0].sun_ref, CP_SUN_NONE); /* 9 -> 0 */
    CHECK_EQ(out.items[0].sun_offset, 120);
    CHECK_EQ(out.items[0].stage, 1);
    CHECK_EQ(out.items[1].sun_offset, -120);
}

static void test_legacy_v1(void)
{
    printf("[TEST] v1 旧格式解析(自动迁移为定点任务)\n");
    cp_timer_list_t out;
    CHECK(cp_timers_from_str("1,1,1320,127;0,0,360,0", &out));
    CHECK_EQ(out.count, 2);
    CHECK_EQ(out.items[0].enable, 1);
    CHECK_EQ(out.items[0].kind, CP_TIMER_POINT);
    CHECK_EQ(out.items[0].action, 1);
    CHECK_EQ(out.items[0].minute, 1320);
    CHECK_EQ(out.items[0].days, 127);
    CHECK_EQ(out.items[0].act_end, 0);
    CHECK_EQ(out.items[0].sun_ref, 0);
    CHECK_EQ(out.items[1].enable, 0);
    CHECK_EQ(out.items[1].minute, 360);

    /* 容忍前导/重复分隔符 ';' */
    CHECK(cp_timers_from_str(";1,1,1320,127", &out));
    CHECK_EQ(out.count, 1);
    CHECK(cp_timers_from_str("v2:;1,0,1,0,1320,0,127,0,0,0;;", &out));
    CHECK_EQ(out.count, 1);
}

static void test_invalid(void)
{
    printf("[TEST] 非法输入拒绝\n");
    cp_timer_list_t out;
    /* v2 字段数不足 */
    CHECK(!cp_timers_from_str("v2:1,0,1,0,1320,0,127,0,0", &out));
    /* v2 分钟越界 */
    CHECK(!cp_timers_from_str("v2:1,0,1,0,1440,0,127,0,0,0", &out));
    /* v2 action 越界 */
    CHECK(!cp_timers_from_str("v2:1,0,99,0,1320,0,127,0,0,0", &out));
    /* v2 定点任务不能用 白天/夜晚 锚点 */
    CHECK(!cp_timers_from_str("v2:1,0,1,0,1320,0,127,3,0,0", &out));
    /* v2 时段任务不能用 日出 锚点 */
    CHECK(!cp_timers_from_str("v2:1,1,1,0,1320,0,127,1,0,0", &out));
    /* v2 sun_offset 越界 */
    CHECK(!cp_timers_from_str("v2:1,0,1,0,1320,0,127,1,121,0", &out));
    /* v1 字段数不足 / 非数字 / 越界 */
    CHECK(!cp_timers_from_str("1,1,1320", &out));
    CHECK(!cp_timers_from_str("x,1,1320,127", &out));
    CHECK(!cp_timers_from_str("1,1,1440,127", &out));
    /* NULL 入参 */
    CHECK(!cp_timers_from_str(NULL, &out));
    CHECK(!cp_timers_from_str("v2:", NULL));
}

static void test_truncation_safety(void)
{
    printf("[TEST] 输出缓冲不足时截断且不越界\n");
    cp_timer_list_t in;
    memset(&in, 0, sizeof(in));
    in.count = 2;
    in.items[0] = mk(1, CP_TIMER_POINT, CP_ACT_ON, CP_ACT_OFF, 1320, 0, 0x7F, 0, 0, 0);
    in.items[1] = mk(1, CP_TIMER_POINT, CP_ACT_OFF, CP_ACT_OFF, 360, 0, 0x7F, 0, 0, 0);

    char small[16];
    memset(small, 0x55, sizeof(small));
    cp_timers_to_str(&in, small, 12); /* 只给 12 字节容量 */
    CHECK(strlen(small) < 12);        /* 仍在容量内且 NUL 结尾 */
    CHECK(small[12] == 0x55);         /* 容量外未被写越界 */
    CHECK(small[15] == 0x55);

    /* 空缓冲 / NULL 不崩溃 */
    char one = 'X';
    cp_timers_to_str(&in, &one, 1);
    cp_timers_to_str(NULL, small, sizeof(small));
    cp_timers_to_str(&in, NULL, sizeof(small));
    cp_timers_to_str(&in, small, 0);
}

int main(void)
{
    printf("===== case4: cp_timers codec host tests =====\n");
    test_roundtrip();
    test_clamp();
    test_legacy_v1();
    test_invalid();
    test_truncation_safety();

    if (s_failed == 0)
    {
        printf("RESULT: PASS (%d checks)\n", s_checks);
        return 0;
    }
    printf("RESULT: FAIL (%d/%d checks failed)\n", s_failed, s_checks);
    return 1;
}
