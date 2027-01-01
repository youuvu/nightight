/**
 * @file test_light_core.c
 * @brief 测试案例 1: light_core 纯逻辑组件的主机侧单元测试(不需要开发板)
 *
 * 编译运行(见同目录 run.bat / run.sh, 需要主机有 gcc):
 *   gcc -std=c11 -Wall -Wextra -I../../components/light_core/include \
 *       ../../components/light_core/light_core.c test_light_core.c -lm -o test_light_core
 *   ./test_light_core
 *
 * 预期结果: 全部断言通过, 末尾打印 "RESULT: PASS (N checks)" 且退出码为 0
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "light_core.h"

static int s_checks = 0;
static int s_failed = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        s_checks++;                                                          \
        if (!(cond)) {                                                       \
            s_failed++;                                                      \
            printf("  [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);       \
        }                                                                    \
    } while (0)

#define CHECK_EQ(got, want)                                                  \
    do {                                                                     \
        long _g = (long)(got), _w = (long)(want);                            \
        s_checks++;                                                          \
        if (_g != _w) {                                                      \
            s_failed++;                                                      \
            printf("  [FAIL] %s:%d  %s = %ld, 期望 %ld\n", __FILE__, __LINE__, \
                   #got, _g, _w);                                            \
        }                                                                    \
    } while (0)

/* ---------- 色温算法 ---------- */

static void test_ct_apply(void)
{
    printf("[TEST] ct_apply 色温映射\n");
    /* 线性模式: 原值透传 + 越界夹取 */
    CHECK_EQ(lc_ct_apply(0, 0), 0);
    CHECK_EQ(lc_ct_apply(50, 0), 50);
    CHECK_EQ(lc_ct_apply(100, 0), 100);
    CHECK_EQ(lc_ct_apply(-5, 0), 0);
    CHECK_EQ(lc_ct_apply(150, 0), 100);

    /* 宽域模式: 查表 100*(x/100)^1.5 */
    CHECK_EQ(lc_ct_apply(0, 1), 0);
    CHECK_EQ(lc_ct_apply(10, 1), 3);
    CHECK_EQ(lc_ct_apply(25, 1), 12);
    CHECK_EQ(lc_ct_apply(50, 1), 35);
    CHECK_EQ(lc_ct_apply(75, 1), 65);
    CHECK_EQ(lc_ct_apply(100, 1), 100);
    CHECK_EQ(lc_ct_apply(-1, 1), 0);
    CHECK_EQ(lc_ct_apply(101, 1), 100);

    /* 宽域必须单调不减(低色温段压得更低, 高色温段拉宽) */
    int mono = 1;
    for (int i = 1; i <= 100; i++)
    {
        if (lc_ct_apply(i, 1) < lc_ct_apply(i - 1, 1))
            mono = 0;
    }
    CHECK(mono == 1);
}

/* ---------- 日出日落 ---------- */

static int hm2min(int h, int m) { return h * 60 + m; }

static void test_sun_events(void)
{
    printf("[TEST] sun_events 日出日落(北京 39.90N 116.40E)\n");
    int rise = -1, set = -1;

    /* 6 月 21 日(tm_yday=171): 北京约 04:46 日出 / 19:46 日落 */
    lc_sun_events(39.90, 116.40, 171, &rise, &set);
    CHECK(rise >= hm2min(4, 35) && rise <= hm2min(5, 0));
    CHECK(set >= hm2min(19, 35) && set <= hm2min(20, 0));

    /* 12 月 21 日(tm_yday=354): 北京约 07:33 日出 / 16:53 日落 */
    int rise_w = -1, set_w = -1;
    lc_sun_events(39.90, 116.40, 354, &rise_w, &set_w);
    CHECK(rise_w >= hm2min(7, 20) && rise_w <= hm2min(7, 45));
    CHECK(set_w >= hm2min(16, 40) && set_w <= hm2min(17, 5));

    /* 夏天昼长 > 冬天昼长 */
    CHECK((set - rise) > (set_w - rise_w));

    /* 任意日序输出都必须在 0..1439 内(极地也不越界/不产生 NaN) */
    int bad = 0;
    for (int y = 0; y < 365; y += 15)
    {
        int r = -1, s = -1;
        lc_sun_events(89.0, 0.0, y, &r, &s);
        if (r < 0 || r > 1439 || s < 0 || s > 1439)
            bad = 1;
    }
    CHECK(bad == 0);
}

/* ---------- 定时窗口 ---------- */

static void test_timer_window(void)
{
    printf("[TEST] timer_window 定时窗口换算\n");
    int st = 0, en = 0;
    bool cross = false;

    /* 定点 22:00(1320) 无日落锚点: 结束分钟原样传出, 不跨午夜 */
    lc_timer_window(LC_TIMER_POINT, LC_SUN_NONE, 1320, 0, 0, 0, 0, &st, &en, &cross);
    CHECK_EQ(st, 1320);
    CHECK_EQ(en, 0);
    CHECK(!cross);

    /* 时段 22:00 -> 06:00: 跨午夜 */
    lc_timer_window(LC_TIMER_RANGE, LC_SUN_NONE, 1320, 360, 0, 0, 0, &st, &en, &cross);
    CHECK_EQ(st, 1320);
    CHECK_EQ(en, 360);
    CHECK(cross);

    /* 时段 08:00 -> 09:00: 不跨午夜 */
    lc_timer_window(LC_TIMER_RANGE, LC_SUN_NONE, 480, 540, 0, 0, 0, &st, &en, &cross);
    CHECK_EQ(st, 480);
    CHECK_EQ(en, 540);
    CHECK(!cross);

    /* 日出定点偏移 -30 分钟: rise=290(04:50) -> 260(04:20) */
    lc_timer_window(LC_TIMER_POINT, LC_SUN_RISE, 0, 0, -30, 290, 1050, &st, &en, &cross);
    CHECK_EQ(st, 260);
    CHECK(!cross);

    /* 日落定点偏移 +30: set=1050(17:30) -> 1080(18:00) */
    lc_timer_window(LC_TIMER_POINT, LC_SUN_SET, 0, 0, 30, 290, 1050, &st, &en, &cross);
    CHECK_EQ(st, 1080);
    CHECK(!cross);

    /* 白天: 日出 -> 日落 */
    lc_timer_window(LC_TIMER_RANGE, LC_SUN_DAY, 0, 0, 0, 290, 1050, &st, &en, &cross);
    CHECK_EQ(st, 290);
    CHECK_EQ(en, 1050);
    CHECK(!cross);

    /* 夜晚: 日落 -> 次日日出, 必跨午夜 */
    lc_timer_window(LC_TIMER_RANGE, LC_SUN_NIGHT, 0, 0, 0, 290, 1050, &st, &en, &cross);
    CHECK_EQ(st, 1050);
    CHECK_EQ(en, 290);
    CHECK(cross);

    /* 越界夹取: 偏移把开始时间推到 0 点前 / 1439 之后 */
    lc_timer_window(LC_TIMER_POINT, LC_SUN_RISE, 0, 0, -200, 50, 1050, &st, &en, &cross);
    CHECK_EQ(st, 0);
    lc_timer_window(LC_TIMER_POINT, LC_SUN_SET, 0, 0, 200, 290, 1400, &st, &en, &cross);
    CHECK_EQ(st, 1439);
}

/* ---------- 跨午夜时段判断 ---------- */

static void test_minute_in_range(void)
{
    printf("[TEST] minute_in_range 时段判断\n");
    /* 普通区间 [0, 120) */
    CHECK(lc_minute_in_range(0, 0, 120));
    CHECK(lc_minute_in_range(60, 0, 120));
    CHECK(!lc_minute_in_range(120, 0, 120)); /* 右开 */
    /* 跨午夜 [1320, 360): 22:00 - 06:00 */
    CHECK(lc_minute_in_range(1320, 1320, 360));
    CHECK(lc_minute_in_range(1439, 1320, 360));
    CHECK(lc_minute_in_range(0, 1320, 360));
    CHECK(lc_minute_in_range(359, 1320, 360));
    CHECK(!lc_minute_in_range(360, 1320, 360));
    CHECK(!lc_minute_in_range(600, 1320, 360));
    CHECK(!lc_minute_in_range(1319, 1320, 360));
    /* 起止相同视为空区间 */
    CHECK(!lc_minute_in_range(600, 600, 600));
}

/* ---------- 情景预设解析 ---------- */

static void test_scene_presets(void)
{
    printf("[TEST] scene_presets_parse 情景预设解析\n");
    uint8_t b[LC_SCENE_PRESETS], ct[LC_SCENE_PRESETS];

    CHECK(lc_scene_presets_parse("100,70;20,50;70,0;20,20", b, ct));
    CHECK_EQ(b[0], 100); CHECK_EQ(ct[0], 70);
    CHECK_EQ(b[1], 20);  CHECK_EQ(ct[1], 50);
    CHECK_EQ(b[2], 70);  CHECK_EQ(ct[2], 0);
    CHECK_EQ(b[3], 20);  CHECK_EQ(ct[3], 20);

    /* 尾部多一个分号: 视为等价(原实现逐段解析后停在 '\0', 兼容写法) */
    CHECK(lc_scene_presets_parse("100,70;20,50;70,0;20,20;", b, ct));
    CHECK_EQ(b[0], 100); CHECK_EQ(ct[3], 20);

    /* 非法输入必须失败且不改写输出(保留上一次有效值) */
    uint8_t b2[LC_SCENE_PRESETS] = { 1, 2, 3, 4 };
    uint8_t c2[LC_SCENE_PRESETS] = { 5, 6, 7, 8 };
    CHECK(!lc_scene_presets_parse(NULL, b2, c2));
    CHECK(!lc_scene_presets_parse("", b2, c2));
    CHECK(!lc_scene_presets_parse("100,70;20,50;70,0", b2, c2));          /* 只有 3 组 */
    CHECK(!lc_scene_presets_parse("10,70;20,50;70,0;20,20", b2, c2));     /* 亮度 <20 */
    CHECK(!lc_scene_presets_parse("100,70;20,50;70,0;20,101", b2, c2));   /* 色温 >100 */
    CHECK(!lc_scene_presets_parse("abc;20,50;70,0;20,20", b2, c2));       /* 非数字 */
    CHECK_EQ(b2[0], 1); CHECK_EQ(b2[3], 4);
    CHECK_EQ(c2[0], 5); CHECK_EQ(c2[3], 8);
}

int main(void)
{
    printf("===== case1: light_core host unit tests =====\n");
    test_ct_apply();
    test_sun_events();
    test_timer_window();
    test_minute_in_range();
    test_scene_presets();

    if (s_failed == 0)
    {
        printf("RESULT: PASS (%d checks)\n", s_checks);
        return 0;
    }
    printf("RESULT: FAIL (%d/%d checks failed)\n", s_failed, s_checks);
    return 1;
}
