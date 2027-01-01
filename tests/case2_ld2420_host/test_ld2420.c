/**
 * @file test_ld2420.c
 * @brief 测试案例 2: 毫米波雷达 LD2420 驱动的主机侧测试(不需要开发板)
 *
 * 驱动本身不依赖任何平台, 只通过 ld2420_port_t 回调访问串口/时钟/IO;
 * 本测试用"内存串口 + 虚拟时钟 + 虚拟 IO"实现这些回调, 从而在 PC 上直接
 * 验证: 能量帧解析 / 文本行解析 / 帧错误重同步 / 存在去抖 / GPIO 回退 /
 *       命令帧构建 / 应答解析 / 命令超时。
 *
 * 编译运行: 见同目录 run.bat / run.sh
 * 预期结果: 末尾打印 "RESULT: PASS (N checks)" 且退出码为 0
 */
#include <stdio.h>
#include <string.h>

#include "ld2420.h"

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

/* ==================== 虚拟平台(port 实现) ==================== */

#define RB_SIZE 8192

typedef struct
{
    uint8_t tx[512];        /* 驱动写出的字节 */
    int tx_len;
    uint8_t rx[RB_SIZE];    /* 模拟平台接收 FIFO */
    int rx_head, rx_tail;
    uint32_t now_ms;        /* 虚拟时钟 */
    int io_level;           /* 虚拟存在输出 IO */
} fake_env_t;

static fake_env_t g_env;

static void env_reset(void)
{
    memset(&g_env, 0, sizeof(g_env));
    g_env.now_ms = 10000; /* 从 10s 起, 避免 0 值边界 */
}

static int fake_uart_write(const uint8_t *data, uint16_t len, void *ctx)
{
    (void)ctx;
    for (int i = 0; i < len && g_env.tx_len < (int)sizeof(g_env.tx); i++)
        g_env.tx[g_env.tx_len++] = data[i];
    return len;
}

static int fake_uart_read(uint8_t *buf, uint16_t max_len, void *ctx)
{
    (void)ctx;
    int n = 0;
    while (n < max_len && g_env.rx_head != g_env.rx_tail)
    {
        buf[n++] = g_env.rx[g_env.rx_head];
        g_env.rx_head = (g_env.rx_head + 1) % RB_SIZE;
    }
    return n;
}

static uint32_t fake_now_ms(void *ctx)
{
    (void)ctx;
    return g_env.now_ms;
}

static int fake_read_presence_io(void *ctx)
{
    (void)ctx;
    return g_env.io_level;
}

/* 回调计数 */
static int g_energy_cb, g_text_cb, g_presence_cb, g_cmd_done_cb;
static bool g_last_presence;
static ld2420_cmd_status_t g_last_cmd_status;
static ld2420_energy_t g_last_energy;

static void on_energy(const ld2420_energy_t *e, void *ctx)
{
    (void)ctx;
    g_energy_cb++;
    g_last_energy = *e;
}

static void on_text(const ld2420_text_t *t, void *ctx)
{
    (void)t;
    (void)ctx;
    g_text_cb++;
}

static void on_presence(bool present, void *ctx)
{
    (void)ctx;
    g_presence_cb++;
    g_last_presence = present;
}

static void on_cmd_done(ld2420_cmd_status_t st, void *ctx)
{
    (void)ctx;
    g_cmd_done_cb++;
    g_last_cmd_status = st;
}

/* ==================== 帧构造辅助 ==================== */

/** 构造 45 字节能量帧: F4F3F2F1 + 2 保留 + state + dist(2) + 16门(2B each) + F8F7F6F5 */
static int build_energy_frame(uint8_t *f, uint8_t state, uint16_t dist,
                              const uint16_t gates[16])
{
    static const uint8_t hdr[4] = { 0xF4, 0xF3, 0xF2, 0xF1 };
    static const uint8_t ftr[4] = { 0xF8, 0xF7, 0xF6, 0xF5 };
    memset(f, 0, 45);
    memcpy(f, hdr, 4);
    f[6] = state;
    f[7] = (uint8_t)(dist & 0xFF);
    f[8] = (uint8_t)(dist >> 8);
    for (int i = 0; i < 16; i++)
    {
        f[9 + i * 2] = (uint8_t)(gates[i] & 0xFF);
        f[10 + i * 2] = (uint8_t)(gates[i] >> 8);
    }
    memcpy(&f[41], ftr, 4);
    return 45;
}

/** 构造命令应答帧: FD FC FB FA len(2) cmd(1) status(1) err(2) data(n) 04 03 02 01 */
static int build_ack_frame(uint8_t *f, uint8_t cmd_lo, uint16_t err,
                           const uint8_t *data, int data_len)
{
    static const uint8_t hdr[4] = { 0xFD, 0xFC, 0xFB, 0xFA };
    static const uint8_t ftr[4] = { 0x04, 0x03, 0x02, 0x01 };
    uint16_t len = (uint16_t)(1 + 1 + 2 + data_len);
    int p = 0;
    memcpy(f, hdr, 4); p = 4;
    f[p++] = (uint8_t)(len & 0xFF);
    f[p++] = (uint8_t)(len >> 8);
    f[p++] = cmd_lo;
    f[p++] = 0x01;
    f[p++] = (uint8_t)(err & 0xFF);
    f[p++] = (uint8_t)(err >> 8);
    if (data_len > 0)
    {
        memcpy(&f[p], data, data_len);
        p += data_len;
    }
    memcpy(&f[p], ftr, 4); p += 4;
    return p;
}

/* ==================== 测试项 ==================== */

static ld2420_t g_dev;
static ld2420_port_t g_port;

static void make_dev(bool with_io)
{
    memset(&g_port, 0, sizeof(g_port));
    g_port.uart_write = fake_uart_write;
    g_port.uart_read = fake_uart_read;
    g_port.now_ms = fake_now_ms;
    g_port.read_presence_io = with_io ? fake_read_presence_io : NULL;

    ld2420_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.port = &g_port;
    cfg.on_energy = on_energy;
    cfg.on_text = on_text;
    cfg.on_presence = on_presence;
    cfg.on_cmd_done = on_cmd_done;
    CHECK_EQ(ld2420_init(&g_dev, &cfg), 0);
}

static void test_init_validation(void)
{
    printf("[TEST] init 参数校验\n");
    ld2420_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    CHECK(ld2420_init(NULL, &cfg) != 0);
    CHECK(ld2420_init(&g_dev, NULL) != 0);
    cfg.port = &g_port; /* g_port 在此前 make_dev 中已填好必选回调 */
    CHECK_EQ(ld2420_init(&g_dev, &cfg), 0);
}

static void test_energy_frame(void)
{
    printf("[TEST] 能量帧解析(状态/距离/16 门能量)\n");
    env_reset();
    g_energy_cb = g_text_cb = g_presence_cb = g_cmd_done_cb = 0;
    make_dev(false);

    uint16_t gates[16];
    for (int i = 0; i < 16; i++)
        gates[i] = (uint16_t)(100 + i * 37);
    uint8_t f[45];
    int n = build_energy_frame(f, LD2420_STATE_MOVE, 262, gates);
    CHECK_EQ(n, 45);
    ld2420_feed(&g_dev, f, (uint16_t)n);

    CHECK_EQ(g_energy_cb, 1);
    CHECK_EQ(ld2420_state(&g_dev), LD2420_STATE_MOVE);
    CHECK_EQ(ld2420_distance_cm(&g_dev), 262);
    for (int i = 0; i < 16; i++)
        CHECK_EQ(g_last_energy.energy[i], gates[i]);
    const ld2420_energy_t *e = ld2420_energy(&g_dev);
    CHECK(e != NULL);
    CHECK_EQ(e->distance_cm, 262);

    /* 状态 NONE(无人) 帧 */
    memset(gates, 0, sizeof(gates));
    build_energy_frame(f, LD2420_STATE_NONE, 0, gates);
    ld2420_feed(&g_dev, f, 45);
    CHECK_EQ(g_energy_cb, 2);
    CHECK_EQ(ld2420_state(&g_dev), LD2420_STATE_NONE);
    CHECK_EQ(ld2420_distance_cm(&g_dev), 0);
}

static void test_bad_frame_resync(void)
{
    printf("[TEST] 帧尾错误丢弃 + 噪声后重同步\n");
    env_reset();
    g_energy_cb = 0;
    make_dev(false);

    uint16_t gates[16];
    memset(gates, 0, sizeof(gates));
    uint8_t f[45];
    build_energy_frame(f, LD2420_STATE_MOVE, 100, gates);
    f[44] ^= 0xFF; /* 破坏帧尾 */
    ld2420_feed(&g_dev, f, 45);
    CHECK_EQ(g_energy_cb, 0); /* 帧尾不符, 整帧丢弃 */
    CHECK_EQ(ld2420_state(&g_dev), LD2420_STATE_NONE);

    /* 噪声字节 + 正常帧: 应能重新同步并解析 */
    static const uint8_t noise[] = { 0x00, 0x11, 0xF4, 0x22, 0x33, 0xFD, 0x44 };
    ld2420_feed(&g_dev, noise, (uint16_t)sizeof(noise));
    build_energy_frame(f, LD2420_STATE_STILL, 77, gates);
    ld2420_feed(&g_dev, f, 45);
    CHECK_EQ(g_energy_cb, 1);
    CHECK_EQ(ld2420_state(&g_dev), LD2420_STATE_STILL);
    CHECK_EQ(ld2420_distance_cm(&g_dev), 77);
}

static void test_text_lines(void)
{
    printf("[TEST] 文本模式 ON / Range / OFF\n");
    env_reset();
    g_text_cb = 0;
    make_dev(false);

    const char *r1 = "Range 0150\r\n";
    ld2420_feed(&g_dev, (const uint8_t *)r1, (uint16_t)strlen(r1));
    CHECK_EQ(g_text_cb, 1);
    CHECK_EQ(ld2420_state(&g_dev), LD2420_STATE_MOVE);
    CHECK_EQ(ld2420_distance_cm(&g_dev), 150);

    /* ON 行不带距离: 沿用最近一次 Range 距离 */
    const char *on = "ON\r\n";
    ld2420_feed(&g_dev, (const uint8_t *)on, (uint16_t)strlen(on));
    CHECK_EQ(g_text_cb, 2);
    CHECK_EQ(ld2420_state(&g_dev), LD2420_STATE_STILL);
    CHECK_EQ(ld2420_distance_cm(&g_dev), 150);

    const char *off = "OFF\r\n";
    ld2420_feed(&g_dev, (const uint8_t *)off, (uint16_t)strlen(off));
    CHECK_EQ(g_text_cb, 3);
    CHECK_EQ(ld2420_state(&g_dev), LD2420_STATE_NONE);
    CHECK_EQ(ld2420_distance_cm(&g_dev), 0);

    /* 无法识别的行不更新状态 */
    const char *junk = "Hello\r\n";
    ld2420_feed(&g_dev, (const uint8_t *)junk, (uint16_t)strlen(junk));
    CHECK_EQ(g_text_cb, 3);
}

static void test_presence_debounce(void)
{
    printf("[TEST] 存在状态去抖(3/5 帧确认 + 3s 保持)\n");
    env_reset();
    g_presence_cb = 0;
    make_dev(false);

    uint16_t gates[16];
    memset(gates, 0, sizeof(gates));
    uint8_t f[45];

    /* 先喂 2 帧有人: 不足 3/5, 不应确认 */
    for (int i = 0; i < 2; i++)
    {
        g_env.now_ms += 100;
        build_energy_frame(f, LD2420_STATE_STILL, 200, gates);
        ld2420_feed(&g_dev, f, 45);
        CHECK(!ld2420_present(&g_dev));
    }
    CHECK_EQ(g_presence_cb, 0);

    /* 第 3 帧有人: 达到 3/5 且已过 on 稳定时间 → 确认有人 */
    g_env.now_ms += 100;
    build_energy_frame(f, LD2420_STATE_STILL, 200, gates);
    ld2420_feed(&g_dev, f, 45);
    CHECK(ld2420_present(&g_dev));
    CHECK_EQ(g_presence_cb, 1);
    CHECK(g_last_presence == true);

    /* 喂 5 帧无人, 每帧 100ms(累计 500ms < 3s 保持时间): 仍应判有人 */
    for (int i = 0; i < 5; i++)
    {
        g_env.now_ms += 100;
        build_energy_frame(f, LD2420_STATE_NONE, 0, gates);
        ld2420_feed(&g_dev, f, 45);
    }
    CHECK(ld2420_present(&g_dev));

    /* 继续喂到超过 3s 保持: 转为无人 */
    int guard = 0;
    while (ld2420_present(&g_dev) && guard++ < 60)
    {
        g_env.now_ms += 100;
        build_energy_frame(f, LD2420_STATE_NONE, 0, gates);
        ld2420_feed(&g_dev, f, 45);
    }
    CHECK(!ld2420_present(&g_dev));
    CHECK_EQ(g_presence_cb, 2);
    CHECK(g_last_presence == false);
}

static void test_gpio_fallback(void)
{
    printf("[TEST] 串口无数据时回退存在 IO\n");
    env_reset();
    g_presence_cb = 0;
    make_dev(true);
    g_env.io_level = 1;

    /* 每 100ms 轮询一次 ld2420_update(), 超过 on 稳定时间(300ms)且凑够 3/5 帧后确认有人 */
    for (int i = 0; i < 8; i++)
    {
        g_env.now_ms += 100;
        ld2420_update(&g_dev);
    }
    CHECK(ld2420_present(&g_dev));

    /* IO 拉低超过保持时间 → 无人 */
    g_env.io_level = 0;
    for (int i = 0; i < 40; i++)
    {
        g_env.now_ms += 100;
        ld2420_update(&g_dev);
    }
    CHECK(!ld2420_present(&g_dev));
}

static void test_command_protocol(void)
{
    printf("[TEST] 命令帧构建 / 应答解析(读版本) / 超时\n");
    env_reset();
    g_cmd_done_cb = 0;
    make_dev(false);

    CHECK(ld2420_cmd_read_version(&g_dev));
    ld2420_update(&g_dev); /* 命令状态机 step0: 写出命令帧 */

    static const uint8_t expect_req[12] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01
    };
    CHECK_EQ(g_env.tx_len, 12);
    CHECK(memcmp(g_env.tx, expect_req, 12) == 0);

    /* 喂回读版本应答: cmd=0x00, err=0, data=[ver_len=5][pad=0]"1.6.1" */
    uint8_t data[7] = { 5, 0, '1', '.', '6', '.', '1' };
    uint8_t ack[64];
    int n = build_ack_frame(ack, 0x00, 0, data, 7);
    ld2420_feed(&g_dev, ack, (uint16_t)n);

    CHECK_EQ(g_cmd_done_cb, 1);
    CHECK_EQ(g_last_cmd_status, LD2420_CMD_OK);
    CHECK(strcmp(ld2420_fw_version(&g_dev), "1.6.1") == 0);
    CHECK_EQ(ld2420_cmd_status(&g_dev), LD2420_CMD_OK);

    /* 无应答超时(500ms): 发出后推进虚拟时钟 */
    g_cmd_done_cb = 0;
    CHECK(ld2420_cmd_exit_config(&g_dev));
    ld2420_update(&g_dev);
    g_env.now_ms += 600;
    ld2420_update(&g_dev);
    CHECK_EQ(g_cmd_done_cb, 1);
    CHECK_EQ(g_last_cmd_status, LD2420_CMD_FAIL_TIMEOUT);

    /* 应答错误码非 0 → FAIL_ERROR */
    g_cmd_done_cb = 0;
    CHECK(ld2420_cmd_read_version(&g_dev));
    ld2420_update(&g_dev);
    uint8_t err_ack[32];
    int m = build_ack_frame(err_ack, 0x00, 0x0001, NULL, 0);
    ld2420_feed(&g_dev, err_ack, (uint16_t)m);
    g_env.now_ms += 10;
    ld2420_update(&g_dev);
    CHECK_EQ(g_cmd_done_cb, 1);
    CHECK_EQ(g_last_cmd_status, LD2420_CMD_FAIL_ERROR);
}

int main(void)
{
    printf("===== case2: ld2420 driver host tests =====\n");
    env_reset();
    make_dev(false);
    test_init_validation();
    test_energy_frame();
    test_bad_frame_resync();
    test_text_lines();
    test_presence_debounce();
    test_gpio_fallback();
    test_command_protocol();

    if (s_failed == 0)
    {
        printf("RESULT: PASS (%d checks)\n", s_checks);
        return 0;
    }
    printf("RESULT: FAIL (%d/%d checks failed)\n", s_failed, s_checks);
    return 1;
}
