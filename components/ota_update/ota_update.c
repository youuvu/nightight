/**
 * @file ota_update.c
 * @brief HTTP OTA 升级实现(下载 -> 写非运行分区 -> 校验 -> 切启动分区 -> 重启)
 *
 * @par 失败语义
 * 任一环节失败都 abort 当前 OTA 写入, 运行中的固件与启动分区保持不变, 可直接重试;
 * 失败时回调 s_done_cb 让上层恢复升级期间挂起的资源(BLE/Wi-Fi 省电等)。
 *
 * @par 为什么不用 esp_https_ota()
 * 需要自己控制进度上报、错误文案与"镜像头魔数"提前拦截,
 * 所以走 esp_http_client + esp_ota_* 的手动流程(相应坑见 ota_task 内注释)。
 */
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_http_client.h"
#include "esp_ota_ops.h"
#include "ota_update.h"

static const char *TAG = "ota_update";

#define OTA_BUF_SIZE 4096   /* 单次读写 flash 的块大小; 越大越快, 但占堆也越多 */
#define OTA_TIMEOUT_MS 15000 /* HTTP 读写超时; 弱网下过小会误判"连接失败" */
#define ESP_IMAGE_MAGIC 0xE9 /* esp_image_format.h 里的 ESP_IMAGE_HEADER_MAGIC */

/* 全局升级状态机; 0 值即 IDLE, 因此静态初始化后无需额外复位 */
enum {
    OTA_ST_IDLE = 0,   /* 空闲/上次失败后可再次触发 */
    OTA_ST_DOWNLOADING, /* 任务已起, 正在下载或写 flash */
    OTA_ST_DONE,        /* 校验通过、启动分区已切换, 即将重启 */
    OTA_ST_FAIL,        /* 失败, 原因见 s_fail_reason */
};

/* 当前状态; volatile: 由 ota_update_start/ota_task 写, 网页/BLE 等在其他任务读 */
static volatile int s_state = OTA_ST_IDLE;
/* 下载百分比 0..100; -1 = 长度未知(响应无 Content-Length, 如 chunked) */
static volatile int s_percent = -1;
/* 失败原因文案; 非 FAIL 态恒为空串, 由 set_state() 统一维护 */
static char s_fail_reason[64] = "";
/* 失败回调; 成功路径直接重启, 不会调用它 */
static ota_update_done_cb_t s_done_cb = NULL;

/**
 * @brief 注册"升级结束(失败)"回调
 * @param cb 回调函数, 可为 NULL; 在 ota_task 上下文执行
 * @note 只存指针不加锁: 约定在开始升级之前注册
 */
void ota_update_set_done_cb(ota_update_done_cb_t cb)
{
    s_done_cb = cb;
}

/**
 * @brief 统一更新状态与失败原因
 * @note 调用点只有 ota_update_start 与 ota_task: 前者只在非 DOWNLOADING/DONE 时才
 *       置位, 后者只在任务运行期间置位, 二者不会同时写, 因此不加锁
 * @param st     新的 OTA_ST_xxx
 * @param reason 失败原因; 仅 st==OTA_ST_FAIL 时写入, 其他状态清空
 * @note reason 超过 63 字节会被 snprintf 截断; 传 NULL 时存 "unknown"
 */
static void set_state(int st, const char *reason)
{
    s_state = st;
    if (st == OTA_ST_FAIL)
        snprintf(s_fail_reason, sizeof(s_fail_reason), "%s", reason ? reason : "unknown");
    else
        s_fail_reason[0] = '\0';
}

/**
 * @brief esp_http_client 事件回调: 仅在传输错误时打一条警告
 * @param evt HTTP 客户端事件, 只关心 HTTP_EVENT_ERROR
 * @return 恒 ESP_OK(不中断传输, 错误由后续 read 的返回值统一处理)
 */
static esp_err_t ota_http_event_handler(esp_http_client_event_t *evt)
{
    if (evt->event_id == HTTP_EVENT_ERROR)
        ESP_LOGW(TAG, "HTTP 传输错误事件");
    return ESP_OK;
}

/**
 * @brief 升级任务: 下载 -> 写非运行分区 -> 校验 -> 切启动分区 -> 重启。
 * @param arg strdup() 出来的 URL, 任务结束时自己 free(成功/失败两条路径都 free)
 * @note 任何一步失败: 中止, 当前固件不受影响, 可重试; 失败后回调 s_done_cb
 *       并 vTaskDelete(NULL) 退出, 成功则 1s 后 esp_restart() 永不返回。
 * @note 栈 8KB(见 ota_update_start): http 客户端 + mbedtls 握手占用较大。
 * @note 所有失败都走 goto out, 由 out 段统一做 close/cleanup/free/abort,
 *       注意 ota_started 必须在 esp_ota_end() 后清零 —— 该函数失败时内部
 *       已释放句柄, 再 esp_ota_abort 会二次释放。
 */
static void ota_task(void *arg)
{
    char *url = (char *)arg;
    esp_http_client_handle_t client = NULL;
    esp_ota_handle_t ota_handle = 0;
    bool ota_started = false;
    char *buf = NULL;
    char err_buf[96] = "";
    const char *err_msg = NULL;

    esp_http_client_config_t hcfg = {
        .url = url,
        .timeout_ms = OTA_TIMEOUT_MS,
        .event_handler = ota_http_event_handler,
        .keep_alive_enable = true,
    };
    client = esp_http_client_init(&hcfg);
    if (client == NULL)
    {
        err_msg = "http 初始化失败";
        goto out;
    }

    if (esp_http_client_open(client, 0) != ESP_OK)
    {
        err_msg = "http 连接失败(未连路由器? 地址错误?)";
        goto out;
    }

    /* 关键一步, 之前漏掉导致 OTA 必然失败:
     * esp_http_client_open() 只负责建连 + 发请求, 并不解析响应头。
     * esp_http_client_read() 内部用 response->content_length 判断
     * "还有没有数据可读"; 不 fetch_headers 时它保持初值 0,
     * read() 第一次就返回 0 -> 一个字节都没写进 OTA 分区 ->
     * esp_ota_end() 因 wrote_size==0 报 "不是有效镜像"。
     * (simple_ota_example 用 esp_https_ota() 高级 API, 内部走 perform(),
     *  自动完成 fetch_headers / 状态码检查 / 重定向, 所以不会踩这个坑。) */
    int64_t hdr_len = esp_http_client_fetch_headers(client);
    if (hdr_len < 0)
    {
        err_msg = "读取 HTTP 响应头失败/超时";
        goto out;
    }

    int status = esp_http_client_get_status_code(client);
    if (status != 200)
    {
        /* 手动 open/read 模式不会自动跟随 3xx; 服务器返回错误页时也要在这里拦下,
         * 否则会把 HTML 当固件写进 flash, 最后才报一个含糊的 "校验失败"。*/
        snprintf(err_buf, sizeof(err_buf), "HTTP %d(链接失效/需重定向/无权限)", status);
        err_msg = err_buf;
        goto out;
    }

    int64_t total = esp_http_client_get_content_length(client); /* <=0 = chunked/未知 */
    ESP_LOGI(TAG, "开始下载: %s (HTTP %d, 大小 %" PRId64 " 字节%s)",
             url, status, total, total > 0 ? "" : " [chunked]");

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (part == NULL)
    {
        err_msg = "无 OTA 分区";
        goto out;
    }
    ESP_LOGI(TAG, "写入分区 %s @0x%08" PRIx32 " (容量 %" PRIu32 " 字节)",
             part->label, part->address, part->size);

    if (esp_ota_begin(part, total > 0 ? (size_t)total : OTA_SIZE_UNKNOWN, &ota_handle) != ESP_OK)
    {
        err_msg = "写分区启动失败(空间不足?)";
        goto out;
    }
    ota_started = true;

    buf = malloc(OTA_BUF_SIZE); /* esp_http_client_read 要 char* */
    if (buf == NULL)
    {
        err_msg = "内存不足";
        goto out;
    }

    int64_t got = 0;
    bool magic_checked = false;
    int last_log10 = -1;
    for (;;)
    {
        int r = esp_http_client_read(client, buf, OTA_BUF_SIZE);
        if (r < 0)
        {
            err_msg = "下载中断";
            break;
        }
        if (r == 0)
            break; /* 数据读完 */
        if (!magic_checked)
        {
            magic_checked = true;
            if ((unsigned char)buf[0] != ESP_IMAGE_MAGIC)
            {
                err_msg = "服务器返回的不是固件(可能是 HTML 错误页/空文件)";
                break;
            }
        }
        if (esp_ota_write(ota_handle, buf, (size_t)r) != ESP_OK)
        {
            err_msg = "写 flash 失败";
            break;
        }
        /* 供电临界时连续擦写电流尖峰会叠加, 触发 BOD(C3 阈值 2.51V 已最宽松, 无固件余量)。
         * 写间隙让电源恢复, 代价: 1.4MB 固件多花 ~1s。根治仍需改善供电(5V/2A+ 电源、短线) */
        vTaskDelay(pdMS_TO_TICKS(2));
        got += r;
        if (total > 0)
        {
            int pct = (int)(got * 100 / total);
            if (pct > 100)
                pct = 100;
            s_percent = pct;
            if (pct / 10 != last_log10)
            {
                last_log10 = pct / 10;
                ESP_LOGI(TAG, "下载中 %d%% (%" PRId64 " 字节)", pct, got);
            }
        }
    }

    if (err_msg)
        goto out;
    if (got == 0)
    {
        err_msg = "服务器未返回任何固件数据";
        goto out;
    }
    if (total > 0 && got != total)
    {
        snprintf(err_buf, sizeof(err_buf), "下载不完整(%" PRId64 "/%" PRId64 " 字节)", got, total);
        err_msg = err_buf;
        goto out;
    }

    /* 校验镜像(大小/头/sha256); 失败则启动分区不变 */
    ESP_LOGI(TAG, "下载完成(%" PRId64 " 字节), 校验中...", got);
    if (esp_ota_end(ota_handle) != ESP_OK)
    {
        /* esp_ota_end() 失败时内部已释放句柄, 不要再 abort */
        ota_started = false;
        err_msg = "固件校验失败(非本芯片镜像/SHA256 不符/文件损坏)";
        goto out;
    }
    ota_started = false;
    if (esp_ota_set_boot_partition(part) != ESP_OK)
    {
        err_msg = "设置启动分区失败";
        goto out;
    }

    s_percent = 100;
    set_state(OTA_ST_DONE, NULL);
    ESP_LOGI(TAG, "OTA 升级成功, 1 秒后重启进新固件...");
    esp_http_client_close(client);
    esp_http_client_cleanup(client);
    free(buf);
    free(url);
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();

out:
    if (client)
    {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
    }
    free(buf);
    if (ota_started)
        esp_ota_abort(ota_handle);
    set_state(OTA_ST_FAIL, err_msg ? err_msg : "未知错误");
    ESP_LOGE(TAG, "OTA 失败: %s", s_fail_reason);
    if (s_done_cb)
        s_done_cb(); /* 恢复升级期间挂起的状态(BLE/Wi-Fi 电源等) */
    free(url);
    vTaskDelete(NULL);
}

/**
 * @brief 开始 HTTP OTA 升级(非阻塞, 内部起 ota_task)
 * @param url 固件 .bin 的 HTTP 地址; 不能为 NULL 或空串
 * @return ESP_OK 已受理; ESP_ERR_INVALID_ARG url 非法;
 *         ESP_ERR_INVALID_STATE 已在下载/已下载完待重启; ESP_ERR_NO_MEM strdup 或建任务失败
 * @note 只做参数校验与状态置位, 真正的网络/写 flash 全在 ota_task 里,
 *       所以本函数可在网页请求上下文里直接调用。
 * @note 建任务失败与后续失败一样会调一次 s_done_cb, 保证上层"挂起-恢复"成对。
 */
esp_err_t ota_update_start(const char *url)
{
    if (url == NULL || url[0] == '\0')
        return ESP_ERR_INVALID_ARG;
    if (s_state == OTA_ST_DOWNLOADING || s_state == OTA_ST_DONE)
        return ESP_ERR_INVALID_STATE; /* 升级中/等待重启: 忽略新触发 */

    char *dup = strdup(url);
    if (dup == NULL)
        return ESP_ERR_NO_MEM;
    s_percent = -1;
    set_state(OTA_ST_DOWNLOADING, NULL);
    if (xTaskCreate(ota_task, "ota_task", 8192, dup, 5, NULL) != pdPASS)
    {
        free(dup);
        set_state(OTA_ST_FAIL, "任务创建失败");
        if (s_done_cb)
            s_done_cb();
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "OTA 升级任务已启动: %s", url);
    return ESP_OK;
}

/**
 * @brief 查询是否"升级占用中"(下载中, 或已下载完但还没重启)
 * @return true 处于 DOWNLOADING/DONE
 * @note DONE 也算 busy: 此时新请求会被 ota_update_start 拒绝, 避免重启前被覆盖
 */
bool ota_update_busy(void)
{
    return s_state == OTA_ST_DOWNLOADING || s_state == OTA_ST_DONE;
}

/**
 * @brief 查询下载进度
 * @return 0..100 的百分比; -1 = 尚未开始或长度未知(无 Content-Length, 如 chunked)
 * @note 长度未知时读到结束才会跳成 100, 中间过程不会有数字递增
 */
int ota_update_percent(void)
{
    return s_percent;
}

/**
 * @brief 取当前状态描述
 * @return 静态常量字符串: "idle"/"downloading"/"done"/"fail", 任意上下文可调用
 * @note 只读 s_state 的快照; 与 ota_update_fail_reason() 分开两次读时,
 *       可能读到"状态已变但原因还是旧值"的组合, 展示侧不必强求一致
 */
const char *ota_update_state_str(void)
{
    switch (s_state)
    {
    case OTA_ST_IDLE:        return "idle";
    case OTA_ST_DOWNLOADING: return "downloading";
    case OTA_ST_DONE:        return "done";
    default:                 return "fail";
    }
}

/**
 * @brief 取上次失败原因
 * @return 内部静态缓冲的指针(不是副本), 成功/非失败态为空串
 * @note 返回的指针内容会被下一次 set_state() 覆盖, 需要留存请自行拷贝
 */
const char *ota_update_fail_reason(void)
{
    return s_fail_reason;
}
