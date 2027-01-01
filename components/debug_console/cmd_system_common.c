/*
 * SPDX-FileCopyrightText: 2023 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
/**
 * @file cmd_system_common.c
 * @brief 串口通用系统命令: version / restart / free / heap / tasks / log_level
 *
 * @par 来源
 * ESP-IDF 例程 examples/system/console/advanced/components/cmd_system/cmd_system_common.c。
 *
 * @par 改动点
 * 与本机 ESP-IDF v6.1 的同名例程逐字节一致, 没有任何逻辑修改;
 * 移植时只是把它放进 debug_console 组件, 由 debug_console.c 调 register_system_common() 注册。
 * 下面标注的两处例程自身瑕疵(restart() 缺少 return、log_level 前缀匹配)也原样保留。
 *
 * @note 原例程声明: This example code is in the Public Domain (or CC0 licensed,
 *       at your option). Unless required by applicable law or agreed to in writing,
 *       this software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
 *       CONDITIONS OF ANY KIND, either express or implied.
 */

#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <inttypes.h>
#include "esp_log.h"
#include "esp_console.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "argtable3/argtable3.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "cmd_system.h"
#include "sdkconfig.h"

#ifdef CONFIG_FREERTOS_USE_STATS_FORMATTING_FUNCTIONS
#define WITH_TASKS_INFO 1
#endif

static const char *TAG = "cmd_system_common";

static void register_free(void);
static void register_heap(void);
static void register_version(void);
static void register_restart(void);
#if WITH_TASKS_INFO
static void register_tasks(void);
#endif
static void register_log_level(void);

/**
 * @brief 注册全部通用系统命令(由 debug_console_init() 调用)
 * @note "tasks" 命令只在 CONFIG_FREERTOS_USE_STATS_FORMATTING_FUNCTIONS 打开时注册,
 *       否则 vTaskList 根本不存在
 */
void register_system_common(void)
{
    register_free();
    register_heap();
    register_version();
    register_restart();
#if WITH_TASKS_INFO
    register_tasks();
#endif
    register_log_level();
}


/* 'version' command */
/**
 * @brief version 命令: 打印 IDF 版本、芯片型号/核数/特性/Flash 容量/芯片版本号
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 成功; 1 读取 Flash 容量失败
 * @note Flash 容量按 MB 打印, 由 esp_flash_get_size(NULL) 取默认芯片
 * @note 型号表是硬编码的 switch, 表里没有的新芯片会打印 "Unknown"
 * @note 失败时的提示没有换行符, 与后续输出会粘在同一行(例程原样保留)
 */
static int get_version(int argc, char **argv)
{
    const char *model;
    esp_chip_info_t info;
    uint32_t flash_size;
    esp_chip_info(&info);

    switch(info.model) {
        case CHIP_ESP32:
            model = "ESP32";
            break;
        case CHIP_ESP32S2:
            model = "ESP32-S2";
            break;
        case CHIP_ESP32S3:
            model = "ESP32-S3";
            break;
        case CHIP_ESP32C3:
            model = "ESP32-C3";
            break;
        case CHIP_ESP32H2:
            model = "ESP32-H2";
            break;
        case CHIP_ESP32C2:
            model = "ESP32-C2";
            break;
        case CHIP_ESP32P4:
            model = "ESP32-P4";
            break;
        case CHIP_ESP32C5:
            model = "ESP32-C5";
            break;
        default:
            model = "Unknown";
            break;
    }

    if(esp_flash_get_size(NULL, &flash_size) != ESP_OK) {
        printf("Get flash size failed");
        return 1;
    }
    printf("IDF Version:%s\r\n", esp_get_idf_version());
    printf("Chip info:\r\n");
    printf("\tmodel:%s\r\n", model);
    printf("\tcores:%d\r\n", info.cores);
    printf("\tfeature:%s%s%s%s%"PRIu32"%s\r\n",
           info.features & CHIP_FEATURE_WIFI_BGN ? "/802.11bgn" : "",
           info.features & CHIP_FEATURE_BLE ? "/BLE" : "",
           info.features & CHIP_FEATURE_BT ? "/BT" : "",
           info.features & CHIP_FEATURE_EMB_FLASH ? "/Embedded-Flash:" : "/External-Flash:",
           flash_size / (1024 * 1024), " MB");
    printf("\trevision number:%d\r\n", info.revision);
    return 0;
}

/** @brief 注册 version 命令(无参数、无 argtable) */
static void register_version(void)
{
    const esp_console_cmd_t cmd = {
        .command = "version",
        .help = "Get version of chip and SDK",
        .hint = NULL,
        .func = &get_version,
    };
    ESP_ERROR_CHECK( esp_console_cmd_register(&cmd) );
}

/** 'restart' command restarts the program */
/**
 * @brief restart 命令: 软件复位芯片
 * @param argc 未使用
 * @param argv 未使用
 * @return 实际不会返回(esp_restart 不返回); 函数体也故意没有写 return
 * @note 例程原样: int 返回值却无 return 语句, 编译器会告警, 但因 esp_restart()
 *       永不返回, 运行时不会真的走到函数末尾
 * @note 复位前不会 flush NVS/日志, 有未保存数据请先 commit
 */
static int restart(int argc, char **argv)
{
    ESP_LOGI(TAG, "Restarting");
    esp_restart();
}

/** @brief 注册 restart 命令 */
static void register_restart(void)
{
    const esp_console_cmd_t cmd = {
        .command = "restart",
        .help = "Software reset of the chip",
        .hint = NULL,
        .func = &restart,
    };
    ESP_ERROR_CHECK( esp_console_cmd_register(&cmd) );
}

/** 'free' command prints available heap memory */
/**
 * @brief free 命令: 打印当前可用的默认堆大小(字节)
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 恒成功
 * @note 这是"此刻"的剩余堆, 不是历史最低水位; 排查是否发生过 OOM 请用 heap 命令
 */
static int free_mem(int argc, char **argv)
{
    printf("%"PRIu32"\n", esp_get_free_heap_size());
    return 0;
}

/** @brief 注册 free 命令 */
static void register_free(void)
{
    const esp_console_cmd_t cmd = {
        .command = "free",
        .help = "Get the current size of free heap memory",
        .hint = NULL,
        .func = &free_mem,
    };
    ESP_ERROR_CHECK( esp_console_cmd_register(&cmd) );
}

/* 'heap' command prints minimum heap size */
/**
 * @brief heap 命令: 打印程序运行以来的"最小空闲堆"(低水位)
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 恒成功
 * @note 取的是 MALLOC_CAP_DEFAULT 历史最低值, 数值持续变小说明存在内存泄漏或
 *       某段峰值占用很高; 排查 OOM 时看这个比看 free 更有意义
 */
static int heap_size(int argc, char **argv)
{
    uint32_t heap_size = heap_caps_get_minimum_free_size(MALLOC_CAP_DEFAULT);
    printf("min heap size: %"PRIu32"\n", heap_size);
    return 0;
}

/** @brief 注册 heap 命令 */
static void register_heap(void)
{
    const esp_console_cmd_t heap_cmd = {
        .command = "heap",
        .help = "Get minimum size of free heap memory that was available during program execution",
        .hint = NULL,
        .func = &heap_size,
    };
    ESP_ERROR_CHECK( esp_console_cmd_register(&heap_cmd) );

}

/** 'tasks' command prints the list of tasks and related information */
#if WITH_TASKS_INFO

/**
 * @brief tasks 命令: 用 vTaskList() 打印全部任务(名称/状态/优先级/栈高水位/编号)
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 成功; 1 分配缓冲区失败
 * @note 每条任务占 40 字节(见 vTaskList 文档的格式), 缓冲按任务数动态 malloc,
 *       打印后立即 free
 * @note 打开 CONFIG_FREERTOS_VTASKLIST_INCLUDE_COREID 时会多一列 Affinity
 * @note 只有在 CONFIG_FREERTOS_USE_STATS_FORMATTING_FUNCTIONS 打开时本函数才会被编译
 * @note HWM 是"历史最小剩余栈", 数值很小意味着该任务栈快溢出
 */
static int tasks_info(int argc, char **argv)
{
    const size_t bytes_per_task = 40; /* see vTaskList description */
    char *task_list_buffer = malloc(uxTaskGetNumberOfTasks() * bytes_per_task);
    if (task_list_buffer == NULL) {
        ESP_LOGE(TAG, "failed to allocate buffer for vTaskList output");
        return 1;
    }
    fputs("Task Name\tStatus\tPrio\tHWM\tTask#", stdout);
#ifdef CONFIG_FREERTOS_VTASKLIST_INCLUDE_COREID
    fputs("\tAffinity", stdout);
#endif
    fputs("\n", stdout);
    vTaskList(task_list_buffer);
    fputs(task_list_buffer, stdout);
    free(task_list_buffer);
    return 0;
}

/** @brief 注册 tasks 命令(仅 WITH_TASKS_INFO 时存在) */
static void register_tasks(void)
{
    const esp_console_cmd_t cmd = {
        .command = "tasks",
        .help = "Get information about running tasks",
        .hint = NULL,
        .func = &tasks_info,
    };
    ESP_ERROR_CHECK( esp_console_cmd_register(&cmd) );
}

#endif // WITH_TASKS_INFO

/** log_level command changes log level via esp_log_level_set */
/**
 * @brief log_level 命令的 argtable 参数表(tag + level)
 * @note 在 register_log_level() 里一次性初始化, 命令执行时由 arg_parse 填入 sval
 */
static struct {
    struct arg_str *tag;
    struct arg_str *level;
    struct arg_end *end;
} log_level_args;

static const char* s_log_level_names[] = {
    "none",
    "error",
    "warn",
    "info",
    "debug",
    "verbose"
};

/**
 * @brief log_level 命令: 为某个 tag(或 "*" 表示全部)设置日志级别
 * @param argc 参数个数
 * @param argv 形如 "log_level <tag|*> <none|error|warn|info|debug|verbose>"
 * @return 0 成功; 1 参数错误、级别名非法, 或超过 CONFIG_LOG_MAXIMUM_LEVEL
 * @note 级别名支持前缀缩写: 用 memcmp 只比较输入长度个字符, 所以 "i"/"in" 都等于 info,
 *       而 "n" 会被识别成 none
 * @note 级别超过 menuconfig 里的 CONFIG_LOG_MAXIMUM_LEVEL 时直接拒绝并提示去改配置,
 *       而不是静默降级
 * @note tag 传 "*" 即可一次性设置所有 tag 的级别(esp_log_level_set 支持通配)
 */
static int log_level(int argc, char **argv)
{
    int nerrors = arg_parse(argc, argv, (void **) &log_level_args);
    if (nerrors != 0) {
        arg_print_errors(stderr, log_level_args.end, argv[0]);
        return 1;
    }
    assert(log_level_args.tag->count == 1);
    assert(log_level_args.level->count == 1);
    const char* tag = log_level_args.tag->sval[0];
    const char* level_str = log_level_args.level->sval[0];
    esp_log_level_t level;
    size_t level_len = strlen(level_str);
    for (level = ESP_LOG_NONE; level <= ESP_LOG_VERBOSE; level++) {
        if (memcmp(level_str, s_log_level_names[level], level_len) == 0) {
            break;
        }
    }
    if (level > ESP_LOG_VERBOSE) {
        printf("Invalid log level '%s', choose from none|error|warn|info|debug|verbose\n", level_str);
        return 1;
    }
    if (level > CONFIG_LOG_MAXIMUM_LEVEL) {
        printf("Can't set log level to %s, max level limited in menuconfig to %s. "
               "Please increase CONFIG_LOG_MAXIMUM_LEVEL in menuconfig.\n",
               s_log_level_names[level], s_log_level_names[CONFIG_LOG_MAXIMUM_LEVEL]);
        return 1;
    }
    esp_log_level_set(tag, level);
    return 0;
}

/** @brief 注册 log_level 命令(带 argtable, 两个位置参数均必填) */
static void register_log_level(void)
{
    log_level_args.tag = arg_str1(NULL, NULL, "<tag|*>", "Log tag to set the level for, or * to set for all tags");
    log_level_args.level = arg_str1(NULL, NULL, "<none|error|warn|info|debug|verbose>", "Log level to set. Abbreviated words are accepted.");
    log_level_args.end = arg_end(2);

    const esp_console_cmd_t cmd = {
        .command = "log_level",
        .help = "Set log level for all tags or a specific tag.",
        .hint = NULL,
        .func = &log_level,
        .argtable = &log_level_args
    };
    ESP_ERROR_CHECK( esp_console_cmd_register(&cmd) );
}
