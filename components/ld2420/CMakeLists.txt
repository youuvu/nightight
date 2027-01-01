# LD2420 24GHz 毫米波人体存在雷达驱动组件
#
# 结构说明(便于跨平台移植):
#   src/ld2420.c           —— 平台无关核心驱动(仅依赖标准 C,可直接拷到任何平台:STM32/Arduino/...)
#   include/ld2420.h       —— 核心驱动接口(含端口层定义 ld2420_port_t,4 个回调)
#   src/ld2420_esp32.c     —— ESP-IDF 移植层(普通 UART 驱动 + 独立 FreeRTOS 任务,无 DMA 依赖)
#   include/ld2420_esp32.h —— ESP-IDF 移植层接口
idf_component_register(SRCS "src/ld2420.c" "src/ld2420_esp32.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_uart esp_driver_gpio esp_timer freertos log)
