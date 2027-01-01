# 夜灯工程 —— 顶层 CMake
# ESP32-C3: 光敏 + 毫米波雷达/PIR + 双路 LEDC 双色温灯 + WiFi 配网页 + MQTT + OTA
cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(night_light)
