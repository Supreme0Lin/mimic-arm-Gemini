/**
 * @file esp_log.h
 * @brief 宿主机 (Linux GCC) 离线单元测试专用的日志输出兼容桩头文件
 */

#ifndef HOST_STUB_ESP_LOG_H
#define HOST_STUB_ESP_LOG_H

#include <stdio.h>

#define ESP_LOGI(tag, fmt, ...) printf("[INFO ][%s] " fmt "\n", (tag), ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) printf("[WARN ][%s] " fmt "\n", (tag), ##__VA_ARGS__)
#define ESP_LOGE(tag, fmt, ...) printf("[ERROR][%s] " fmt "\n", (tag), ##__VA_ARGS__)

#endif /* HOST_STUB_ESP_LOG_H */
