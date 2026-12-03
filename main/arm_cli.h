/**
 * @file arm_cli.h
 * @brief 六轴机械臂交互式串口命令行终端 (ESP-IDF Console REPL) 接口声明
 *
 * 【功能说明】
 * 基于 ESP-IDF 原生 `console` (linenoise + argtable) 组件，在 UART0 (`idf.py monitor`) 上建立
 * 交互式调试与控制 Shell（支持上下方向键翻阅历史命令、Tab 自动补全命令名、`help` 查看完整帮助）。
 * 既方便前期逐层联调硬件链路、标定零点，也可直接作为上位机（Python/ROS2）的文本控制接口。
 */

#ifndef ARM_CLI_H
#define ARM_CLI_H

#include "esp_err.h"
#include "arm_6dof.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 注册全部机械臂调试与运动控制命令，并启动后台交互式 REPL 终端任务
 *
 * @param[in] arm  已完成初始化的六轴机械臂控制器句柄指针
 * @return ESP_OK 或控制台初始化错误码
 */
esp_err_t arm_cli_start_repl(arm_6dof_t *arm);

#ifdef __cplusplus
}
#endif

#endif /* ARM_CLI_H */
