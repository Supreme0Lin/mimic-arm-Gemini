/**
 * @file main.c
 * @brief 六轴 STS3215 机械臂驱动系统主程序入口 (ESP32-S3 / ESP-IDF v6.1)
 *
 * 【系统启动分层装配流水线】
 *   Step 1: 初始化片上 NVS 非易失存储（用于读取/保存六轴零点与限位标定参数）
 *   Step 2: 初始化 `sts_bus_hal` 硬件抽象层（绑定 UART1, TX=GPIO17, RX=GPIO18, 115200 bps）
 *   Step 3: 初始化 `sts_protocol` 飞特串行总线协议与事务层（帧组装、Checksum、半双工回显自适应剥离）
 *   Step 4: 初始化 `sts3215_drv` 设备驱动层（STS3215 寄存器映射、遥测换算、同步读写）
 *   Step 5: 初始化 `arm_6dof` 六轴机械臂控制层（安全卸力态启动、同步当前姿态、加载 NVS 标定）
 *   Step 6: 启动后台 FreeRTOS 安全守护与 10Hz 遥测刷新任务
 *   Step 7: 启动 UART0 交互式命令行控制台 (`so101> `)
 */

#include <stdio.h>
#include "nvs_flash.h"
#include "esp_err.h"
#include "esp_log.h"

#include "board_config.h"
#include "sts_bus_hal.h"
#include "sts_protocol.h"
#include "sts3215_drv.h"
#include "arm_6dof.h"
#include "arm_web_server.h"
#include "arm_cli.h"

static const char *TAG = "app_main";

/* 全局静态驱动实例（全程常驻内存，杜绝栈局部变量悬空指针风险） */
static sts_bus_hal_t  s_bus_hal;
static sts_protocol_t s_sts_proto;
static sts3215_drv_t  s_sts3215_drv;
static arm_6dof_t     s_robot_arm;

/**
 * @brief 初始化 ESP32-S3 片上 NVS 分区（若首次分区表变更或满页则自动擦除重建）
 */
static esp_err_t init_nvs_storage(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS 分区需要格式化重建，正在擦除重初始化...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    return err;
}

/**
 * @brief ESP-IDF 应用程序主入口函数
 */
void app_main(void)
{
    printf("\n");
    printf("===================================================================\n");
    printf("  SO-101 6-DOF Robotic Arm Driver & 3D Digital Twin Backend\n");
    printf("  Target: ESP32-S3 | Framework: ESP-IDF v6.1 | Bus: UART1 (17/18)\n");
    printf("===================================================================\n");

    /* Step 1: 初始化 NVS 存储 */
    ESP_ERROR_CHECK(init_nvs_storage());

    /* Step 2: 初始化舵机串口硬件抽象层 (HAL) */
    const sts_hal_config_t hal_cfg = {
        .uart_port           = BOARD_SERVO_UART_PORT,
        .tx_gpio_num         = BOARD_SERVO_TX_GPIO,
        .rx_gpio_num         = BOARD_SERVO_RX_GPIO,
        .baud_rate           = BOARD_SERVO_BAUD_RATE,
        .rx_buf_size         = BOARD_SERVO_RX_BUF_SIZE,
        .tx_buf_size         = BOARD_SERVO_TX_BUF_SIZE,
        .turnaround_delay_us = BOARD_SERVO_TURNAROUND_US,
    };
    ESP_ERROR_CHECK(sts_hal_init(&s_bus_hal, &hal_cfg));

    /* Step 3: 初始化飞特帧协议与事务层 */
    ESP_ERROR_CHECK(sts_proto_init(&s_sts_proto,
                                   &s_bus_hal,
                                   BOARD_PROTO_TIMEOUT_MS,
                                   BOARD_PROTO_MAX_RETRIES,
                                   BOARD_PROTO_EXPECT_WRITE_ACK));

    /* Step 4: 初始化 STS3215 设备驱动层 */
    ESP_ERROR_CHECK(sts3215_init(&s_sts3215_drv, &s_sts_proto));

    /* Step 5: 加载代码硬编码安全限位表并初始化六轴机械臂控制层（默认安全卸力态，从 NVS 仅恢复零点与方向） */
    arm_joint_config_t joints_cfg[ARM_JOINT_COUNT];
    arm_6dof_get_default_config(joints_cfg, NULL);
    joints_cfg[0].min_angle_deg = BOARD_J1_MIN_DEG; joints_cfg[0].max_angle_deg = BOARD_J1_MAX_DEG;
    joints_cfg[1].min_angle_deg = BOARD_J2_MIN_DEG; joints_cfg[1].max_angle_deg = BOARD_J2_MAX_DEG;
    joints_cfg[2].min_angle_deg = BOARD_J3_MIN_DEG; joints_cfg[2].max_angle_deg = BOARD_J3_MAX_DEG;
    joints_cfg[3].min_angle_deg = BOARD_J4_MIN_DEG; joints_cfg[3].max_angle_deg = BOARD_J4_MAX_DEG;
    joints_cfg[4].min_angle_deg = BOARD_J5_MIN_DEG; joints_cfg[4].max_angle_deg = BOARD_J5_MAX_DEG;
    joints_cfg[5].min_angle_deg = BOARD_J6_MIN_DEG; joints_cfg[5].max_angle_deg = BOARD_J6_MAX_DEG;

    ESP_ERROR_CHECK(arm_6dof_init(&s_robot_arm, &s_sts3215_drv, joints_cfg, NULL, true));
    if (!s_robot_arm.state.has_custom_park_pose) {
        const float default_park_pose[ARM_JOINT_COUNT] = {
            BOARD_PARK_J1_DEG, BOARD_PARK_J2_DEG, BOARD_PARK_J3_DEG,
            BOARD_PARK_J4_DEG, BOARD_PARK_J5_DEG, BOARD_PARK_J6_DEG
        };
        arm_6dof_set_park_pose(&s_robot_arm, default_park_pose, false);
    }

    /* Step 6: 启动后台遥测轮询与过温/欠压/250ms防堵转安全守护任务 */
    ESP_ERROR_CHECK(arm_6dof_start_monitor(&s_robot_arm,
                                           BOARD_MONITOR_TASK_PRIO,
                                           BOARD_MONITOR_TASK_STACK));

    /* Step 7: 启动 UART0 交互式命令行控制台 */
    ESP_ERROR_CHECK(arm_cli_start_repl(&s_robot_arm));

    /* Step 8: 异步启动 Wi-Fi (STA + SoftAP 兜底) 与 WebSocket 3D 数字孪生实时服务 */
    const arm_web_server_config_t web_cfg = {
        .default_sta_ssid       = BOARD_WIFI_STA_SSID,
        .default_sta_pass       = BOARD_WIFI_STA_PASS,
        .sta_max_retry          = BOARD_WIFI_STA_MAX_RETRY,
        .ap_ssid                = BOARD_WIFI_AP_SSID,
        .ap_pass                = BOARD_WIFI_AP_PASS,
        .ap_channel             = BOARD_WIFI_AP_CHANNEL,
        .ap_max_conn            = BOARD_WIFI_AP_MAX_CONN,
        .http_port              = BOARD_WEB_SERVER_PORT,
        .ws_broadcast_period_ms = BOARD_WS_BROADCAST_PERIOD_MS,
    };
    esp_err_t web_err = arm_web_server_start(&s_robot_arm, &web_cfg);
    if (web_err != ESP_OK) {
        ESP_LOGW(TAG, "Wi-Fi/WebSocket 服务未启动 (%s)，串口终端仍可正常独立控制机械臂", esp_err_to_name(web_err));
    }

    ESP_LOGI(TAG, "系统启动完毕! 输入 `wifi` 查看 3D 数字孪生连接地址，或 `wifi set <SSID> <密码>` 配网");
}
