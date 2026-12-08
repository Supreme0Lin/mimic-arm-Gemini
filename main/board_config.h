/**
 * @file board_config.h
 * @brief ESP32-S3 + 微雪舵机控制板 + 飞特 STS3215 六轴机械臂 硬件板级参数总配置文件
 *
 * 【当前实际硬件连接清单】
 * 1. 六轴舵机链路: 底座 -> 夹爪 依次串联 6 颗飞特 STS3215 (12V 版)，舵机 ID 自下而上为 1 ~ 6 (内部 1000000 bps)
 * 2. 微雪控制板:   A 档 (UART 模式)，12V 独立电源供电，GND 与 ESP32-S3 共地
 * 3. ESP32-S3 端:
 *    - GPIO 17  <---> 微雪舵机控制板 UART 口 TX
 *    - GPIO 18  <---> 微雪舵机控制板 UART 口 RX
 *    - GND      <---> 微雪舵机控制板 UART 口 GND
 *    - UART1 通信波特率: 1000000 bps (1 Mbps 直通飞特舵机总线)
 *    - UART0 (板载 UART/COM Type-C 口): 115200 bps，连接电脑 VS Code `idf.py monitor` 交互终端
 *
 * 【排查贴士】
 * 如果烧录后上电扫描不到舵机，无需改代码重烧，直接在 `idf.py monitor` 终端里输入 `diagnose`，
 * 系统会自动轮询不同波特率 (115200 / 1000000 等) 并利用 ESP32-S3 GPIO 矩阵自动测试交换 GPIO17/18 线序！
 */

#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "driver/uart.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. 舵机控制串口 (UART1) 硬件引脚与通信速率定义
 * ============================================================================ */

/** 使用 ESP32-S3 的硬件 UART1 连接微雪控制板（避免与调试下载口 UART0 冲突） */
#define BOARD_SERVO_UART_PORT           UART_NUM_1

/** ESP32-S3 发送引脚 GPIO 17 (接微雪板 UART 口 TX) */
#define BOARD_SERVO_TX_GPIO             17

/** ESP32-S3 接收引脚 GPIO 18 (接微雪板 UART 口 RX) */
#define BOARD_SERVO_RX_GPIO             18

/** ESP32-S3 与微雪控制板之间的 UART 波特率 (实测直通飞特舵机 1000000 bps) */
#define BOARD_SERVO_BAUD_RATE           1000000U

/** UART 环形缓冲区尺寸（字节） */
#define BOARD_SERVO_RX_BUF_SIZE         1024U
#define BOARD_SERVO_TX_BUF_SIZE         512U

/** 半双工方向切换微秒保护间隔 (us)：1Mbps 下 30us 即可完成约 3 个比特时间的方向切换 */
#define BOARD_SERVO_TURNAROUND_US       30U

/* ============================================================================
 * 2. 协议事务层超时与重试策略定义
 * ============================================================================ */

/** 单帧应答超时时间 (ms)：1Mbps 波特率下回包仅需 <1ms，设 8ms 兼顾极速响应与稳定性 */
#define BOARD_PROTO_TIMEOUT_MS          8U

/** 单播通信偶发校验错误时的自动重试次数 */
#define BOARD_PROTO_MAX_RETRIES         1U

/** 是否等待单播 WRITE 指令的状态回包（若控制板转发完整回包则保持 true；若仅单向转发可在运行时关闭） */
#define BOARD_PROTO_EXPECT_WRITE_ACK    true

/* ============================================================================
 * 3. FreeRTOS 后台安全守护任务配置
 * ============================================================================ */

/** 后台遥测刷新与安全监控任务优先级 */
#define BOARD_MONITOR_TASK_PRIO         5U

/** 后台监控任务栈空间大小 (Bytes) */
#define BOARD_MONITOR_TASK_STACK        4096U

/* ============================================================================
 * 4. 方案 2: 硬编码各关节安全移动角度范围宏 (单位: 度) —— 编译期最高优先级!
 * 说明:
 * - 以下限位直接写死在固件代码中，上电永久生效，**绝不会被 NVS 中的历史旧数据覆盖**。
 * - 如何获取最贴合你这台机械臂的精准数值：
 *   在 `idf.py monitor` 终端输入一次 `measure`，双手将 6 个关节在顺畅范围内左右掰到底，
 *   终端会自动扣除 4.0° 安全缓冲余量并打印出下面这 12 行 `#define` 代码，直接复制替换此处即可！
 * ============================================================================ */
#define BOARD_J1_MIN_DEG               -111.5f   /* J1 底座水平旋转最小角 (真机实测校准) */
#define BOARD_J1_MAX_DEG                117.5f   /* J1 底座水平旋转最大角 */

#define BOARD_J2_MIN_DEG                  3.5f   /* J2 肩部大臂俯仰最小角 (折叠缓冲位) */
#define BOARD_J2_MAX_DEG                207.0f   /* J2 肩部大臂俯仰最大角 */

#define BOARD_J3_MIN_DEG               -162.0f   /* J3 肘部小臂屈伸最小角 (向前展开) */
#define BOARD_J3_MAX_DEG                 -4.0f   /* J3 肘部小臂屈伸最大角 (折叠缓冲位) */

#define BOARD_J4_MIN_DEG               -176.5f   /* J4 腕部俯仰最小角 */
#define BOARD_J4_MAX_DEG                 20.5f   /* J4 腕部俯仰最大角 */

#define BOARD_J5_MIN_DEG                -90.0f   /* J5 腕部旋转最小角 (防缠线安全范围) */
#define BOARD_J5_MAX_DEG                 90.0f   /* J5 腕部旋转最大角 (防缠线安全范围) */

#define BOARD_J6_MIN_DEG                 -3.0f   /* J6 夹爪全闭基准角 */
#define BOARD_J6_MAX_DEG                121.0f   /* J6 夹爪最大张开安全角 */

/* ============================================================================
 * 5. 方案 4: 默认安全折叠停靠位角度宏 (单位: 度)
 * 说明:
 * - 当在终端或网页执行 `park` 时，机械臂会先慢速折叠回该安全重心姿态，停稳落座后再自动关闭全部扭矩。
 * - 如果你在终端用 `calib set_park` 手掰标定过专属停靠位，系统会优先使用你标定的姿势。
 * ============================================================================ */
#define BOARD_PARK_J1_DEG                 0.0f
#define BOARD_PARK_J2_DEG                 3.5f
#define BOARD_PARK_J3_DEG                -4.0f
#define BOARD_PARK_J4_DEG                20.5f
#define BOARD_PARK_J5_DEG                 0.0f
#define BOARD_PARK_J6_DEG                10.0f

/* ============================================================================
 * 6. Wi-Fi 与 WebSocket 3D 数字孪生实时服务配置
 * 说明:
 * - 你既可以直接在下方填入路由器 Wi-Fi 名称与密码，也可以免重烧固件、直接在 `idf.py monitor`
 *   串口终端输入 `wifi set <SSID> <密码>` 动态保存到 NVS 并立即联网！
 * - 若未配置路由器 Wi-Fi 或连接超时 (约 10 秒)，ESP32-S3 会自动开启 SoftAP 热点:
 *   SSID = `SO101-Arm-AP`, 密码 = `12345678`, WebSocket 地址 = `ws://192.168.4.1/ws`
 * ============================================================================ */
#define BOARD_WIFI_STA_SSID             ""
#define BOARD_WIFI_STA_PASS             ""
#define BOARD_WIFI_STA_MAX_RETRY        6U

#define BOARD_WIFI_AP_SSID              "SO101-Arm-AP"
#define BOARD_WIFI_AP_PASS              "12345678"
#define BOARD_WIFI_AP_CHANNEL           1U
#define BOARD_WIFI_AP_MAX_CONN          4U

/** WebSocket 与 HTTP 状态服务端口 (默认 80 -> ws://<ESP32_IP>/ws，若改为 81 则为 ws://<ESP32_IP>:81/ws) */
#define BOARD_WEB_SERVER_PORT           80U

/** 实时状态广播周期 (ms)：100ms = 10Hz 推送 6 轴角度/电压/电流/负载/温度至 3D 数字孪生前端 */
#define BOARD_WS_BROADCAST_PERIOD_MS    100U

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CONFIG_H */
