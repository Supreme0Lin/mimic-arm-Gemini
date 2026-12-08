/**
 * @file arm_cli.c
 * @brief 六轴机械臂交互式串口命令行终端实现
 *
 * 【内置命令速查表】
 * - `help`                                      : 打印所有支持的命令列表与参数说明
 * - `status`                                    : 立即刷新并以表格形式打印 6 个关节的角度、步数、负载、电压、温度、电流与故障码
 * - `scan [max_id]`                             : 扫描总线上 1~max_id (默认 10) 的在线舵机并读取型号编码
 * - `diagnose`                                  : 全自动排查波特率 (115200/1000000/...) 与 GPIO17/18 正反线序
 * - `baud <rate>`                               : 动态切换 ESP32-S3 UART1 波特率 (如 `baud 115200` 或 `baud 1000000`)
 * - `swap_pins`                                 : 软件一键互换 ESP32-S3 的 TX/RX 引脚映射 (GPIO17 <-> GPIO18)
 * - `torque <on|off> [joint_1_to_6]`            : 开启或关闭全臂（或指定单个关节）扭矩，卸力后可手掰示教
 * - `estop` / `clear_estop`                     : 紧急卸力急停 / 解除急停锁存
 * - `joint <1..6> <deg> [time_ms]`              : 控制单个关节平滑运动到指定角度
 * - `move <j1> <j2> <j3> <j4> <j5> <j6> [ms]`   : 六轴等时同步梯形插补联动到目标角度组合
 * - `home [time_ms]`                            : 平滑回到标定零位姿态 (J1~J5 = 0°)
 * - `grip <0..100> [torque_permille] [time_ms]` : 控制夹爪开合百分比 (0=闭合夹紧, 100=全开) 与最大夹持力
 * - `calib <zero|hw_mid|dir|reset> ...`         : 零点标定保存 NVS / 舵机硬件 2048 中位校准 / 方向反转 / 恢复默认
 * - `reg <r1|r2|w1|w2> <id> <addr> [val]`       : 底层寄存器直接读写工具（支持十进制或 0x 十六进制地址）
 */

#include "arm_cli.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_console.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "arm_web_server.h"

#ifndef CONFIG_ESP_CONSOLE_UART_NUM
#define CONFIG_ESP_CONSOLE_UART_NUM 0
#endif

static const char *TAG = "arm_cli";

/* 保存全局机械臂上下文指针供控制台命令回调使用 */
static arm_6dof_t *s_arm = NULL;

/* ============================================================================
 * 各条控制台命令的具体处理函数实现
 * ============================================================================ */

/**
 * @brief `status` 命令：实时刷新并打印六轴机械臂全景状态表
 */
static int cmd_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    arm_state_snapshot_t snap;
    arm_6dof_refresh_telemetry(s_arm, &snap);

    sts_bus_hal_t *hal = s_arm->servo_drv->proto->hal;

    printf("\n======================== SO-101 六轴机械臂实时状态 ========================\n");
    printf(" 总线配置 : UART%d | TX=GPIO%d, RX=GPIO%d | 波特率=%lu bps\n",
           hal->uart_port, hal->tx_gpio_num, hal->rx_gpio_num, (unsigned long)hal->baud_rate);
    printf(" 系统状态 : 扭矩=%s | 急停锁存=%s | 在线舵机=%u/%u | 平均母线电压=%.2f V | 最高温度=%u C | 防堵转保护=%s(累计%lu次)\n",
           snap.torque_enabled ? "ON (锁力)" : "OFF(卸力可手掰)",
           snap.estop_latched  ? "YES(悬停锁存!)" : "NO",
           snap.online_servo_count,
           ARM_JOINT_COUNT,
           snap.avg_bus_voltage_mv / 1000.0f,
           snap.peak_temperature_c,
           s_arm->safety_cfg.enable_stall_guard ? "ON" : "OFF",
           (unsigned long)snap.stall_event_count);
    printf(" 停靠位角 : [%.1f°, %.1f°, %.1f°, %.1f°, %.1f°, %.1f°] (%s)\n",
           s_arm->park_pose_deg[0], s_arm->park_pose_deg[1], s_arm->park_pose_deg[2],
           s_arm->park_pose_deg[3], s_arm->park_pose_deg[4], s_arm->park_pose_deg[5],
           snap.has_custom_park_pose ? "NVS标定" : "代码硬编码");
    printf("---------------------------------------------------------------------------\n");
    printf(" %-13s | ID | 在线 | 当前角(°) | 目标角(°) | 安全限位[Min,Max] | 原始步 | 零点步 | 负载(%%) | 电压(V) | 温度 | 电流(mA) | 故障\n",
           "关节名称");
    printf("---------------------------------------------------------------------------\n");

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        const arm_joint_config_t *cfg = &s_arm->joints_cfg[i];
        const arm_joint_state_t  *jst = &snap.joints[i];
        const sts3215_telemetry_t *t  = &jst->telemetry;

        if (!t->online) {
            printf(" %-13s | %2u |  NO  |     --    |  %8.2f | [%+6.1f, %+6.1f] |   --   |  %4d  |    --   |   --    |  --  |    --    | OFFLINE\n",
                   cfg->name, cfg->servo_id, jst->target_angle_deg,
                   cfg->min_angle_deg, cfg->max_angle_deg, (int)cfg->zero_offset_steps);
            continue;
        }

        char fault_str[32];
        sts3215_fault_to_string(t->fault_flags, fault_str, sizeof(fault_str));

        printf(" %-13s | %2u | YES  |  %8.2f |  %8.2f | [%+6.1f, %+6.1f] |  %4ld  |  %4d  | %+6.1f%% |  %5.2f  | %2u C |  %6ld  | %s\n",
               cfg->name,
               cfg->servo_id,
               jst->current_angle_deg,
               jst->target_angle_deg,
               cfg->min_angle_deg,
               cfg->max_angle_deg,
               (long)t->position_steps,
               (int)cfg->zero_offset_steps,
               t->load_permille / 10.0f,
               t->voltage_mv / 1000.0f,
               t->temperature_c,
               (long)t->current_ma,
               fault_str);
    }
    printf("===========================================================================\n\n");
    return 0;
}

/**
 * @brief `scan [max_id]` 命令：扫描指定范围内的舵机 ID 并读取硬件型号
 */
static int cmd_scan(int argc, char **argv)
{
    int max_id = 10;
    if (argc >= 2) {
        max_id = atoi(argv[1]);
        if (max_id < 1 || max_id > 253) {
            printf("错误: max_id 范围必须在 1 ~ 253 之间\n");
            return 1;
        }
    }

    sts_bus_hal_t *hal = s_arm->servo_drv->proto->hal;
    printf("正在扫描 UART%d (TX=GPIO%d, RX=GPIO%d, %lu bps) ID 范围 [1 .. %d] ...\n",
           hal->uart_port, hal->tx_gpio_num, hal->rx_gpio_num, (unsigned long)hal->baud_rate, max_id);

    uint8_t found_ids[32];
    size_t found_cnt = 0;
    sts3215_scan_range(s_arm->servo_drv, 1U, (uint8_t)max_id, found_ids, sizeof(found_ids), &found_cnt);

    if (found_cnt == 0) {
        printf("未发现任何在线舵机! 建议:\n");
        printf("  1. 检查微雪控制板 12V 供电是否已开启、跳线帽是否在 A 档、GND 是否共地；\n");
        printf("  2. 输入 `diagnose` 命令让系统自动探测波特率 (115200/1000000) 与 TX/RX 正反线序。\n");
        return 0;
    }

    printf("共发现 %u 颗在线舵机:\n", (unsigned)found_cnt);
    for (size_t i = 0; i < found_cnt && i < sizeof(found_ids); ++i) {
        uint16_t model = 0;
        uint8_t fault = 0;
        esp_err_t err = sts3215_ping_and_read_model(s_arm->servo_drv, found_ids[i], &model, &fault);
        if (err == ESP_OK) {
            printf("  - ID = %u | 硬件型号 = %u %s | 状态码 = 0x%02X\n",
                   found_ids[i],
                   model,
                   (model == STS3215_MODEL_NUMBER) ? "(STS3215)" : "",
                   fault);
        } else {
            printf("  - ID = %u | Ping 成功 (读取型号超时)\n", found_ids[i]);
        }
    }
    return 0;
}

/**
 * @brief `diagnose` 命令：全自动轮询常用波特率与正反引脚映射排查通信故障
 */
static int cmd_diagnose(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    printf("开始执行全链路自动硬件诊断 (测试多种波特率 + 自动翻转 GPIO17/18 测试)...\n");
    sts3215_diag_report_t report;
    esp_err_t err = sts3215_auto_diagnose_bus(s_arm->servo_drv, 6U, true, &report);

    if (err == ESP_OK && report.found_any) {
        printf("\n[诊断成功] 已自动锁定可用通信参数:\n");
        printf("  - 生效波特率 : %lu bps\n", (unsigned long)report.detected_baud);
        printf("  - 生效引脚   : TX=GPIO%d, RX=GPIO%d (%s)\n",
               report.detected_tx_gpio,
               report.detected_rx_gpio,
               report.pins_were_swapped ? "检测到线序相反，已在软件内自动交换!" : "线序无需交换");
        printf("  - 在线舵机数 : %u 颗 (ID:", report.online_count);
        for (uint8_t i = 0; i < report.online_count; ++i) {
            printf(" %u", report.online_ids[i]);
        }
        printf(")\n\n");
        /* 重置 SyncRead 自适应探测位并刷新遥测 */
        s_arm->servo_drv->sync_read_unsupported = false;
        arm_6dof_refresh_telemetry(s_arm, NULL);
        return 0;
    }

    printf("\n[诊断未响应] 所有波特率与正反引脚组合均未收到舵机应答，请逐项检查物理连接:\n");
    printf("  1. 微雪驱动板 12V 直流电源是否插紧上电（仅插 ESP32 的 USB 无法驱动 12V 舵机）；\n");
    printf("  2. 微雪板上的跳线帽是否插在 A 档（UART 模式）；\n");
    printf("  3. ESP32-S3 的 GND 是否与微雪板 UART 口的 GND 可靠连接；\n");
    printf("  4. 底座 1 号舵机的 3Pin 数据线是否插紧到微雪板舵机总线接口。\n\n");
    return 1;
}

/**
 * @brief `baud <rate>` 命令：运行时动态修改 ESP32-S3 UART1 波特率
 */
static int cmd_baud(int argc, char **argv)
{
    if (argc < 2) {
        printf("当前 UART1 波特率: %lu bps\n用法: baud <115200|1000000|500000|250000|57600>\n",
               (unsigned long)s_arm->servo_drv->proto->hal->baud_rate);
        return 0;
    }

    uint32_t new_baud = (uint32_t)strtoul(argv[1], NULL, 10);
    if (new_baud < 9600U || new_baud > 2000000U) {
        printf("错误: 波特率超出合理范围 (9600 ~ 2000000)\n");
        return 1;
    }

    esp_err_t err = sts_hal_set_baudrate(s_arm->servo_drv->proto->hal, new_baud);
    if (err == ESP_OK) {
        s_arm->servo_drv->sync_read_unsupported = false;
        printf("UART1 波特率已切换为 %lu bps\n", (unsigned long)new_baud);
        return 0;
    }
    printf("切换波特率失败: %s\n", esp_err_to_name(err));
    return 1;
}

/**
 * @brief `swap_pins` 命令：利用 GPIO 矩阵互换 TX/RX 引脚
 */
static int cmd_swap_pins(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    esp_err_t err = sts_hal_swap_pins(s_arm->servo_drv->proto->hal);
    if (err == ESP_OK) {
        sts_bus_hal_t *hal = s_arm->servo_drv->proto->hal;
        printf("TX/RX 引脚互换完成: 当前 TX=GPIO%d, RX=GPIO%d\n", hal->tx_gpio_num, hal->rx_gpio_num);
        return 0;
    }
    printf("交换引脚失败: %s\n", esp_err_to_name(err));
    return 1;
}

/**
 * @brief `torque <on|off> [1..6]` 命令：开启或关闭全臂/单轴扭矩
 */
static int cmd_torque(int argc, char **argv)
{
    if (argc < 2) {
        printf("用法: torque <on|off> [关节号 1..6 (省略则控制全臂)]\n");
        return 1;
    }

    bool enable = false;
    if (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0) {
        enable = true;
    } else if (strcmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
        enable = false;
    } else {
        printf("参数错误: 第一个参数请填 on 或 off\n");
        return 1;
    }

    if (argc >= 3) {
        int j = atoi(argv[2]);
        if (j < 1 || j > 6) {
            printf("关节号必须在 1 ~ 6 之间\n");
            return 1;
        }
        esp_err_t err = arm_6dof_set_joint_torque(s_arm, (arm_joint_index_t)(j - 1), enable);
        printf("关节 J%d 扭矩已设为 %s (%s)\n", j, enable ? "ON" : "OFF", esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    esp_err_t err = arm_6dof_set_torque_all(s_arm, enable);
    printf("全臂 6 轴扭矩已设为 %s (%s)\n", enable ? "ON (锁力保持)" : "OFF (可手动掰动示教)", esp_err_to_name(err));
    return (err == ESP_OK) ? 0 : 1;
}

/**
 * @brief `estop [unload]` / `freeze` 命令：紧急原地刹停悬停 (防掉臂砸机) 或强制断电卸力
 */
static int cmd_estop(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "unload") == 0) {
        arm_6dof_emergency_unload(s_arm);
        return 0;
    }
    arm_6dof_emergency_stop(s_arm);
    printf("提示: 机械臂已原地锁位悬停(防坠落砸机)。输入 `clear_estop` 可恢复运动；手扶稳后输入 `torque off` 可松开力矩。\n");
    return 0;
}

/**
 * @brief `freeze` 命令：原地柔顺刹停悬停（不锁存急停，随时可发下一条运动指令）
 */
static int cmd_freeze(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    arm_6dof_freeze_hold(s_arm, false);
    printf("机械臂已原地刹停并悬停支撑!\n");
    return 0;
}

/**
 * @brief `clear_estop` 命令：解除急停锁存标志
 */
static int cmd_clear_estop(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    arm_6dof_clear_estop(s_arm);
    return 0;
}

/**
 * @brief `speed [10..200]` 命令：查看或调整全局速度百分比倍率
 */
static int cmd_speed(int argc, char **argv)
{
    if (argc < 2) {
        printf("当前全局速度倍率: %u%% (范围 10%% ~ 200%%，100%% 为标准高速档)\n",
               s_arm->speed_scale_percent);
        printf("用法: speed <10..200>   (例如 `speed 150` 再提速 1.5 倍，`speed 50` 降为半速)\n");
        return 0;
    }

    uint16_t pct = (uint16_t)strtoul(argv[1], NULL, 10);
    esp_err_t err = arm_6dof_set_speed_scale(s_arm, pct);
    if (err != ESP_OK) {
        printf("错误: 速度倍率必须在 10 ~ 200 之间\n");
        return 1;
    }
    printf("全局速度倍率已设为 %u%%\n", pct);
    return 0;
}

/**
 * @brief `joint <1..6> <deg> [time_ms]` 命令：单轴角度运动测试
 */
static int cmd_joint(int argc, char **argv)
{
    if (argc < 3) {
        printf("用法: joint <关节号 1..6> <目标角度 deg> [耗时 ms，默认 450]\n");
        printf("示例: joint 1 30 350   (底座 J1 在 0.35 秒内快速平滑转到 +30°)\n");
        return 1;
    }

    int j = atoi(argv[1]);
    if (j < 1 || j > 6) {
        printf("错误: 关节号必须在 1 ~ 6 之间\n");
        return 1;
    }
    float deg = strtof(argv[2], NULL);
    uint32_t duration_ms = (argc >= 4) ? (uint32_t)strtoul(argv[3], NULL, 10) : 450U;

    esp_err_t err = arm_6dof_move_single_joint(s_arm, (arm_joint_index_t)(j - 1), deg, duration_ms);
    if (err != ESP_OK) {
        printf("单轴运动指令失败: %s\n", esp_err_to_name(err));
        return 1;
    }
    printf("已下发 J%d -> %.2f° (基准耗时 %lu ms, 倍率 %u%%)\n",
           j, s_arm->state.joints[j - 1].target_angle_deg, (unsigned long)duration_ms, s_arm->speed_scale_percent);
    return 0;
}

/**
 * @brief `move <j1> <j2> <j3> <j4> <j5> <j6> [time_ms]` 命令：六轴时间同步联动
 */
static int cmd_move(int argc, char **argv)
{
    if (argc < 7) {
        printf("用法: move <j1> <j2> <j3> <j4> <j5> <j6> [耗时 ms，默认 550]\n");
        printf("示例: move 0 -20 45 -25 0 30 450\n");
        return 1;
    }

    float targets[ARM_JOINT_COUNT];
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        targets[i] = strtof(argv[1 + i], NULL);
    }
    uint32_t duration_ms = (argc >= 8) ? (uint32_t)strtoul(argv[7], NULL, 10) : 550U;

    esp_err_t err = arm_6dof_move_joints_sync(s_arm, targets, duration_ms);
    if (err != ESP_OK) {
        printf("六轴同步运动失败: %s\n", esp_err_to_name(err));
        return 1;
    }
    printf("已同步下发 6 轴联动指令 (基准耗时 %lu ms, 倍率 %u%%)\n",
           (unsigned long)duration_ms, s_arm->speed_scale_percent);
    return 0;
}

/**
 * @brief `home [time_ms]` 命令：一键平滑回零位
 */
static int cmd_home(int argc, char **argv)
{
    uint32_t duration_ms = (argc >= 2) ? (uint32_t)strtoul(argv[1], NULL, 10) : 650U;
    esp_err_t err = arm_6dof_move_home(s_arm, duration_ms);
    if (err != ESP_OK) {
        printf("回零位失败: %s\n", esp_err_to_name(err));
        return 1;
    }
    printf("机械臂正在返回零位 (基准耗时 %lu ms, 倍率 %u%%)...\n",
           (unsigned long)duration_ms, s_arm->speed_scale_percent);
    return 0;
}

/**
 * @brief `park [time_ms] [hold]` 命令 (方案 4)：平滑折叠回安全停靠位并在落座停稳后自动卸力
 */
static int cmd_park(int argc, char **argv)
{
    uint32_t duration_ms = 1200U;
    bool relax_after     = true;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "hold") == 0) {
            relax_after = false;
        } else {
            uint32_t val = (uint32_t)strtoul(argv[i], NULL, 10);
            if (val >= 200U) {
                duration_ms = val;
            }
        }
    }

    esp_err_t err = arm_6dof_park_and_relax(s_arm, duration_ms, relax_after);
    if (err != ESP_OK) {
        printf("停靠归位未完全完成 (%s)，为安全起见已保持当前支撑状态!\n", esp_err_to_name(err));
        return 1;
    }
    printf("停靠完成! 当前扭矩状态: %s\n", relax_after ? "OFF (安全落座零功耗)" : "ON (保持锁力)");
    return 0;
}

/**
 * @brief `grip <0..100> [torque_permille] [time_ms]` 命令：末端夹爪柔性控制
 */
static int cmd_grip(int argc, char **argv)
{
    if (argc < 2) {
        printf("用法: grip <开度百分比 0~100> [最大扭矩千分比 100~1000，默认500] [耗时 ms，默认280]\n");
        printf("说明: 0 = 完全闭合夹紧，100 = 完全张开\n");
        return 1;
    }

    float pct       = strtof(argv[1], NULL);
    uint16_t torque = (argc >= 3) ? (uint16_t)strtoul(argv[2], NULL, 10) : 0U;
    uint32_t ms     = (argc >= 4) ? (uint32_t)strtoul(argv[3], NULL, 10) : 280U;

    esp_err_t err = arm_6dof_set_gripper(s_arm, pct, torque, ms);
    if (err != ESP_OK) {
        printf("夹爪控制失败: %s\n", esp_err_to_name(err));
        return 1;
    }
    printf("夹爪开度已设为 %.1f%%\n", pct);
    return 0;
}

/**
 * @brief `calib` 命令：软件零点标定、安全折叠停靠位示教、硬件 2048 中位校准、方向极性设置与恢复默认
 */
static int cmd_calib(int argc, char **argv)
{
    if (argc < 2) {
        printf("用法:\n");
        printf("  calib zero                 - 将当前手掰摆放的 6 轴姿态设为 0° 零位并永久存入 ESP32 NVS\n");
        printf("  calib set_park             - 将当前手掰折叠好的安全休息姿势设为 `park` 停靠位(存NVS并打印C宏)\n");
        printf("  calib hw_mid <关节号 1..6> - 向指定舵机发送 0x80 指令，将其内部编码器当前位置校准为 2048\n");
        printf("  calib dir <1..6> <1|-1>    - 设置指定关节旋转正方向极性 (+1 或 -1) 并存入 NVS\n");
        printf("  calib reset                - 清除 NVS 标定记录并恢复默认参数\n");
        return 0;
    }

    if (strcmp(argv[1], "zero") == 0) {
        esp_err_t err = arm_6dof_calibrate_zero_current_pose(s_arm, true);
        if (err == ESP_OK) {
            printf("六轴软件零点标定成功，并已写入 NVS Flash!\n");
            return 0;
        }
        printf("零点标定失败: %s\n", esp_err_to_name(err));
        return 1;
    }

    if (strcmp(argv[1], "set_park") == 0) {
        esp_err_t err = arm_6dof_teach_park_pose_current(s_arm, true);
        if (err == ESP_OK) {
            printf("安全折叠停靠位已保存到 NVS! 如需硬编码固化进 `main/board_config.h`，可复制以下宏:\n");
            for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
                printf("#define BOARD_PARK_J%u_DEG   %.1ff\n", (unsigned)(i + 1), s_arm->park_pose_deg[i]);
            }
            return 0;
        }
        printf("保存停靠位失败: %s\n", esp_err_to_name(err));
        return 1;
    }

    if (strcmp(argv[1], "hw_mid") == 0 && argc >= 3) {
        int j = atoi(argv[2]);
        if (j < 1 || j > 6) {
            printf("关节号必须在 1 ~ 6 之间\n");
            return 1;
        }
        uint8_t id = s_arm->joints_cfg[j - 1].servo_id;
        esp_err_t err = sts3215_calibrate_midpoint(s_arm->servo_drv, id);
        printf("舵机 ID=%u (J%d) 硬件 2048 中位校准结果: %s\n", id, j, esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "dir") == 0 && argc >= 4) {
        int j = atoi(argv[2]);
        int d = atoi(argv[3]);
        if (j < 1 || j > 6 || (d != 1 && d != -1)) {
            printf("参数错误: 关节号为 1..6，方向只能为 1 或 -1\n");
            return 1;
        }
        const arm_joint_config_t *c = &s_arm->joints_cfg[j - 1];
        esp_err_t err = arm_6dof_configure_joint_limits(s_arm,
                                                        (arm_joint_index_t)(j - 1),
                                                        (int8_t)d,
                                                        c->min_angle_deg,
                                                        c->max_angle_deg,
                                                        true);
        printf("关节 J%d 方向极性已更新为 %+d (%s)\n", j, d, esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "reset") == 0) {
        arm_6dof_reset_calib_defaults(s_arm);
        return 0;
    }

    printf("未知的 calib 子命令，直接输入 `calib` 查看用法说明\n");
    return 1;
}

/**
 * @brief `reg <r1|r2|w1|w2> <id> <addr> [val]` 命令：底层舵机内存表寄存器读写调试器
 */
static int cmd_reg(int argc, char **argv)
{
    if (argc < 4) {
        printf("用法:\n");
        printf("  reg r1 <id> <addr>        - 读取 1 字节寄存器 (addr 支持十进制如 56 或十六进制如 0x38)\n");
        printf("  reg r2 <id> <addr>        - 读取 2 字节小端寄存器\n");
        printf("  reg w1 <id> <addr> <val>  - 写入 1 字节寄存器\n");
        printf("  reg w2 <id> <addr> <val>  - 写入 2 字节小端寄存器\n");
        return 1;
    }

    const char *op   = argv[1];
    uint8_t id       = (uint8_t)strtoul(argv[2], NULL, 0);
    uint8_t mem_addr = (uint8_t)strtoul(argv[3], NULL, 0);
    sts_protocol_t *proto = s_arm->servo_drv->proto;

    if (strcmp(op, "r1") == 0) {
        uint8_t val = 0, st = 0;
        esp_err_t err = sts_proto_read_u8(proto, id, mem_addr, &val, &st);
        if (err == ESP_OK) {
            printf("READ1 [ID=%u, Addr=0x%02X(%u)] => %u (0x%02X), Status=0x%02X\n",
                   id, mem_addr, mem_addr, val, val, st);
            return 0;
        }
        printf("读取失败: %s\n", esp_err_to_name(err));
        return 1;
    }

    if (strcmp(op, "r2") == 0) {
        uint16_t val = 0;
        uint8_t st = 0;
        esp_err_t err = sts_proto_read_u16(proto, id, mem_addr, &val, &st);
        if (err == ESP_OK) {
            printf("READ2 [ID=%u, Addr=0x%02X(%u)] => %u (0x%04X), Status=0x%02X\n",
                   id, mem_addr, mem_addr, val, val, st);
            return 0;
        }
        printf("读取失败: %s\n", esp_err_to_name(err));
        return 1;
    }

    if (argc < 5) {
        printf("写操作缺少参数 <val>\n");
        return 1;
    }
    uint16_t write_val = (uint16_t)strtoul(argv[4], NULL, 0);

    if (strcmp(op, "w1") == 0) {
        esp_err_t err = sts_proto_write_u8(proto, id, mem_addr, (uint8_t)write_val, NULL);
        printf("WRITE1 [ID=%u, Addr=0x%02X] <= %u : %s\n", id, mem_addr, (unsigned)(write_val & 0xFFU), esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(op, "w2") == 0) {
        esp_err_t err = sts_proto_write_u16(proto, id, mem_addr, write_val, NULL);
        printf("WRITE2 [ID=%u, Addr=0x%02X] <= %u : %s\n", id, mem_addr, (unsigned)write_val, esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    printf("未知操作类型: %s (仅支持 r1 / r2 / w1 / w2)\n", op);
    return 1;
}

/**
 * @brief `measure [seconds] [margin_deg]` 命令 (方案 2 一次性测量辅助工具 — 纯只读不写 Flash!)
 *
 * 【用途】
 * 自动切换到卸力态后，在 `seconds` 秒内（默认 25 秒，也可随时按回车键提前结束）以 50Hz 高速捕捉你双手掰动
 * 6 个关节扫过的真实物理最小角与最大角，自动向内扣除 `margin_deg`（默认 4.0°）安全缓冲余量，
 * 并在终端直接生成 12 行 `#define BOARD_J1_MIN_DEG ...` C 语言代码，供你一键复制固化进 `main/board_config.h`！
 */
static int cmd_measure(int argc, char **argv)
{
    uint32_t duration_sec = 25U;
    float    margin_deg   = 4.0f;

    if (argc >= 2) {
        uint32_t s = (uint32_t)strtoul(argv[1], NULL, 10);
        if (s < 5U || s > 180U) {
            printf("错误: 测量时长请填 5 ~ 180 秒 (默认 25 秒)\n");
            return 1;
        }
        duration_sec = s;
    }
    if (argc >= 3) {
        float m = strtof(argv[2], NULL);
        if (m < 0.0f || m > 20.0f) {
            printf("错误: 安全缓冲余量请填 0.0 ~ 20.0 度 (默认 4.0 度)\n");
            return 1;
        }
        margin_deg = m;
    }

    /* 1. 切换至全臂卸力态并采集初始基准角 */
    arm_6dof_set_torque_all(s_arm, false);
    arm_state_snapshot_t snap;
    esp_err_t err = arm_6dof_refresh_telemetry(s_arm, &snap);
    if (err != ESP_OK && snap.online_servo_count == 0U) {
        printf("测量启动失败: 未检测到任何在线舵机，请检查 12V 供电!\n");
        return 1;
    }

    float raw_min[ARM_JOINT_COUNT];
    float raw_max[ARM_JOINT_COUNT];
    bool  near_wrap_warn[ARM_JOINT_COUNT];

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        raw_min[i]        = snap.joints[i].current_angle_deg;
        raw_max[i]        = snap.joints[i].current_angle_deg;
        near_wrap_warn[i] = false;
    }

#if !CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    /* 清空控制台接收缓冲中刚敲完命令残留的换行符，便于后续按回车提前结束 */
    uart_flush_input((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM);
#endif

    printf("\n==================== 六轴物理安全行程测量模式 (纯只读，不写 Flash) ====================\n");
    printf(" 1. 全臂已自动卸力 (Torque OFF)，现在你可以解放双手去掰动机械臂；\n");
    printf(" 2. 请在 %lu 秒内，依次将 J1~J6 各关节轻轻掰到两侧物理边界（碰到外壳即止，切勿大力硬掰）；\n",
           (unsigned long)duration_sec);
    printf(" 3. 倒计时结束（或随时按一下键盘【回车键】）立即输出可直接粘贴到 `board_config.h` 的 C 宏！\n");
    printf("---------------------------------------------------------------------------------------\n");

    const uint64_t start_ms    = sts_hal_millis();
    const uint64_t duration_ms = (uint64_t)duration_sec * 1000ULL;
    uint32_t last_print_sec    = UINT32_MAX;

    while ((sts_hal_millis() - start_ms) < duration_ms) {
#if !CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
        size_t console_rx_avail = 0;
        if (uart_get_buffered_data_len((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, &console_rx_avail) == ESP_OK &&
            console_rx_avail > 0U) {
            uint8_t ch = 0;
            uart_read_bytes((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, &ch, 1U, 0);
            if (ch == '\r' || ch == '\n' || ch == ' ') {
                printf("\n[检测到按键，提前完成行程采样!]\n");
                break;
            }
        }
#endif
        arm_6dof_refresh_telemetry(s_arm, &snap);

        for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
            if (!snap.joints[i].telemetry.online) {
                continue;
            }
            const float deg   = snap.joints[i].current_angle_deg;
            const int32_t pos = snap.joints[i].telemetry.position_steps;
            if (deg < raw_min[i]) raw_min[i] = deg;
            if (deg > raw_max[i]) raw_max[i] = deg;
            if (pos <= 40 || pos >= 4055) {
                near_wrap_warn[i] = true;
            }
        }

        uint32_t elapsed_sec = (uint32_t)((sts_hal_millis() - start_ms) / 1000ULL);
        uint32_t remain_sec  = (duration_sec > elapsed_sec) ? (duration_sec - elapsed_sec) : 0U;
        if (remain_sec != last_print_sec) {
            last_print_sec = remain_sec;
            printf("\r [剩余 %2lu 秒] 实时已扫跨度 -> J1:[%+.0f,%+.0f] J2:[%+.0f,%+.0f] J3:[%+.0f,%+.0f] J4:[%+.0f,%+.0f] J5:[%+.0f,%+.0f] J6:[%+.0f,%+.0f]   ",
                   (unsigned long)remain_sec,
                   raw_min[0], raw_max[0], raw_min[1], raw_max[1], raw_min[2], raw_max[2],
                   raw_min[3], raw_max[3], raw_min[4], raw_max[4], raw_min[5], raw_max[5]);
            fflush(stdout);
        }

        sts_hal_delay_ms(20U); /* 50Hz 采样率 */
    }

    printf("\n\n==================== 实测物理边界与推荐安全范围报告 (内缩余量 %.1f°) ====================\n", margin_deg);
    printf(" %-13s | 原代码限位(°)    | 实测物理边界(°)  | 扫掠总跨度 | 推荐安全限位(°)  | 状态说明\n", "关节名称");
    printf("---------------------------------------------------------------------------------------\n");

    float rec_min[ARM_JOINT_COUNT];
    float rec_max[ARM_JOINT_COUNT];

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        const arm_joint_config_t *cfg = &s_arm->joints_cfg[i];
        const float span = raw_max[i] - raw_min[i];
        /* J6 夹爪闭合端(0°端)仅留 0.5° 微余量保证能夹紧薄物(已有50%柔性限扭保护)，张开端正常扣 margin_deg */
        const float min_pad = (i == ARM_JOINT_GRIPPER) ? 0.5f : margin_deg;
        const float max_pad = margin_deg;
        const char *note    = "OK (已扣安全余量)";

        if (span < (min_pad + max_pad + 8.0f)) {
            /* 若该关节本次几乎没去掰动，保留当前代码原配置宏，防止误生成缩成一点的限位 */
            rec_min[i] = cfg->min_angle_deg;
            rec_max[i] = cfg->max_angle_deg;
            note       = "本次未充分掰动 -> 保留原限位";
        } else {
            /* 取 0.5° 整齐步进方便阅读 */
            rec_min[i] = roundf((raw_min[i] + min_pad) * 2.0f) / 2.0f;
            rec_max[i] = roundf((raw_max[i] - max_pad) * 2.0f) / 2.0f;
            if (near_wrap_warn[i]) {
                note = "警告: 贴近0/4095过零点! 建议先做 calib hw_mid";
            }
        }

        printf(" %-13s | [%+6.1f, %+6.1f] | [%+6.1f, %+6.1f] |  %6.1f°   | [%+6.1f, %+6.1f] | %s\n",
               cfg->name,
               cfg->min_angle_deg, cfg->max_angle_deg,
               raw_min[i], raw_max[i],
               span,
               rec_min[i], rec_max[i],
               note);
    }

    printf("\n/* ===== 请将以下 12 行直接复制替换到 main/board_config.h 第 4 节对应位置 ===== */\n");
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        printf("#define BOARD_J%u_MIN_DEG   %7.1ff   /* %s 实测硬边界: %+.1f° */\n",
               (unsigned)(i + 1), rec_min[i], s_arm->joints_cfg[i].name, raw_min[i]);
        printf("#define BOARD_J%u_MAX_DEG   %7.1ff   /* %s 实测硬边界: %+.1f° */\n",
               (unsigned)(i + 1), rec_max[i], s_arm->joints_cfg[i].name, raw_max[i]);
    }
    printf("/* ============================================================================ */\n\n");
    return 0;
}

/**
 * @brief `wifi` 命令：查看 3D 数字孪生 WebSocket 地址，或免重烧动态配置路由器 Wi-Fi 存入 NVS
 */
static int cmd_wifi(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "status") == 0) {
        arm_web_server_status_t st;
        arm_web_server_get_status(&st);
        const char *mode_str = st.sta_connected ? "路由器 STA (局域网已连接)"
                             : (st.ap_active ? "SoftAP 热点直连模式" : "正在连接路由器...");

        printf("\n==================== 3D 数字孪生 Wi-Fi / WebSocket 状态 ====================\n");
        printf(" 服务状态   : %s\n", st.is_running ? "运行中 (Running)" : "未启动");
        printf(" 网络模式   : %s\n", mode_str);
        printf(" 当前 SSID  : %s\n", st.active_ssid[0] ? st.active_ssid : "(未设置)");
        printf(" 本机 IP    : %s\n", st.ip_addr);
        if (st.http_port == 80U) {
            printf(" 网页端地址 : ws://%s/ws\n", st.ip_addr);
        } else {
            printf(" 网页端地址 : ws://%s:%u/ws\n", st.ip_addr, st.http_port);
        }
        printf(" 在线浏览器 : %lu 个客户端\n", (unsigned long)st.ws_client_count);
        printf("----------------------------------------------------------------------------\n");
        printf(" 扫描周边   : wifi scan                     (扫描当前环境可用的 2.4GHz Wi-Fi 列表)\n");
        printf(" 配网指令   : wifi set <路由器SSID> <密码>  (自动存入 NVS 并立即联网)\n");
        printf(" 热点直连   : wifi ap                       (切换为 SO101-Arm-AP 热点 192.168.4.1)\n");
        printf(" 清除配网   : wifi clear                    (擦除 NVS 保存的 Wi-Fi 密码)\n");
        printf("============================================================================\n\n");
        return 0;
    }

    if (strcmp(argv[1], "scan") == 0) {
        printf("正在扫描周边可用的 2.4GHz Wi-Fi 网络 (约需 1.5 秒，注意 ESP32-S3 仅支持 2.4GHz 频段)...\n");
        arm_wifi_scan_item_t list[20];
        size_t found = 0;
        esp_err_t err = arm_web_server_scan_ap_list(list, sizeof(list) / sizeof(list[0]), &found);
        if (err != ESP_OK) {
            printf("Wi-Fi 扫描失败: %s\n", esp_err_to_name(err));
            return 1;
        }
        if (found == 0) {
            printf("未扫描到任何 2.4GHz Wi-Fi 信号! 请确认路由器或手机热点已开启 2.4GHz 频段（手机开热点建议勾选“最大兼容性/2.4GHz”）。\n");
            return 0;
        }

        printf("\n==================== 扫描到 %u 个可用 2.4GHz Wi-Fi (按信号由强到弱) ====================\n",
               (unsigned)found);
        printf(" 序号 | %-32s | 信号强度 (RSSI) | 信道 | 加密方式\n", "Wi-Fi 名称 (SSID)");
        printf("---------------------------------------------------------------------------------------\n");
        for (size_t i = 0; i < found; ++i) {
            const char *bars = (list[i].rssi >= -55) ? "▂▄▆█ 极好"
                             : (list[i].rssi >= -68) ? "▂▄▆_ 良好"
                             : (list[i].rssi >= -78) ? "▂▄__ 一般"
                                                     : "▂___ 较弱";
            printf("  %2u  | %-32s | %4d dBm (%s) |  %2u  | %s\n",
                   (unsigned)(i + 1),
                   list[i].ssid,
                   (int)list[i].rssi,
                   bars,
                   list[i].channel,
                   list[i].auth_str);
        }
        printf("=======================================================================================\n");
        printf("提示: 直接输入 `wifi set <上方SSID> <密码>` 即可连接（若 SSID 含空格请用英文双引号括起来）!\n\n");
        return 0;
    }

    if (strcmp(argv[1], "set") == 0) {
        if (argc < 3) {
            printf("用法: wifi set <SSID> [密码]\n");
            return 1;
        }
        const char *ssid = argv[2];
        const char *pass = (argc >= 4) ? argv[3] : "";
        esp_err_t err = arm_web_server_set_sta_credentials(ssid, pass);
        if (err == ESP_OK) {
            printf("已将 Wi-Fi \"%s\" 保存至 NVS 并开始后台联网，稍后可输入 `wifi` 查看分配到的 IP 地址!\n", ssid);
            return 0;
        }
        printf("设置 Wi-Fi 失败: %s\n", esp_err_to_name(err));
        return 1;
    }

    if (strcmp(argv[1], "ap") == 0) {
        esp_err_t err = arm_web_server_switch_to_ap();
        printf("切换至 SoftAP 热点模式 (ws://192.168.4.1/ws): %s\n", esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "clear") == 0) {
        arm_web_server_clear_saved_wifi();
        printf("已清除 NVS 中保存的动态 Wi-Fi 配置\n");
        return 0;
    }

    printf("未知 wifi 子命令，支持: `wifi` / `wifi scan` / `wifi set <ssid> <pass>` / `wifi ap` / `wifi clear`\n");
    return 1;
}

/* ============================================================================
 * 注册全部命令并启动 ESP-IDF Console REPL
 * ============================================================================ */

esp_err_t arm_cli_start_repl(arm_6dof_t *arm)
{
    if (arm == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_arm = arm;

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "so101> ";
    repl_config.max_cmdline_length = 256;

    /* 注册标准 `help` 命令 */
    esp_console_register_help_command();

    const esp_console_cmd_t cmds[] = {
        {
            .command = "status",
            .help    = "刷新并显示 6 轴机械臂角度、安全限位、步数、负载、电压、温度、电流与故障表",
            .hint    = NULL,
            .func    = &cmd_status,
        },
        {
            .command = "wifi",
            .help    = "扫描周边 2.4G Wi-Fi (`wifi scan`)、查看 WebSocket 地址或免重烧配网 (`wifi set`)",
            .hint    = "[status|scan|set <ssid> <pass>|ap|clear]",
            .func    = &cmd_wifi,
        },
        {
            .command = "measure",
            .help    = "纯只读 50Hz 行程极值扫描器：手掰一圈自动扣安全余量生成 board_config.h 限位宏代码",
            .hint    = "[seconds] [margin_deg]",
            .func    = &cmd_measure,
        },
        {
            .command = "scan",
            .help    = "扫描总线上在线的舵机 ID 并核对 STS3215 型号",
            .hint    = "[max_id]",
            .func    = &cmd_scan,
        },
        {
            .command = "diagnose",
            .help    = "全自动探测可用波特率 (115200/1000000等) 与正反 TX/RX 引脚线序",
            .hint    = NULL,
            .func    = &cmd_diagnose,
        },
        {
            .command = "baud",
            .help    = "查看或运行时修改 ESP32-S3 UART1 舵机总线波特率",
            .hint    = "<baudrate>",
            .func    = &cmd_baud,
        },
        {
            .command = "swap_pins",
            .help    = "通过 ESP32-S3 GPIO 矩阵软件交换 TX/RX 引脚 (GPIO17 <-> GPIO18)",
            .hint    = NULL,
            .func    = &cmd_swap_pins,
        },
        {
            .command = "torque",
            .help    = "开启或关闭全臂（或单轴）扭力锁死；设为 off 后可手掰机械臂示教",
            .hint    = "<on|off> [1..6]",
            .func    = &cmd_torque,
        },
        {
            .command = "estop",
            .help    = "紧急刹停：默认原地锁位悬停防砸机并锁存急停 (加 `unload` 参数则强制断电卸力)",
            .hint    = "[unload]",
            .func    = &cmd_estop,
        },
        {
            .command = "freeze",
            .help    = "原地柔顺刹停悬停 (不锁存急停，消除超差堵转电流并稳托机械臂)",
            .hint    = NULL,
            .func    = &cmd_freeze,
        },
        {
            .command = "clear_estop",
            .help    = "解除紧急停止锁存状态",
            .hint    = NULL,
            .func    = &cmd_clear_estop,
        },
        {
            .command = "speed",
            .help    = "查看或设置全局运动速度倍率百分比 (10~200，默认100，设150~200可进一步加速)",
            .hint    = "[10..200]",
            .func    = &cmd_speed,
        },
        {
            .command = "joint",
            .help    = "控制单个关节 (1..6) 平滑运动到指定角度(°)",
            .hint    = "<1..6> <deg> [time_ms]",
            .func    = &cmd_joint,
        },
        {
            .command = "move",
            .help    = "六轴时间同步插补联动到目标角度组合(°)",
            .hint    = "<j1> <j2> <j3> <j4> <j5> <j6> [time_ms]",
            .func    = &cmd_move,
        },
        {
            .command = "home",
            .help    = "平滑返回标定零位姿态 (J1~J6 = 0°，含夹爪归位)",
            .hint    = "[time_ms]",
            .func    = &cmd_home,
        },
        {
            .command = "park",
            .help    = "一键安全折叠回停靠位，并在平稳落座后自动卸力 (零待机功耗防砸机)",
            .hint    = "[time_ms] [hold]",
            .func    = &cmd_park,
        },
        {
            .command = "grip",
            .help    = "控制末端夹爪开度百分比 (0=闭合, 100=全开) 及柔性夹持扭矩上限",
            .hint    = "<0..100> [torque_permille] [time_ms]",
            .func    = &cmd_grip,
        },
        {
            .command = "calib",
            .help    = "零点标定 (zero)、停靠位标定 (set_park)、2048校准 (hw_mid)、方向 (dir) 或重置 (reset)",
            .hint    = "<zero|set_park|hw_mid|dir|reset> ...",
            .func    = &cmd_calib,
        },
        {
            .command = "reg",
            .help    = "底层寄存器直接读写调试工具 (支持 1字节/2字节 读写)",
            .hint    = "<r1|r2|w1|w2> <id> <addr> [val]",
            .func    = &cmd_reg,
        },
    };

    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); ++i) {
        esp_err_t err = esp_console_cmd_register(&cmds[i]);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "注册命令 %s 失败: %s", cmds[i].command, esp_err_to_name(err));
            return err;
        }
    }

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    esp_console_dev_usb_serial_jtag_config_t hw_config = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    esp_err_t err = esp_console_new_repl_usb_serial_jtag(&hw_config, &repl_config, &repl);
#else
    esp_console_dev_uart_config_t hw_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    esp_err_t err = esp_console_new_repl_uart(&hw_config, &repl_config, &repl);
#endif
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "初始化 Console REPL 失败: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_console_start_repl(repl);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "交互终端已就绪! 输入 `help` 查看指令，输入 `status` 查看六轴状态");
    }
    return err;
}
