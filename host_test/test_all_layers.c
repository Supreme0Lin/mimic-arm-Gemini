/**
 * @file test_all_layers.c
 * @brief 六轴机械臂底层驱动、协议事务层、设备驱动层与运动控制层全栈单元测试套件
 */

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "sts_bus_hal.h"
#include "sts_protocol.h"
#include "sts3215_drv.h"
#include "arm_6dof.h"

/* 引用仿真器控制接口 */
typedef struct {
    bool    present;
    uint8_t status_bits;
    uint8_t mem[80];
} sim_servo_t;

typedef struct {
    bool        enable_half_duplex_echo;
    bool        drop_sync_read;
    uint32_t    required_baud;
    int         required_tx_gpio;
    int         required_rx_gpio;
    sim_servo_t servos[254];
    uint8_t     rx_fifo[4096];
    size_t      rx_len;
    size_t      rx_read_pos;
    uint64_t    sim_millis;
} sim_bus_env_t;

extern sim_bus_env_t g_sim_bus;
extern void sim_bus_reset_6dof_arm(uint32_t required_baud, int req_tx, int req_rx);

#define TEST_ASSERT(cond, msg)                                                      \
    do {                                                                            \
        if (!(cond)) {                                                              \
            fprintf(stderr, "[FAIL] %s:%d -> %s\n", __FILE__, __LINE__, (msg));     \
            return 1;                                                               \
        }                                                                           \
    } while (0)

/**
 * @brief 测试 1: 编解码基础原语（Checksum、小端序、Sign-Magnitude 符号-幅值编码）
 */
static int test_codecs_and_checksum(void)
{
    printf("=== [Test 1] 测试 Checksum、小端序及符号-幅值编解码 ===\n");

    /* 验证 PING(ID=1) 校验和: FF FF 01 02 01 -> ~(1+2+1) = 0xFB */
    const uint8_t ping_body[] = { 0x01, 0x02, 0x01 };
    TEST_ASSERT(sts_calc_checksum(ping_body, sizeof(ping_body)) == 0xFBU, "PING(1) Checksum 应等于 0xFB");

    /* 验证小端编解码 */
    uint8_t lo = 0, hi = 0;
    sts_le16_encode(STS3215_MODEL_NUMBER, &lo, &hi);
    TEST_ASSERT(lo == 0x09U && hi == 0x03U, "777 小端拆分应为 0x09, 0x03");
    TEST_ASSERT(sts_le16_decode(lo, hi) == 777U, "777 小端还原应为 777");

    /* 验证 bit15 与 bit10 符号-幅值码双向转换 */
    uint16_t enc_neg_spd = sts_sign_mag_encode(-1250, 15);
    TEST_ASSERT((enc_neg_spd & 0x8000U) != 0U, "负速度 bit15 必须置 1");
    TEST_ASSERT(sts_sign_mag_decode(enc_neg_spd, 15) == -1250, "负速度解码应精确等于 -1250");

    uint16_t enc_neg_load = sts_sign_mag_encode(-480, 10);
    TEST_ASSERT((enc_neg_load & 0x0400U) != 0U, "负负载 bit10 必须置 1");
    TEST_ASSERT(sts_sign_mag_decode(enc_neg_load, 10) == -480, "负负载解码应精确等于 -480");

    printf("  -> PASS\n");
    return 0;
}

/**
 * @brief 测试 2: 无回显 (MCU 转发板) 与 带回显 (单线半双工板) 双模式事务验证 + 空载防假在线验证
 */
static int test_echo_and_no_echo_transactions(void)
{
    printf("=== [Test 2] 测试无回显/带回显半双工收发与 PING 防假在线消歧 ===\n");

    for (int echo_mode = 0; echo_mode <= 1; ++echo_mode) {
        sim_bus_reset_6dof_arm(115200U, 17, 18);
        g_sim_bus.enable_half_duplex_echo = (echo_mode == 1);
        /* 故意给 ID=2 注入 Status=0x01 (欠压位)，验证即使回包与 PING 请求字节相同时也能正确识别真在线! */
        g_sim_bus.servos[2].status_bits = 0x01U;

        sts_bus_hal_t hal;
        const sts_hal_config_t hcfg = {
            .uart_port = 1, .tx_gpio_num = 17, .rx_gpio_num = 18,
            .baud_rate = 115200U, .rx_buf_size = 1024, .tx_buf_size = 512, .turnaround_delay_us = 80
        };
        TEST_ASSERT(sts_hal_init(&hal, &hcfg) == ESP_OK, "HAL 初始化失败");

        sts_protocol_t proto;
        TEST_ASSERT(sts_proto_init(&proto, &hal, 15, 1, true) == ESP_OK, "Proto 初始化失败");

        sts3215_drv_t drv;
        TEST_ASSERT(sts3215_init(&drv, &proto) == ESP_OK, "STS3215 初始化失败");

        /* 1. 扫描 1~10，必须精确扫出 1..6 共 6 颗，ID 7..10 绝不能因半双工回显而误判在线! */
        uint8_t ids[16];
        size_t cnt = 0;
        TEST_ASSERT(sts3215_scan_range(&drv, 1, 10, ids, sizeof(ids), &cnt) == ESP_OK, "扫描执行失败");
        TEST_ASSERT(cnt == 6U, "无论有无半双工回显，都必须精确发现 6 颗舵机 (0 误报)");

        /* 2. 读取型号与遥测 */
        uint16_t model = 0;
        uint8_t fault = 0;
        TEST_ASSERT(sts3215_ping_and_read_model(&drv, 2, &model, &fault) == ESP_OK, "读取 ID=2 型号失败");
        TEST_ASSERT(model == 777U && fault == 0x01U, "ID=2 型号应为 777 且状态码为 0x01");

        /* 3. 测试 SYNC_READ 批量遥测 */
        const uint8_t arm_ids[6] = {1, 2, 3, 4, 5, 6};
        sts3215_telemetry_t tels[6];
        uint8_t ok_cnt = 0;
        TEST_ASSERT(sts3215_sync_read_telemetry(&drv, arm_ids, 6, tels, &ok_cnt) == ESP_OK, "SyncRead 失败");
        TEST_ASSERT(ok_cnt == 6U && tels[0].voltage_mv == 12100U && tels[0].current_ma == 130, "遥测电压/电流换算不匹配");
    }

    printf("  -> PASS\n");
    return 0;
}

/**
 * @brief 测试 3: 控制板不支持 0x82 SYNC_READ 时的自动无缝单播降级能力
 */
static int test_sync_read_graceful_fallback(void)
{
    printf("=== [Test 3] 测试微雪主控板不转发 SYNC_READ 时的自动单播降级 ===\n");

    sim_bus_reset_6dof_arm(115200U, 17, 18);
    g_sim_bus.drop_sync_read = true;

    sts_bus_hal_t hal;
    const sts_hal_config_t hcfg = { .uart_port = 1, .tx_gpio_num = 17, .rx_gpio_num = 18, .baud_rate = 115200U };
    sts_hal_init(&hal, &hcfg);

    sts_protocol_t proto;
    sts_proto_init(&proto, &hal, 15, 1, true);

    sts3215_drv_t drv;
    sts3215_init(&drv, &proto);

    const uint8_t arm_ids[6] = {1, 2, 3, 4, 5, 6};
    sts3215_telemetry_t tels[6];
    uint8_t ok_cnt = 0;

    TEST_ASSERT(sts3215_sync_read_telemetry(&drv, arm_ids, 6, tels, &ok_cnt) == ESP_OK, "自动降级单播应返回 ESP_OK");
    TEST_ASSERT(ok_cnt == 6U && drv.sync_read_unsupported == true, "应成功读回全部 6 颗并置位记忆标志");

    printf("  -> PASS\n");
    return 0;
}

/**
 * @brief 测试 4: 波特率不匹配 + TX/RX 接反时的全自动链路自愈诊断 (`sts3215_auto_diagnose_bus`)
 */
static int test_auto_diagnose_baud_and_pin_swap(void)
{
    printf("=== [Test 4] 测试波特率设为 1000000 且 GPIO17/18 接反时的全自动探测恢复 ===\n");

    /* 模拟硬件真实情况为: 波特率 1000000 且 TX=18, RX=17 (与初始 115200, TX=17, RX=18 完全相反!) */
    sim_bus_reset_6dof_arm(1000000U, 18, 17);
    g_sim_bus.enable_half_duplex_echo = true;

    sts_bus_hal_t hal;
    const sts_hal_config_t hcfg = { .uart_port = 1, .tx_gpio_num = 17, .rx_gpio_num = 18, .baud_rate = 115200U };
    sts_hal_init(&hal, &hcfg);

    sts_protocol_t proto;
    sts_proto_init(&proto, &hal, 15, 0, true);

    sts3215_drv_t drv;
    sts3215_init(&drv, &proto);

    sts3215_diag_report_t report;
    TEST_ASSERT(sts3215_auto_diagnose_bus(&drv, 6, true, &report) == ESP_OK, "自动诊断应成功定位舵机");
    TEST_ASSERT(report.detected_baud == 1000000U && report.pins_were_swapped && report.online_count == 6U,
                "应准确识别出 1000000 波特率、线序互换以及全部 6 颗舵机");

    printf("  -> PASS\n");
    return 0;
}

/**
 * @brief 测试 5: 六轴机械臂控制层 (`arm_6dof`) 坐标映射、六轴同步联动、夹爪限扭、零点标定与急停保护
 */
static int test_arm_6dof_motion_and_safety(void)
{
    printf("=== [Test 5] 测试六轴机械臂运动学映射、时间同步插补、标定与急停保护 ===\n");

    sim_bus_reset_6dof_arm(115200U, 17, 18);

    sts_bus_hal_t hal;
    const sts_hal_config_t hcfg = { .uart_port = 1, .tx_gpio_num = 17, .rx_gpio_num = 18, .baud_rate = 115200U };
    sts_hal_init(&hal, &hcfg);

    sts_protocol_t proto;
    sts_proto_init(&proto, &hal, 15, 1, true);

    sts3215_drv_t drv;
    sts3215_init(&drv, &proto);

    arm_6dof_t arm;
    TEST_ASSERT(arm_6dof_init(&arm, &drv, NULL, NULL, false) == ESP_OK, "机械臂初始化失败");
    TEST_ASSERT(arm.state.torque_enabled == false, "上电初始必须处于安全卸力态");

    /* 1. 测试六轴同步联动: J1=+90° (应对应 2048 + 1024 = 3072 步), J2=-45° (2048 - 512 = 1536 步) */
    const float pose1[6] = { 90.0f, -45.0f, 30.0f, -30.0f, 0.0f, 45.0f };
    TEST_ASSERT(arm_6dof_move_joints_sync(&arm, pose1, 1500U) == ESP_OK, "六轴同步运动失败");
    TEST_ASSERT(arm_6dof_refresh_telemetry(&arm, NULL) == ESP_OK, "刷新遥测失败");

    TEST_ASSERT(arm.state.joints[0].telemetry.position_steps == 3072, "J1 +90° 应精确落在编码器 3072 步");
    TEST_ASSERT(arm.state.joints[1].telemetry.position_steps == 1536, "J2 -45° 应精确落在编码器 1536 步");
    TEST_ASSERT(fabsf(arm.state.joints[0].current_angle_deg - 90.0f) < 0.1f, "J1 反馈角度应约为 +90.0°");

    /* 2. 测试软限位裁剪: J1 限位 [-110°, +110°]，故意下发 +175° 必须被安全裁剪到 +110° */
    TEST_ASSERT(arm_6dof_move_single_joint(&arm, ARM_JOINT_BASE_YAW, 175.0f, 1000U) == ESP_OK, "单轴超限裁剪运动失败");
    TEST_ASSERT(fabsf(arm.state.joints[0].target_angle_deg - 110.0f) < 0.01f, "超出软限位的目标角必须被裁剪到 +110°");

    /* 3. 测试夹爪开度百分比与柔性扭矩限制 */
    TEST_ASSERT(arm_6dof_set_gripper(&arm, 100.0f, 420U, 500U) == ESP_OK, "夹爪控制失败");
    uint16_t grip_tlimit = sts_le16_decode(g_sim_bus.servos[6].mem[STS_REG_TORQUE_LIMIT_L],
                                           g_sim_bus.servos[6].mem[STS_REG_TORQUE_LIMIT_H]);
    TEST_ASSERT(grip_tlimit == 420U, "夹爪动态扭矩限制寄存器 0x30 应更新为 420");

    /* 4. 测试手掰姿态零点标定 */
    TEST_ASSERT(arm_6dof_calibrate_zero_current_pose(&arm, true) == ESP_OK, "当前姿态标定零点失败");
    TEST_ASSERT(fabsf(arm.state.joints[0].current_angle_deg) < 0.01f, "标定后当前姿态角应归零为 0.0°");

    /* 5. 方案 1 验证: 紧急停止 (estop) 必须执行 Freeze Hold 原地锁位悬停 (保持扭矩 ON 防掉臂砸机!) */
    TEST_ASSERT(arm_6dof_emergency_stop(&arm) == ESP_OK, "急停执行失败");
    TEST_ASSERT(arm.state.estop_latched == true &&
                arm.state.torque_enabled == true &&
                g_sim_bus.servos[2].mem[STS_REG_TORQUE_ENABLE] == 1U,
                "方案1急停必须保持承重轴扭矩 ON (原地悬停防砸机) 并置位急停锁存");
    TEST_ASSERT(arm_6dof_move_home(&arm, 1000U) == ESP_ERR_INVALID_STATE, "急停锁存期间必须拒绝任何运动指令");

    TEST_ASSERT(arm_6dof_clear_estop(&arm) == ESP_OK, "解除急停失败");
    TEST_ASSERT(arm_6dof_move_home(&arm, 1000U) == ESP_OK, "解除急停后应允许正常回零");

    printf("  -> PASS\n");
    return 0;
}

/**
 * @brief 测试 6: 验证方案 1 (过流/过载不掉臂悬停)、方案 3 (250ms 堵转自动微回退泄力) 与 方案 4 (`park` 归位停稳自动卸力)
 */
static int test_freeze_stall_guard_and_park(void)
{
    printf("=== [Test 6] 测试防砸机悬停 (方案1)、250ms防堵转回退 (方案3) 与 Park自动落座卸力 (方案4) ===\n");

    sim_bus_reset_6dof_arm(1000000U, 17, 18);

    sts_bus_hal_t hal;
    const sts_hal_config_t hcfg = { .uart_port = 1, .tx_gpio_num = 17, .rx_gpio_num = 18, .baud_rate = 1000000U };
    sts_hal_init(&hal, &hcfg);

    sts_protocol_t proto;
    sts_proto_init(&proto, &hal, 8, 1, true);

    sts3215_drv_t drv;
    sts3215_init(&drv, &proto);

    arm_6dof_t arm;
    TEST_ASSERT(arm_6dof_init(&arm, &drv, NULL, NULL, false) == ESP_OK, "机械臂初始化失败");

    /* --- A. 测试方案 3: 模拟 J3 小臂 (ID=3) 运动到 2600 步途中卡死在 2300 步，电流飙升至 1625mA (250 LSB) --- */
    TEST_ASSERT(arm_6dof_move_single_joint(&arm, ARM_JOINT_ELBOW_FLEX, 50.0f, 500U) == ESP_OK, "J3 运动下发失败");
    const int16_t commanded_goal = arm.state.joints[ARM_JOINT_ELBOW_FLEX].target_steps;
    TEST_ASSERT(commanded_goal > 2500, "J3 目标步数应大于 2500");

    /* 注入物理受阻现场: 实际位置被障碍物挡在 2300 步，速度为 0，电流高达 250*6.5 = 1625mA */
    sts_le16_encode(2300U, &g_sim_bus.servos[3].mem[STS_REG_PRESENT_POSITION_L],
                           &g_sim_bus.servos[3].mem[STS_REG_PRESENT_POSITION_H]);
    sts_le16_encode(0U,    &g_sim_bus.servos[3].mem[STS_REG_PRESENT_SPEED_L],
                           &g_sim_bus.servos[3].mem[STS_REG_PRESENT_SPEED_H]);
    sts_le16_encode(250U,  &g_sim_bus.servos[3].mem[STS_REG_PRESENT_CURRENT_L],
                           &g_sim_bus.servos[3].mem[STS_REG_PRESENT_CURRENT_H]);

    /* 第 1 次轮询: 记录堵转起始时刻 stall_since_ms */
    arm_6dof_refresh_telemetry(&arm, NULL);
    TEST_ASSERT(arm.state.stall_event_count == 0U, "刚受阻未满 250ms 时不应误触发");

    /* 推进虚拟时间 260ms (> 250ms 阈值)，第 2 次轮询应立即触发微回退泄力 (2300 - 8 = 2292 步)! */
    sts_hal_delay_ms(260U);
    arm_6dof_refresh_telemetry(&arm, NULL);

    TEST_ASSERT(arm.state.stall_event_count == 1U, "持续受阻 260ms 后必须触发防堵转回退保护");
    TEST_ASSERT(arm.state.joints[ARM_JOINT_ELBOW_FLEX].target_steps == 2292,
                "J3 目标步数必须从 2617 自动撤回至 2292 (微退 8 步泄除挤压应力)");
    TEST_ASSERT(g_sim_bus.servos[2].mem[STS_REG_TORQUE_ENABLE] == 1U &&
                g_sim_bus.servos[3].mem[STS_REG_TORQUE_ENABLE] == 1U,
                "防堵转泄力后大臂与小臂必须继续保持扭矩支撑，绝不能掉臂!");

    /* 恢复正常电流 */
    sts_le16_encode(20U, &g_sim_bus.servos[3].mem[STS_REG_PRESENT_CURRENT_L],
                         &g_sim_bus.servos[3].mem[STS_REG_PRESENT_CURRENT_H]);

    /* --- B. 测试方案 4: 执行 `arm_6dof_park_and_relax` 折叠回停靠位，到位后自动关闭全臂扭矩 --- */
    const float custom_park[6] = { 0.0f, -60.0f, 70.0f, 30.0f, 0.0f, 5.0f };
    TEST_ASSERT(arm_6dof_set_park_pose(&arm, custom_park, true) == ESP_OK, "设置停靠位失败");
    TEST_ASSERT(arm_6dof_park_and_relax(&arm, 600U, true) == ESP_OK, "一键折叠停靠执行失败");

    /* 验证机械臂已准确到达折叠停靠角，并且在停稳后自动卸除了全部 6 轴扭矩! */
    TEST_ASSERT(fabsf(arm.state.joints[1].target_angle_deg - (-60.0f)) < 0.1f &&
                fabsf(arm.state.joints[2].target_angle_deg - 70.0f) < 0.1f,
                "机械臂各轴应已到达设定的折叠停靠位");
    TEST_ASSERT(arm.state.torque_enabled == false &&
                g_sim_bus.servos[1].mem[STS_REG_TORQUE_ENABLE] == 0U &&
                g_sim_bus.servos[2].mem[STS_REG_TORQUE_ENABLE] == 0U,
                "平稳到达停靠位后必须自动将全部舵机扭矩置 OFF (零功耗零发热)");

    /* --- C. 测试方案 2: 硬编码安全移动范围钳位保护，且执行 calib reset 不会丢失代码硬编码限位 --- */
    arm_joint_config_t hardcoded_cfg[ARM_JOINT_COUNT];
    arm_6dof_get_default_config(hardcoded_cfg, NULL);
    hardcoded_cfg[ARM_JOINT_BASE_YAW].min_angle_deg = -75.0f;
    hardcoded_cfg[ARM_JOINT_BASE_YAW].max_angle_deg =  75.0f;

    arm_6dof_t arm_limited;
    TEST_ASSERT(arm_6dof_init(&arm_limited, &drv, hardcoded_cfg, NULL, true) == ESP_OK, "带硬编码限位初始化失败");
    /* 下发超出 +75° 的 +120° 指令，必须被硬编码安全边界死死钳位在 +75.0° */
    TEST_ASSERT(arm_6dof_move_single_joint(&arm_limited, ARM_JOINT_BASE_YAW, 120.0f, 300U) == ESP_OK, "超界指令钳位执行失败");
    TEST_ASSERT(fabsf(arm_limited.state.joints[ARM_JOINT_BASE_YAW].target_angle_deg - 75.0f) < 0.05f,
                "目标角必须被硬编码上限精准钳位在 +75.0°，防止撞击外壳");
    /* 重置 NVS 零点后，代码硬编码限位 [-75°, +75°] 必须保持原样不被冲掉 */
    TEST_ASSERT(arm_6dof_reset_calib_defaults(&arm_limited) == ESP_OK, "重置标定失败");
    TEST_ASSERT(fabsf(arm_limited.joints_cfg[ARM_JOINT_BASE_YAW].min_angle_deg - (-75.0f)) < 0.01f &&
                fabsf(arm_limited.joints_cfg[ARM_JOINT_BASE_YAW].max_angle_deg - 75.0f) < 0.01f,
                "重置 NVS 零点标定时必须保留代码硬编码的安全角度限位!");

    /* --- D. 测试总线瞬态 150°C 干扰错包过滤与连续 8 次采样过温防抖 (杜绝大跨度齐动瞬间误断电掉臂!) --- */
    TEST_ASSERT(arm_6dof_set_torque_all(&arm_limited, true) == ESP_OK, "开启全臂力矩失败");
    /* 1) 注入物理上不可能的 150°C 伪校验错包 (复现用户实机 6 轴齐动瞬间的 150°C 毛刺) */
    g_sim_bus.servos[2].mem[STS_REG_PRESENT_TEMPERATURE] = 150U;
    arm_6dof_refresh_telemetry(&arm_limited, NULL);
    TEST_ASSERT(arm_limited.state.torque_enabled == true && !arm_limited.state.estop_latched,
                "150°C 明显超出 NTC 量程的干扰错包必须被直接丢弃，绝不能误触发断电卸力掉臂!");

    /* 2) 注入上次 32°C -> 突跳到 82°C (+50°C 单步突变 > 15°C 热惯性上限) 的错包，同样必须被拦截 */
    g_sim_bus.servos[2].mem[STS_REG_PRESENT_TEMPERATURE] = 82U;
    arm_6dof_refresh_telemetry(&arm_limited, NULL);
    TEST_ASSERT(arm_limited.state.torque_enabled == true && !arm_limited.state.estop_latched,
                "50ms 内从 32°C 突跳至 82°C 违背热力学惯性，必须作为干扰毛刺拦截!");

    /* 3) 模拟真实渐进升温 (45 -> 58 -> 70 -> 80°C) 并持续 8 次采样 >= 78°C，验证真实过热依然可靠保护 */
    const uint8_t ramp_temps[] = { 45U, 58U, 70U, 80U };
    for (size_t k = 0; k < sizeof(ramp_temps); ++k) {
        g_sim_bus.servos[2].mem[STS_REG_PRESENT_TEMPERATURE] = ramp_temps[k];
        arm_6dof_refresh_telemetry(&arm_limited, NULL);
    }
    /* 刚到 80°C 第 1 次，尚未满 8 次防抖，不应立即断电 */
    TEST_ASSERT(arm_limited.state.torque_enabled == true, "刚达 80°C 第 1 次采样时尚处于防抖确认期");
    for (int k = 0; k < 7; ++k) {
        arm_6dof_refresh_telemetry(&arm_limited, NULL);
    }
    TEST_ASSERT(arm_limited.state.torque_enabled == false && arm_limited.state.estop_latched == true,
                "真实渐进升温并连续 8 次确认 >= 78°C 后，必须可靠执行紧急卸力防烧毁!");

    printf("  -> PASS\n");
    return 0;
}

int main(void)
{
    printf("\n===================================================================\n");
    printf("  运行 SO-101 六轴机械臂驱动全栈离线单元测试 (GCC C11 Strict Mode)\n");
    printf("===================================================================\n");

    if (test_codecs_and_checksum() != 0)            return 1;
    if (test_echo_and_no_echo_transactions() != 0)  return 1;
    if (test_sync_read_graceful_fallback() != 0)    return 1;
    if (test_auto_diagnose_baud_and_pin_swap() != 0) return 1;
    if (test_arm_6dof_motion_and_safety() != 0)     return 1;
    if (test_freeze_stall_guard_and_park() != 0)    return 1;

    printf("\n[ALL PASSED] 全部 6 组核心测试套件 (编解码/回显消歧/单播降级/自动诊断/六轴联动/防砸机+防堵转+自动停靠) 100%% 通过!\n\n");
    return 0;
}
