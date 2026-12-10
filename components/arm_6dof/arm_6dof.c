/**
 * @file arm_6dof.c
 * @brief 六轴机械臂运动控制、时间对齐梯形轨迹插补、NVS 标定与后台安全监控实现
 */

#include "arm_6dof.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"

#ifndef STS_HOST_UNIT_TEST
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"
#include "nvs.h"
#endif

static const char *TAG = "arm_6dof";

/* NVS 持久化存储命名空间与校验魔数 */
#define ARM_NVS_NAMESPACE               "so101_arm"
#define ARM_NVS_BLOB_KEY                "calib_v1"
#define ARM_NVS_PARK_KEY                "park_v1"
#define ARM_NVS_MAGIC                   0x534F3130UL /* "SO10" */
#define ARM_NVS_PARK_MAGIC              0x5041524BUL /* "PARK" */

/* 飞特舵机防暴冲最低安全速度 (切记: STS3215 的 Goal_Speed=0 代表不限速最大全速!) */
#define ARM_MIN_SAFE_SPEED_STEPS_S      50U
#define ARM_DEFAULT_MOVE_DURATION_MS    550U

/**
 * @brief 存入 ESP32-S3 NVS Flash 的紧凑标定数据结构（带魔数与累加校验）
 */
typedef struct {
    uint32_t magic;
    int16_t  zero_offset_steps[ARM_JOINT_COUNT];
    int8_t   direction[ARM_JOINT_COUNT];
    float    min_angle_deg[ARM_JOINT_COUNT];
    float    max_angle_deg[ARM_JOINT_COUNT];
    uint16_t max_torque_permille[ARM_JOINT_COUNT];
    uint32_t checksum;
} arm_nvs_calib_blob_t;

/**
 * @brief 存入 NVS 的专属安全折叠停靠位数据结构（独立 Key，不影响已有 calib_v1 零点记录）
 */
typedef struct {
    uint32_t magic;
    float    park_pose_deg[ARM_JOINT_COUNT];
    uint32_t checksum;
} arm_nvs_park_blob_t;

/* ============================================================================
 * 内部线程锁辅助封装（兼容 ESP32 FreeRTOS 与宿主机纯 C 单元测试）
 * ============================================================================ */

static void *arm_mutex_create(void)
{
#ifndef STS_HOST_UNIT_TEST
    return (void *)xSemaphoreCreateMutex();
#else
    static int dummy_mutex = 1;
    return &dummy_mutex;
#endif
}

static void arm_mutex_lock(arm_6dof_t *arm)
{
#ifndef STS_HOST_UNIT_TEST
    if (arm != NULL && arm->state_mutex != NULL) {
        xSemaphoreTake((SemaphoreHandle_t)arm->state_mutex, portMAX_DELAY);
    }
#else
    (void)arm;
#endif
}

static void arm_mutex_unlock(arm_6dof_t *arm)
{
#ifndef STS_HOST_UNIT_TEST
    if (arm != NULL && arm->state_mutex != NULL) {
        xSemaphoreGive((SemaphoreHandle_t)arm->state_mutex);
    }
#else
    (void)arm;
#endif
}

static uint32_t arm_calc_fnv1a(const void *data, size_t len)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t hash = 2166136261UL; /* FNV-1a 32-bit 哈希校验 */
    for (size_t i = 0; i < len; ++i) {
        hash ^= bytes[i];
        hash *= 16777619UL;
    }
    return hash;
}

static uint32_t arm_calc_blob_checksum(const arm_nvs_calib_blob_t *blob)
{
    return arm_calc_fnv1a(blob, offsetof(arm_nvs_calib_blob_t, checksum));
}

static float arm_clamp_f(float val, float min_v, float max_v)
{
    if (val < min_v) {
        return min_v;
    }
    if (val > max_v) {
        return max_v;
    }
    return val;
}

/* ============================================================================
 * 1. 默认配置与坐标换算实现
 * ============================================================================ */

void arm_6dof_get_default_config(arm_joint_config_t out_joints_cfg[ARM_JOINT_COUNT],
                                 arm_safety_config_t *out_safety_cfg)
{
    if (out_joints_cfg != NULL) {
        const arm_joint_config_t defaults[ARM_JOINT_COUNT] = {
            /* J1: 底座水平旋转 (ID=1) */
            {
                .servo_id            = 1U,
                .name                = "J1_Base",
                .direction           = 1,
                .zero_offset_steps   = STS3215_CENTER_POS_STEP,
                .gear_ratio          = 1.0f,
                .min_angle_deg       = -110.0f,
                .max_angle_deg       =  110.0f,
                .max_speed_steps_s   = 3600U,
                .default_acc         = 100U,
                .max_torque_permille = 1000U,
            },
            /* J2: 肩部俯仰 (ID=2，主承重轴) */
            {
                .servo_id            = 2U,
                .name                = "J2_Shoulder",
                .direction           = 1,
                .zero_offset_steps   = STS3215_CENTER_POS_STEP,
                .gear_ratio          = 1.0f,
                .min_angle_deg       = -100.0f,
                .max_angle_deg       =  100.0f,
                .max_speed_steps_s   = 3400U,
                .default_acc         = 85U,
                .max_torque_permille = 1000U,
            },
            /* J3: 肘部屈伸 (ID=3) */
            {
                .servo_id            = 3U,
                .name                = "J3_Elbow",
                .direction           = 1,
                .zero_offset_steps   = STS3215_CENTER_POS_STEP,
                .gear_ratio          = 1.0f,
                .min_angle_deg       = -97.0f,
                .max_angle_deg       =  97.0f,
                .max_speed_steps_s   = 3500U,
                .default_acc         = 95U,
                .max_torque_permille = 1000U,
            },
            /* J4: 腕部俯仰 (ID=4) */
            {
                .servo_id            = 4U,
                .name                = "J4_WristPitch",
                .direction           = 1,
                .zero_offset_steps   = STS3215_CENTER_POS_STEP,
                .gear_ratio          = 1.0f,
                .min_angle_deg       = -95.0f,
                .max_angle_deg       =  95.0f,
                .max_speed_steps_s   = 3800U,
                .default_acc         = 115U,
                .max_torque_permille = 1000U,
            },
            /* J5: 腕部旋转 (ID=5) */
            {
                .servo_id            = 5U,
                .name                = "J5_WristRoll",
                .direction           = 1,
                .zero_offset_steps   = STS3215_CENTER_POS_STEP,
                .gear_ratio          = 1.0f,
                .min_angle_deg       = -160.0f,
                .max_angle_deg       =  160.0f,
                .max_speed_steps_s   = 3800U,
                .default_acc         = 120U,
                .max_torque_permille = 1000U,
            },
            /* J6: 末端夹爪 (ID=6，0°=全闭，90°=全开，默认 50% 柔性扭矩防堵转烧舵机) */
            {
                .servo_id            = 6U,
                .name                = "J6_Gripper",
                .direction           = 1,
                .zero_offset_steps   = STS3215_CENTER_POS_STEP,
                .gear_ratio          = 1.0f,
                .min_angle_deg       =   0.0f,
                .max_angle_deg       =  90.0f,
                .max_speed_steps_s   = 3600U,
                .default_acc         = 120U,
                .max_torque_permille = 500U,
            },
        };
        memcpy(out_joints_cfg, defaults, sizeof(defaults));
    }

    if (out_safety_cfg != NULL) {
        out_safety_cfg->min_bus_voltage_mv    = 9500U;  /* 12V 舵机低于 9.5V 告警 */
        out_safety_cfg->max_bus_voltage_mv    = 13500U; /* 高于 13.5V 过压告警 */
        out_safety_cfg->max_temperature_c     = 68U;    /* 68°C 触发原地锁位悬停冷却告警 */
        out_safety_cfg->critical_unload_temp_c= 78U;    /* 78°C 极限防烧毁断电阈值 */
        out_safety_cfg->max_current_ma        = 2200;   /* 2.2A 大电流告警 */
        out_safety_cfg->monitor_period_ms     = 50U;    /* 20Hz (50ms) 高频后台守护，确保 250ms 堵转精准捕获 */
        out_safety_cfg->auto_estop_on_fault   = true;   /* 故障自动触发安全悬停保护 (不掉臂!) */

        /* 方案 3: 250ms 智能防堵转/碰撞回退保护默认参数 */
        out_safety_cfg->enable_stall_guard    = true;
        out_safety_cfg->stall_current_ma      = 1100;   /* 电流 >= 1.1A 或负载 >= 60% 视为高应力受阻 */
        out_safety_cfg->stall_load_permille   = 600;
        out_safety_cfg->stall_pos_err_steps   = 25;     /* 位置未到位误差 >= 25 步 (约 2.2°) */
        out_safety_cfg->stall_max_speed_steps = 35;     /* 实际转速 < 35 steps/s 视为顶死停滞 */
        out_safety_cfg->stall_detect_time_ms  = 250U;   /* 持续 250ms 立即主动回退泄力 (远早于舵机内部 2s 卸载!) */
        out_safety_cfg->hold_torque_permille  = 700U;   /* 悬停保护时维持 70% 扭矩，稳托自重且低功耗 */
    }
}

int16_t arm_joint_angle_to_steps(const arm_joint_config_t *jcfg,
                                 float angle_deg,
                                 float *out_clamped_deg)
{
    if (jcfg == NULL) {
        return STS3215_CENTER_POS_STEP;
    }

    const float clamped_deg = arm_clamp_f(angle_deg, jcfg->min_angle_deg, jcfg->max_angle_deg);
    if (out_clamped_deg != NULL) {
        *out_clamped_deg = clamped_deg;
    }

    const float dir  = (jcfg->direction < 0) ? -1.0f : 1.0f;
    const float gear = (fabsf(jcfg->gear_ratio) > 0.001f) ? jcfg->gear_ratio : 1.0f;
    const float delta_steps = dir * clamped_deg * gear * STS3215_STEPS_PER_DEG;
    int32_t raw_steps = (int32_t)lroundf((float)jcfg->zero_offset_steps + delta_steps);

    if (raw_steps < STS3215_MIN_POS_STEP) {
        raw_steps = STS3215_MIN_POS_STEP;
    } else if (raw_steps > STS3215_MAX_POS_STEP) {
        raw_steps = STS3215_MAX_POS_STEP;
    }
    return (int16_t)raw_steps;
}

float arm_joint_steps_to_angle(const arm_joint_config_t *jcfg, int32_t steps)
{
    if (jcfg == NULL) {
        return 0.0f;
    }
    const float dir  = (jcfg->direction < 0) ? -1.0f : 1.0f;
    const float gear = (fabsf(jcfg->gear_ratio) > 0.001f) ? jcfg->gear_ratio : 1.0f;
    const float diff_steps = (float)(steps - (int32_t)jcfg->zero_offset_steps);
    return (diff_steps * STS3215_DEG_PER_STEP) / (dir * gear);
}

/* ============================================================================
 * 2. 初始化、遥测采集与后台安全守护任务
 * ============================================================================ */

/* 前置内部声明：从 NVS 加载专属停靠位 */
static esp_err_t arm_load_park_pose_from_nvs(arm_6dof_t *arm);

esp_err_t arm_6dof_init(arm_6dof_t *arm,
                        sts3215_drv_t *servo_drv,
                        const arm_joint_config_t joints_cfg[ARM_JOINT_COUNT],
                        const arm_safety_config_t *safety_cfg,
                        bool load_nvs_calib)
{
    if (arm == NULL || servo_drv == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(arm, 0, sizeof(*arm));
    arm->servo_drv = servo_drv;

    arm_joint_config_t def_joints[ARM_JOINT_COUNT];
    arm_safety_config_t def_safety;
    arm_6dof_get_default_config(def_joints, &def_safety);

    memcpy(arm->joints_cfg, (joints_cfg != NULL) ? joints_cfg : def_joints, sizeof(arm->joints_cfg));
    arm->safety_cfg = (safety_cfg != NULL) ? *safety_cfg : def_safety;

    /* 默认折叠安全停靠位 (J1=0°, J2=-75°大臂后收落座, J3=+80°小臂折叠贴拢, J4=+45°手腕微收, J5=0°, J6=10°微合) */
    const float default_park[ARM_JOINT_COUNT] = { 0.0f, -75.0f, 80.0f, 45.0f, 0.0f, 10.0f };
    memcpy(arm->park_pose_deg, default_park, sizeof(arm->park_pose_deg));

    arm->state_mutex = arm_mutex_create();
    if (arm->state_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    arm->is_initialized      = true;
    arm->speed_scale_percent = 100U;

    /* 若启用 NVS，尝试加载历史零点标定数据与专属停靠位数据 */
    if (load_nvs_calib) {
        esp_err_t nvs_err = arm_6dof_load_calib_from_nvs(arm);
        if (nvs_err == ESP_OK) {
            ESP_LOGI(TAG, "已从 NVS 加载机械臂历史标定参数");
        } else {
            ESP_LOGI(TAG, "NVS 中暂无历史标定数据，使用默认关节参数 (中位=2048)");
        }
        if (arm_load_park_pose_from_nvs(arm) == ESP_OK) {
            ESP_LOGI(TAG, "已从 NVS 加载用户标定的专属安全折叠停靠位");
        }
    }

    /* 上电第一要务：先广播关闭全部舵机力矩，防止意外锁死或上电跳变 */
    sts3215_set_torque(arm->servo_drv, STS_BROADCAST_ID, false);
    arm->state.torque_enabled = false;
    arm->state.estop_latched  = false;

    /* 初始化默认目标值为各轴 0° 中位，随后立即采集一次真实总线位置进行同步 */
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        arm->state.joints[i].target_angle_deg = 0.0f;
        arm->state.joints[i].target_steps     = arm->joints_cfg[i].zero_offset_steps;
    }

    esp_err_t tel_err = arm_6dof_refresh_telemetry(arm, NULL);
    if (tel_err == ESP_OK || tel_err == ESP_ERR_INVALID_RESPONSE) {
        arm_mutex_lock(arm);
        for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
            if (arm->state.joints[i].telemetry.online) {
                arm->state.joints[i].target_steps     = (int16_t)arm->state.joints[i].telemetry.position_steps;
                arm->state.joints[i].target_angle_deg = arm->state.joints[i].current_angle_deg;
                /* 预先配置各轴动态最大扭矩上限（特别是 J6 夹爪的柔性扭矩限制） */
                sts3215_set_torque_limit(arm->servo_drv,
                                         arm->joints_cfg[i].servo_id,
                                         arm->joints_cfg[i].max_torque_permille);
                /* 卸力状态下配置位置环 PID (参考 LeRobot SO-101: Kp=16, Kd=32, Ki=0，先读后写防损耗 EPROM) */
                esp_err_t pid_err = sts3215_set_pos_pid(arm->servo_drv, arm->joints_cfg[i].servo_id, 16U, 32U, 0U);
                if (pid_err != ESP_OK) {
                    ESP_LOGW(TAG, "舵机 ID=%u 位置环 PID 配置失败: %s",
                             arm->joints_cfg[i].servo_id, esp_err_to_name(pid_err));
                }
            }
        }
        arm_mutex_unlock(arm);
        ESP_LOGI(TAG, "机械臂初始化完成: 在线舵机 %u/%u, 母线平均电压 %.2f V (当前处于安全卸力态)",
                 arm->state.online_servo_count,
                 ARM_JOINT_COUNT,
                 arm->state.avg_bus_voltage_mv / 1000.0f);
    } else {
        ESP_LOGW(TAG, "机械臂初始化阶段暂未检测到舵机响应 (请检查 12V 供电开关或运行 diagnose 自动排查)");
    }

    return ESP_OK;
}

/**
 * @brief 内部核心辅助：根据已读取的实时遥测步数，将所有在线舵机立刻原地刹停悬停（不重新读总线，零延迟防砸机）
 */
static esp_err_t arm_apply_freeze_from_current_state(arm_6dof_t *arm, bool latch_estop)
{
    sts3215_pos_goal_t hold_goals[ARM_JOINT_COUNT];
    uint8_t            goal_cnt = 0;
    uint16_t           hold_torque = 700U;
    uint8_t            online_ids[ARM_JOINT_COUNT];

    arm_mutex_lock(arm);
    hold_torque = arm->safety_cfg.hold_torque_permille;
    if (hold_torque < 300U || hold_torque > 1000U) {
        hold_torque = 700U;
    }

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        arm->stall_since_ms[i] = 0ULL;
        if (arm->state.joints[i].telemetry.online) {
            int16_t cur_steps = (int16_t)arm->state.joints[i].telemetry.position_steps;
            if (cur_steps < STS3215_MIN_POS_STEP) cur_steps = STS3215_MIN_POS_STEP;
            if (cur_steps > STS3215_MAX_POS_STEP) cur_steps = STS3215_MAX_POS_STEP;

            arm->state.joints[i].target_steps     = cur_steps;
            arm->state.joints[i].target_angle_deg = arm->state.joints[i].current_angle_deg;
            arm->state.joints[i].stall_relieved   = true;

            online_ids[goal_cnt]                = arm->joints_cfg[i].servo_id;
            hold_goals[goal_cnt].id             = arm->joints_cfg[i].servo_id;
            hold_goals[goal_cnt].position_steps = cur_steps;
            hold_goals[goal_cnt].speed_steps_s  = 600U;
            hold_goals[goal_cnt].acc            = 180U;
            goal_cnt++;
        }
    }
    arm->state.torque_enabled = (goal_cnt > 0U);
    if (latch_estop) {
        arm->state.estop_latched = true;
    }
    arm_mutex_unlock(arm);

    if (goal_cnt == 0U) {
        return ESP_ERR_TIMEOUT;
    }

    /* 1. 先单帧 SYNC_WRITE 将 6 轴目标位置立即收回当前真实角度，瞬间消除堵转误差与大电流! */
    esp_err_t err = sts3215_sync_write_pos_ex(arm->servo_drv, hold_goals, goal_cnt);

    /* 2. 将承重关节动态扭矩收敛到安全维持值 (默认 70%，夹爪取更小值)，稳托机械臂且长期悬停不发烫 */
    for (uint8_t k = 0; k < goal_cnt; ++k) {
        uint16_t limit = hold_torque;
        if (online_ids[k] == arm->joints_cfg[ARM_JOINT_GRIPPER].servo_id &&
            arm->joints_cfg[ARM_JOINT_GRIPPER].max_torque_permille < limit) {
            limit = arm->joints_cfg[ARM_JOINT_GRIPPER].max_torque_permille;
        }
        sts3215_set_torque_limit(arm->servo_drv, online_ids[k], limit);
    }
    return err;
}

esp_err_t arm_6dof_refresh_telemetry(arm_6dof_t *arm, arm_state_snapshot_t *out_snap)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t ids[ARM_JOINT_COUNT];
    arm_joint_config_t local_cfg[ARM_JOINT_COUNT];

    arm_mutex_lock(arm);
    memcpy(local_cfg, arm->joints_cfg, sizeof(local_cfg));
    arm_mutex_unlock(arm);

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        ids[i] = local_cfg[i].servo_id;
    }

    sts3215_telemetry_t tels[ARM_JOINT_COUNT];
    uint8_t ok_cnt = 0;
    esp_err_t err = sts3215_sync_read_telemetry(arm->servo_drv,
                                                ids,
                                                ARM_JOINT_COUNT,
                                                tels,
                                                &ok_cnt);

    const uint64_t now_ms = sts_hal_millis();
    uint32_t volt_sum_mv       = 0;
    uint8_t  peak_temp         = 0;
    bool     need_critical_off = false;
    bool     need_freeze_estop = false;
    bool     stall_triggered   = false;

    /* 记录需要单独执行防堵转微回退的关节动作 (在锁外下发总线指令避免长时间占锁) */
    struct {
        bool     active;
        size_t   joint_idx;
        uint8_t  servo_id;
        int16_t  relief_steps;
        uint16_t hold_torque;
        int32_t  curr_ma;
        int16_t  load_pm;
    } relief_list[ARM_JOINT_COUNT];
    memset(relief_list, 0, sizeof(relief_list));

    arm_mutex_lock(arm);
    const arm_safety_config_t scfg = arm->safety_cfg;

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        if (!tels[i].online) {
            arm->state.joints[i].telemetry.online = false;
            arm->stall_since_ms[i] = 0ULL;
            continue;
        }

        /*
         * 【第 1 重防护：总线瞬态干扰错包守门员 (Physical Plausibility & Slew Filter)】
         * 飞特单字节累加和 Checksum 在 6 轴大电流齐动瞬间，偶发双字节互补位翻转可能“伪通过”校验（例如读出 150°C 假温度）。
         * 物理边界校验：
         *   1. STS3215 片上 NTC 有效量程为 1°C ~ 100°C（读出 0°C 或 >100°C 如 150°C 必为错包！）
         *   2. 12V 母线供电有效物理窗口 4.5V ~ 18.0V（超出必为错包！）
         *   3. 单圈绝对位置必须在 0 ~ 4095 之间
         *   4. 热力学惯性约束：单次 50ms 轮询内真实芯片温升绝不可能突变超过 ±15°C！
         * 若命中以上任一异常，判定本帧为半双工电磁干扰废包，直接丢弃本帧并沿用上一帧干净遥测，绝不误触发断电掉臂！
         */
        const bool impossible_frame =
            (tels[i].temperature_c == 0U || tels[i].temperature_c > 100U) ||
            (tels[i].voltage_mv < 4500U  || tels[i].voltage_mv > 18000U)  ||
            (tels[i].position_steps < STS3215_MIN_POS_STEP || tels[i].position_steps > STS3215_MAX_POS_STEP);

        const uint8_t prev_temp = arm->last_valid_temp_c[i];
        const bool impossible_temp_jump =
            (prev_temp > 0U) && (abs((int)tels[i].temperature_c - (int)prev_temp) > 15);

        if (impossible_frame || impossible_temp_jump) {
            ESP_LOGW(TAG, "[遥测滤波] 丢弃 %s (ID=%u) 疑似总线干扰错包 (读出 Temp=%u°C, 上次=%u°C, Volt=%umV, Pos=%ld)",
                     arm->joints_cfg[i].name,
                     arm->joints_cfg[i].servo_id,
                     tels[i].temperature_c,
                     prev_temp,
                     tels[i].voltage_mv,
                     (long)tels[i].position_steps);
            if (arm->state.joints[i].telemetry.online) {
                /* 保留上一帧干净物理量参与统计，防止状态表闪烁 */
                volt_sum_mv += arm->state.joints[i].telemetry.voltage_mv;
                if (arm->state.joints[i].telemetry.temperature_c > peak_temp) {
                    peak_temp = arm->state.joints[i].telemetry.temperature_c;
                }
            }
            continue;
        }

        /* 通过合理性校验，更新有效历史温度与实时状态 */
        arm->last_valid_temp_c[i]      = tels[i].temperature_c;
        arm->state.joints[i].telemetry = tels[i];

        arm->state.joints[i].current_angle_deg =
            arm_joint_steps_to_angle(&arm->joints_cfg[i], tels[i].position_steps);
        volt_sum_mv += tels[i].voltage_mv;
        if (tels[i].temperature_c > peak_temp) {
            peak_temp = tels[i].temperature_c;
        }

        /*
         * 【第 2 重防护：多周期连续确认防抖滤波 (Consecutive Sample Debounce)】
         * A. 极限防烧毁断电 (>= 78°C)：必须连续 8 次有效采样 (约 400ms) 均稳定 >= 78°C 才允许真正断电卸力！
         * B. 常规过温 (>= 68°C) 或硬件过流/过载故障位：必须连续 4 次有效采样 (约 200ms) 才触发 Freeze Hold 悬停！
         */
        if (scfg.critical_unload_temp_c > 0U &&
            tels[i].temperature_c >= scfg.critical_unload_temp_c) {
            if (arm->critical_temp_streak[i] < 250U) {
                arm->critical_temp_streak[i]++;
            }
            if (arm->critical_temp_streak[i] >= 8U) {
                need_critical_off = true;
            }
        } else {
            arm->critical_temp_streak[i] = 0U;
        }

        if (tels[i].temperature_c >= scfg.max_temperature_c ||
            (tels[i].fault_flags & (STS_FAULT_OVER_TEMP | STS_FAULT_OVER_CURRENT | STS_FAULT_OVERLOAD))) {
            if (arm->fault_estop_streak[i] < 250U) {
                arm->fault_estop_streak[i]++;
            }
            if (arm->fault_estop_streak[i] >= 4U) {
                need_freeze_estop = true;
            }
        } else {
            arm->fault_estop_streak[i] = 0U;
        }

        /*
         * C. 方案 3: 250ms 智能防堵转/碰撞回退检测 (仅在扭矩使能且非夹爪关节上启用，因为夹爪夹紧物体本就会受阻)
         * 判定条件:
         *   1. 距离目标步数误差 |target - pos| >= stall_pos_err_steps (默认 25 步 ≈ 2.2°)
         *   2. 电机正承受高应力: |电流| >= stall_current_ma (1100mA) 或 |负载| >= stall_load_permille (60%)
         *   3. 输出轴已被卡死几乎不转: |实际速度| <= stall_max_speed_steps (35 steps/s)
         *   4. 上述状态持续时间 >= stall_detect_time_ms (默认 250ms)
         */
        if (scfg.enable_stall_guard && arm->state.torque_enabled && i != ARM_JOINT_GRIPPER) {
            const int32_t signed_err = (int32_t)arm->state.joints[i].target_steps - tels[i].position_steps;
            const int32_t abs_err    = abs(signed_err);
            const int32_t abs_curr   = abs(tels[i].current_ma);
            const int32_t abs_load   = abs((int)tels[i].load_permille);
            const int32_t abs_spd    = abs(tels[i].speed_steps_s);

            const bool high_effort = (abs_curr >= scfg.stall_current_ma) ||
                                     (abs_load >= (int32_t)scfg.stall_load_permille);
            const bool stuck_still = (abs_err >= scfg.stall_pos_err_steps) &&
                                     (abs_spd <= scfg.stall_max_speed_steps);

            if (high_effort && stuck_still) {
                if (arm->stall_since_ms[i] == 0ULL) {
                    arm->stall_since_ms[i] = now_ms;
                } else if ((now_ms - arm->stall_since_ms[i]) >= (uint64_t)scfg.stall_detect_time_ms) {
                    /*
                     * 捕获到真实顶死/碰撞!
                     * 立即把该关节目标位置撤回到当前真实位置，并朝受阻反方向微退 8 步 (约 0.7°) 彻底释放结构件挤压应力!
                     */
                    int32_t backoff = (signed_err > 0) ? -8 : 8;
                    int32_t safe_pos = tels[i].position_steps + backoff;
                    if (safe_pos < STS3215_MIN_POS_STEP) safe_pos = STS3215_MIN_POS_STEP;
                    if (safe_pos > STS3215_MAX_POS_STEP) safe_pos = STS3215_MAX_POS_STEP;

                    arm->state.joints[i].target_steps      = (int16_t)safe_pos;
                    arm->state.joints[i].target_angle_deg  = arm_joint_steps_to_angle(&arm->joints_cfg[i], safe_pos);
                    arm->state.joints[i].stall_relieved    = true;
                    arm->state.stall_event_count          += 1U;
                    arm->stall_since_ms[i]                 = 0ULL;

                    relief_list[i].active       = true;
                    relief_list[i].joint_idx    = i;
                    relief_list[i].servo_id     = arm->joints_cfg[i].servo_id;
                    relief_list[i].relief_steps = (int16_t)safe_pos;
                    relief_list[i].hold_torque  = scfg.hold_torque_permille;
                    relief_list[i].curr_ma      = tels[i].current_ma;
                    relief_list[i].load_pm      = tels[i].load_permille;
                    stall_triggered             = true;
                }
            } else {
                arm->stall_since_ms[i] = 0ULL;
            }
        } else {
            arm->stall_since_ms[i] = 0ULL;
        }
    }

    arm->state.online_servo_count = ok_cnt;
    arm->state.avg_bus_voltage_mv = (ok_cnt > 0 && volt_sum_mv > 0) ? (uint16_t)(volt_sum_mv / ok_cnt) : arm->state.avg_bus_voltage_mv;
    arm->state.peak_temperature_c = peak_temp;
    arm->state.last_update_ms     = now_ms;

    const bool run_auto_freeze = need_freeze_estop && scfg.auto_estop_on_fault && !arm->state.estop_latched;
    if (out_snap != NULL) {
        *out_snap = arm->state;
    }
    arm_mutex_unlock(arm);

    /* 优先级 1: 若真实有效温度连续 8 次采样稳定突破 78°C 芯片烧毁红线，才执行断电卸力 */
    if (need_critical_off) {
        ESP_LOGE(TAG, "!!! 舵机真实温度持续达到危险极值 (%u°C >= %u°C)，执行紧急断电卸力防烧毁 !!!",
                 peak_temp, scfg.critical_unload_temp_c);
        arm_6dof_emergency_unload(arm);
        return err;
    }

    /* 优先级 2: 若触发硬件过载/过流/68°C温升告警，执行方案 1 原地锁位悬停 (防掉臂砸机 + 瞬间降流) */
    if (run_auto_freeze) {
        ESP_LOGW(TAG, "检测到舵机过流/过载/温升告警! 已执行 [Freeze Hold 原地锁位悬停]，防止机械臂坠落并消除堵转电流!");
        arm_apply_freeze_from_current_state(arm, true);
        if (out_snap != NULL) {
            arm_6dof_get_cached_state(arm, out_snap);
        }
        return err;
    }

    /* 优先级 3: 若 250ms 防堵转保护捕获到顶死限位或半途碰撞，先锁存急停稳住其余关节，再对堵转轴执行微回退泄力 */
    if (stall_triggered) {
        arm_apply_freeze_from_current_state(arm, true);
        for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
            if (relief_list[i].active) {
                sts3215_set_torque_limit(arm->servo_drv, relief_list[i].servo_id, relief_list[i].hold_torque);
                sts3215_write_pos_ex(arm->servo_drv, relief_list[i].servo_id, relief_list[i].relief_steps, 500U, 150U);
                ESP_LOGW(TAG, "[防堵转保护触发] %s (ID=%u, 电流=%ldmA, 负载=%.1f%%) 疑似顶到限位或障碍物! 已锁存急停并自动微退泄力",
                         local_cfg[i].name,
                         relief_list[i].servo_id,
                         (long)relief_list[i].curr_ma,
                         relief_list[i].load_pm / 10.0f);
            }
        }
        if (out_snap != NULL) {
            arm_6dof_get_cached_state(arm, out_snap);
        }
    }

    return err;
}

esp_err_t arm_6dof_get_cached_state(arm_6dof_t *arm, arm_state_snapshot_t *out_snap)
{
    if (arm == NULL || !arm->is_initialized || out_snap == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    arm_mutex_lock(arm);
    *out_snap = arm->state;
    arm_mutex_unlock(arm);
    return ESP_OK;
}

#ifndef STS_HOST_UNIT_TEST
/**
 * @brief 后台安全监控与遥测同步 FreeRTOS 任务函数 (20Hz 实时守护)
 */
static void arm_monitor_task_entry(void *arg)
{
    arm_6dof_t *arm = (arm_6dof_t *)arg;
    uint32_t low_volt_warn_divider = 0;

    ESP_LOGI(TAG, "后台安全与防堵转守护任务已启动 (周期=%lu ms, 堵转回退阈值=%lu ms)",
             (unsigned long)arm->safety_cfg.monitor_period_ms,
             (unsigned long)arm->safety_cfg.stall_detect_time_ms);

    while (arm->monitor_running) {
        arm_state_snapshot_t snap;
        esp_err_t err = arm_6dof_refresh_telemetry(arm, &snap);

        if ((err == ESP_OK || err == ESP_ERR_INVALID_RESPONSE) && snap.online_servo_count > 0) {
            if (snap.avg_bus_voltage_mv > 0 &&
                snap.avg_bus_voltage_mv < arm->safety_cfg.min_bus_voltage_mv) {
                /* 每隔 100 次轮询（约 5 秒）提示一次欠压，避免刷屏 */
                if ((low_volt_warn_divider++ % 100U) == 0U) {
                    ESP_LOGW(TAG, "12V 母线电压偏低: %.2f V (阈值 %.2f V)，请检查 12V 电源适配器!",
                             snap.avg_bus_voltage_mv / 1000.0f,
                             arm->safety_cfg.min_bus_voltage_mv / 1000.0f);
                }
            } else {
                low_volt_warn_divider = 0;
            }
        }

        uint32_t period = arm->safety_cfg.monitor_period_ms;
        vTaskDelay(pdMS_TO_TICKS(period >= 20U ? period : 20U));
    }

    arm->monitor_task_handle = NULL;
    vTaskDelete(NULL);
}
#endif

esp_err_t arm_6dof_start_monitor(arm_6dof_t *arm, uint32_t task_prio, uint32_t stack_bytes)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
#ifndef STS_HOST_UNIT_TEST
    if (arm->monitor_running) {
        return ESP_OK;
    }
    arm->monitor_running = true;
    BaseType_t ok = xTaskCreate(arm_monitor_task_entry,
                                "arm_mon_task",
                                (stack_bytes >= 3072U) ? stack_bytes : 4096U,
                                arm,
                                (UBaseType_t)task_prio,
                                (TaskHandle_t *)&arm->monitor_task_handle);
    if (ok != pdPASS) {
        arm->monitor_running = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
#else
    (void)task_prio;
    (void)stack_bytes;
    return ESP_OK;
#endif
}

esp_err_t arm_6dof_stop_monitor(arm_6dof_t *arm)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    arm->monitor_running = false;
    while (arm->monitor_task_handle != NULL) {
        sts_hal_delay_ms(10);
    }
    return ESP_OK;
}

/* ============================================================================
 * 3. 急停(原地锁位悬停)、扭矩控制与时间对齐多轴同步运动规划实现
 * ============================================================================ */

esp_err_t arm_6dof_freeze_hold(arm_6dof_t *arm, bool latch_estop)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    /* 先快速同步一次最新真实编码器位置（此时暂时屏蔽自动触发递归），再把目标全部锁回当前位置 */
    arm_mutex_lock(arm);
    const bool saved_auto = arm->safety_cfg.auto_estop_on_fault;
    arm->safety_cfg.auto_estop_on_fault = false;
    arm_mutex_unlock(arm);

    arm_6dof_refresh_telemetry(arm, NULL);

    arm_mutex_lock(arm);
    arm->safety_cfg.auto_estop_on_fault = saved_auto;
    arm_mutex_unlock(arm);

    esp_err_t err = arm_apply_freeze_from_current_state(arm, latch_estop);
    ESP_LOGW(TAG, ">>> [Freeze Hold 原地刹停已执行] 6轴已锁定在当前姿态悬停支撑 (防坠落砸机, 急停锁存=%s) <<<",
             latch_estop ? "YES" : "NO");
    return err;
}

esp_err_t arm_6dof_emergency_stop(arm_6dof_t *arm)
{
    /* 方案 1: 默认急停采用 Freeze Hold 原地柔顺刹停悬停，彻底告别断电自由落体砸坏机械臂! */
    return arm_6dof_freeze_hold(arm, true);
}

esp_err_t arm_6dof_emergency_unload(arm_6dof_t *arm)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = sts3215_set_torque(arm->servo_drv, STS_BROADCAST_ID, false);

    arm_mutex_lock(arm);
    arm->state.torque_enabled = false;
    arm->state.estop_latched  = true;
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        arm->stall_since_ms[i]       = 0ULL;
        arm->critical_temp_streak[i] = 0U;
        arm->fault_estop_streak[i]   = 0U;
    }
    arm_mutex_unlock(arm);

    ESP_LOGW(TAG, ">>> [紧急卸力已执行] 全臂扭矩已关闭并锁存急停 (请注意手扶防止下落) <<<");
    return err;
}

esp_err_t arm_6dof_clear_estop(arm_6dof_t *arm)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    arm_mutex_lock(arm);
    arm->state.estop_latched = false;
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        arm->critical_temp_streak[i] = 0U;
        arm->fault_estop_streak[i]   = 0U;
    }
    arm_mutex_unlock(arm);
    ESP_LOGI(TAG, "急停锁存已解除");
    return ESP_OK;
}

esp_err_t arm_6dof_set_torque_all(arm_6dof_t *arm, bool enable)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (enable) {
        /* 上力前先读取一次当前手掰后的真实位置作为新目标基准，防止上力瞬间弹回旧位置 */
        arm_6dof_refresh_telemetry(arm, NULL);

        uint8_t ids[ARM_JOINT_COUNT];
        arm_mutex_lock(arm);
        for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
            ids[i] = arm->joints_cfg[i].servo_id;
            if (arm->state.joints[i].telemetry.online) {
                arm->state.joints[i].target_steps     = (int16_t)arm->state.joints[i].telemetry.position_steps;
                arm->state.joints[i].target_angle_deg = arm->state.joints[i].current_angle_deg;
                sts3215_set_torque_limit(arm->servo_drv,
                                         arm->joints_cfg[i].servo_id,
                                         arm->joints_cfg[i].max_torque_permille);
            }
        }
        arm_mutex_unlock(arm);

        esp_err_t err = sts3215_sync_set_torque(arm->servo_drv, ids, ARM_JOINT_COUNT, true);
        if (err == ESP_OK) {
            arm_mutex_lock(arm);
            arm->state.torque_enabled = true;
            arm->state.estop_latched  = false;
            arm_mutex_unlock(arm);
        }
        return err;
    } else {
        esp_err_t err = sts3215_set_torque(arm->servo_drv, STS_BROADCAST_ID, false);
        arm_mutex_lock(arm);
        arm->state.torque_enabled = false;
        arm_mutex_unlock(arm);
        return err;
    }
}

esp_err_t arm_6dof_set_joint_torque(arm_6dof_t *arm, arm_joint_index_t joint_index, bool enable)
{
    if (arm == NULL || !arm->is_initialized || (size_t)joint_index >= ARM_JOINT_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t servo_id = arm->joints_cfg[joint_index].servo_id;
    return sts3215_set_torque(arm->servo_drv, servo_id, enable);
}

/**
 * @brief 内部辅助函数：为单个位移量 `delta_steps` 和期望耗时 `duration_ms` 计算对称梯形速度与加速度寄存器值
 */
static void arm_compute_trapezoid_profile(uint32_t delta_steps,
                                          float total_sec,
                                          float ramp_sec,
                                          uint16_t max_speed_limit,
                                          uint8_t fallback_acc,
                                          uint16_t *out_speed,
                                          uint8_t *out_acc)
{
    if (delta_steps == 0U || total_sec <= 0.001f) {
        /* 位移为 0 时绝不能写 Speed=0（飞特固件中 0 表示最大不限速），给定低速平稳保持值 */
        *out_speed = ARM_MIN_SAFE_SPEED_STEPS_S;
        *out_acc   = fallback_acc;
        return;
    }

    float denom = total_sec - ramp_sec;
    if (denom < 0.02f) {
        denom = 0.02f;
    }

    float v_req = (float)delta_steps / denom;
    if (v_req < (float)ARM_MIN_SAFE_SPEED_STEPS_S) {
        v_req = (float)ARM_MIN_SAFE_SPEED_STEPS_S;
    }
    if (v_req > (float)max_speed_limit) {
        v_req = (float)max_speed_limit;
    }

    float a_req_steps_s2 = (ramp_sec > 0.01f) ? (v_req / ramp_sec) : ((float)fallback_acc * 100.0f);
    int32_t acc_reg = (int32_t)lroundf(a_req_steps_s2 / 100.0f);
    if (acc_reg < 12) {
        acc_reg = 12;
    } else if (acc_reg > (int32_t)STS3215_MAX_ACC_VAL) {
        acc_reg = (int32_t)STS3215_MAX_ACC_VAL;
    }
    if (fallback_acc > 0U && acc_reg > (int32_t)fallback_acc) {
        acc_reg = (int32_t)fallback_acc;
    }

    *out_speed = (uint16_t)lroundf(v_req);
    *out_acc   = (uint8_t)acc_reg;
}

esp_err_t arm_6dof_move_single_joint(arm_6dof_t *arm,
                                     arm_joint_index_t joint_index,
                                     float angle_deg,
                                     uint32_t duration_ms)
{
    if (arm == NULL || !arm->is_initialized || (size_t)joint_index >= ARM_JOINT_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }

    arm_mutex_lock(arm);
    if (arm->state.estop_latched) {
        arm_mutex_unlock(arm);
        ESP_LOGE(TAG, "当前处于急停锁存态，拒绝执行运动指令! 请先执行 clear_estop 或 torque on");
        return ESP_ERR_INVALID_STATE;
    }
    const bool was_torque_on = arm->state.torque_enabled;
    arm_mutex_unlock(arm);

    /* 若此前整臂处于卸力态，单动某一个轴前先将全部承重支撑轴锁定在当前位置，防止单轴动作反作用力导致大臂下坠! */
    if (!was_torque_on) {
        arm_6dof_set_torque_all(arm, true);
    }

    arm_mutex_lock(arm);
    const arm_joint_config_t jcfg = arm->joints_cfg[joint_index];
    const uint16_t scale_pct      = arm->speed_scale_percent;
    const bool need_restore       = arm->state.joints[joint_index].stall_relieved;
    int32_t start_steps = arm->state.joints[joint_index].telemetry.online
                              ? arm->state.joints[joint_index].telemetry.position_steps
                              : arm->state.joints[joint_index].target_steps;
    arm_mutex_unlock(arm);

    float clamped_deg = 0.0f;
    const int16_t goal_steps = arm_joint_angle_to_steps(&jcfg, angle_deg, &clamped_deg);
    const uint32_t delta = (uint32_t)abs((int)goal_steps - (int)start_steps);

    uint32_t scaled_max_spd = ((uint32_t)jcfg.max_speed_steps_s * scale_pct) / 100U;
    if (scaled_max_spd > STS3215_MAX_SPEED_STEPS_S) {
        scaled_max_spd = STS3215_MAX_SPEED_STEPS_S;
    } else if (scaled_max_spd < ARM_MIN_SAFE_SPEED_STEPS_S) {
        scaled_max_spd = ARM_MIN_SAFE_SPEED_STEPS_S;
    }

    uint16_t speed_cmd = (uint16_t)((scaled_max_spd * 3U) / 4U);
    uint8_t  acc_cmd   = jcfg.default_acc;

    if (duration_ms > 0U) {
        float total_sec = ((float)duration_ms / 1000.0f) * (100.0f / (float)scale_pct);
        if (total_sec < 0.05f) {
            total_sec = 0.05f;
        }
        float ramp_sec  = fminf(0.20f * total_sec, 0.22f);
        arm_compute_trapezoid_profile(delta,
                                      total_sec,
                                      ramp_sec,
                                      (uint16_t)scaled_max_spd,
                                      jcfg.default_acc,
                                      &speed_cmd,
                                      &acc_cmd);
    }

    /* 仅当该轴此前触发过 Freeze/防堵转降扭保护时，才恢复其额定动态扭矩上限，避免覆盖夹爪自定义限扭 */
    if (need_restore) {
        sts3215_set_torque_limit(arm->servo_drv, jcfg.servo_id, jcfg.max_torque_permille);
    }

    esp_err_t err = sts3215_write_pos_ex(arm->servo_drv, jcfg.servo_id, goal_steps, speed_cmd, acc_cmd);
    if (err == ESP_OK) {
        arm_mutex_lock(arm);
        arm->state.joints[joint_index].target_angle_deg = clamped_deg;
        arm->state.joints[joint_index].target_steps     = goal_steps;
        arm->state.joints[joint_index].stall_relieved   = false;
        arm->stall_since_ms[joint_index]                = 0ULL;
        arm->state.torque_enabled                       = true;
        arm_mutex_unlock(arm);
    }
    return err;
}

esp_err_t arm_6dof_move_joints_sync(arm_6dof_t *arm,
                                    const float target_angles_deg[ARM_JOINT_COUNT],
                                    uint32_t duration_ms)
{
    if (arm == NULL || !arm->is_initialized || target_angles_deg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    arm_joint_config_t local_cfg[ARM_JOINT_COUNT];
    int32_t start_steps[ARM_JOINT_COUNT];
    bool    need_restore_torque[ARM_JOINT_COUNT];
    uint16_t scale_pct = 100U;

    arm_mutex_lock(arm);
    if (arm->state.estop_latched) {
        arm_mutex_unlock(arm);
        ESP_LOGE(TAG, "急停锁存中，拒绝执行六轴联动! 请先解除急停 (clear_estop)");
        return ESP_ERR_INVALID_STATE;
    }
    scale_pct = arm->speed_scale_percent;
    memcpy(local_cfg, arm->joints_cfg, sizeof(local_cfg));
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        start_steps[i] = arm->state.joints[i].telemetry.online
                             ? arm->state.joints[i].telemetry.position_steps
                             : arm->state.joints[i].target_steps;
        need_restore_torque[i] = arm->state.joints[i].stall_relieved;
    }
    arm_mutex_unlock(arm);

    if (duration_ms == 0U) {
        duration_ms = ARM_DEFAULT_MOVE_DURATION_MS;
    }

    float   clamped_deg[ARM_JOINT_COUNT];
    int16_t goal_steps[ARM_JOINT_COUNT];
    uint32_t deltas[ARM_JOINT_COUNT];
    uint16_t eff_max_spd[ARM_JOINT_COUNT];

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        goal_steps[i] = arm_joint_angle_to_steps(&local_cfg[i], target_angles_deg[i], &clamped_deg[i]);
        deltas[i]     = (uint32_t)abs((int)goal_steps[i] - (int)start_steps[i]);
        uint32_t smax = ((uint32_t)local_cfg[i].max_speed_steps_s * scale_pct) / 100U;
        if (smax > 4000U) {
            smax = 4000U;
        } else if (smax < ARM_MIN_SAFE_SPEED_STEPS_S) {
            smax = ARM_MIN_SAFE_SPEED_STEPS_S;
        }
        eff_max_spd[i] = (uint16_t)smax;
        if (need_restore_torque[i]) {
            sts3215_set_torque_limit(arm->servo_drv, local_cfg[i].servo_id, local_cfg[i].max_torque_permille);
        }
    }

    /*
     * 校验期望时间是否会导致某个大跨度关节超出其最高限速：
     * 若超出，则自动等比例延长全局运动时间 `total_sec`，使所有 6 个轴依然严格保持同一时刻到达！
     */
    float total_sec = ((float)duration_ms / 1000.0f) * (100.0f / (float)scale_pct);
    if (total_sec < 0.05f) {
        total_sec = 0.05f;
    }
    float ramp_sec = fminf(0.20f * total_sec, 0.22f);

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        if (deltas[i] == 0U) {
            continue;
        }
        const float min_cruise_denom = (float)deltas[i] / (float)eff_max_spd[i];
        const float min_needed_sec   = min_cruise_denom + ramp_sec;
        if (min_needed_sec > total_sec) {
            total_sec = min_needed_sec;
            ramp_sec  = fminf(0.20f * total_sec, 0.22f);
        }
    }

    sts3215_pos_goal_t sync_goals[ARM_JOINT_COUNT];
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        sync_goals[i].id             = local_cfg[i].servo_id;
        sync_goals[i].position_steps = goal_steps[i];
        arm_compute_trapezoid_profile(deltas[i],
                                      total_sec,
                                      ramp_sec,
                                      eff_max_spd[i],
                                      local_cfg[i].default_acc,
                                      &sync_goals[i].speed_steps_s,
                                      &sync_goals[i].acc);
    }

    /* 单帧 SYNC_WRITE 广播同时下发 6 轴轨迹参数 */
    esp_err_t err = sts3215_sync_write_pos_ex(arm->servo_drv, sync_goals, ARM_JOINT_COUNT);
    if (err == ESP_OK) {
        arm_mutex_lock(arm);
        for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
            arm->state.joints[i].target_angle_deg = clamped_deg[i];
            arm->state.joints[i].target_steps     = goal_steps[i];
            arm->state.joints[i].stall_relieved   = false;
        }
        arm->state.torque_enabled = true;
        arm_mutex_unlock(arm);
    }
    return err;
}

esp_err_t arm_6dof_move_home(arm_6dof_t *arm, uint32_t duration_ms)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    /* J1 ~ J6 (含末端夹爪) 全部平滑归回标定零位 0.0° (超出折叠缓冲垫的部分由安全限位自然钳位) */
    const float home_angles[ARM_JOINT_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    return arm_6dof_move_joints_sync(arm, home_angles, (duration_ms > 0U) ? duration_ms : 650U);
}

esp_err_t arm_6dof_set_gripper(arm_6dof_t *arm,
                               float open_percent,
                               uint16_t torque_permille,
                               uint32_t duration_ms)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    const float ratio = arm_clamp_f(open_percent, 0.0f, 100.0f) / 100.0f;

    arm_mutex_lock(arm);
    const bool estop     = arm->state.estop_latched;
    const bool torque_on = arm->state.torque_enabled;
    arm_mutex_unlock(arm);

    if (estop) {
        ESP_LOGE(TAG, "急停锁存中，拒绝执行夹爪指令! 请先执行 clear_estop");
        return ESP_ERR_INVALID_STATE;
    }
    if (!torque_on) {
        arm_6dof_set_torque_all(arm, true);
    }

    arm_mutex_lock(arm);
    const arm_joint_config_t gcfg = arm->joints_cfg[ARM_JOINT_GRIPPER];
    arm->state.joints[ARM_JOINT_GRIPPER].stall_relieved = false;
    arm_mutex_unlock(arm);

    const uint16_t limit_to_apply = (torque_permille > 0U) ? torque_permille : gcfg.max_torque_permille;
    sts3215_set_torque_limit(arm->servo_drv, gcfg.servo_id, limit_to_apply);

    const float target_deg = gcfg.min_angle_deg + ratio * (gcfg.max_angle_deg - gcfg.min_angle_deg);
    return arm_6dof_move_single_joint(arm,
                                      ARM_JOINT_GRIPPER,
                                      target_deg,
                                      (duration_ms > 0U) ? duration_ms : 280U);
}

esp_err_t arm_6dof_set_speed_scale(arm_6dof_t *arm, uint16_t scale_percent)
{
    if (arm == NULL || !arm->is_initialized || scale_percent < 10U || scale_percent > 200U) {
        return ESP_ERR_INVALID_ARG;
    }
    arm_mutex_lock(arm);
    arm->speed_scale_percent = scale_percent;
    arm_mutex_unlock(arm);
    ESP_LOGI(TAG, "全局运动速度倍率已更新为 %u%%", scale_percent);
    return ESP_OK;
}

/* ============================================================================
 * 方案 4: 安全折叠停靠位 (Park Pose) 设置、手掰示教与一键归位自动卸力实现
 * ============================================================================ */

static esp_err_t arm_save_park_pose_to_nvs(arm_6dof_t *arm)
{
    arm_nvs_park_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = ARM_NVS_PARK_MAGIC;

    arm_mutex_lock(arm);
    memcpy(blob.park_pose_deg, arm->park_pose_deg, sizeof(blob.park_pose_deg));
    arm_mutex_unlock(arm);

    blob.checksum = arm_calc_fnv1a(&blob, offsetof(arm_nvs_park_blob_t, checksum));

#ifndef STS_HOST_UNIT_TEST
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(ARM_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(handle, ARM_NVS_PARK_KEY, &blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
#else
    (void)blob;
    return ESP_OK;
#endif
}

static esp_err_t arm_load_park_pose_from_nvs(arm_6dof_t *arm)
{
#ifndef STS_HOST_UNIT_TEST
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(ARM_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return err;
    }
    arm_nvs_park_blob_t blob;
    size_t len = sizeof(blob);
    err = nvs_get_blob(handle, ARM_NVS_PARK_KEY, &blob, &len);
    nvs_close(handle);

    if (err != ESP_OK) {
        return err;
    }
    if (len != sizeof(blob) ||
        blob.magic != ARM_NVS_PARK_MAGIC ||
        blob.checksum != arm_calc_fnv1a(&blob, offsetof(arm_nvs_park_blob_t, checksum))) {
        return ESP_ERR_INVALID_CRC;
    }

    arm_mutex_lock(arm);
    memcpy(arm->park_pose_deg, blob.park_pose_deg, sizeof(arm->park_pose_deg));
    arm->state.has_custom_park_pose = true;
    arm_mutex_unlock(arm);
    return ESP_OK;
#else
    (void)arm;
    return ESP_ERR_NOT_FOUND;
#endif
}

esp_err_t arm_6dof_set_park_pose(arm_6dof_t *arm,
                                 const float park_angles[ARM_JOINT_COUNT],
                                 bool save_to_nvs)
{
    if (arm == NULL || !arm->is_initialized || park_angles == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    arm_mutex_lock(arm);
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        arm->park_pose_deg[i] = arm_clamp_f(park_angles[i],
                                            arm->joints_cfg[i].min_angle_deg,
                                            arm->joints_cfg[i].max_angle_deg);
    }
    if (save_to_nvs) {
        arm->state.has_custom_park_pose = true;
    }
    arm_mutex_unlock(arm);

    if (save_to_nvs) {
        return arm_save_park_pose_to_nvs(arm);
    }
    return ESP_OK;
}

esp_err_t arm_6dof_teach_park_pose_current(arm_6dof_t *arm, bool save_to_nvs)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    arm_state_snapshot_t snap;
    esp_err_t err = arm_6dof_refresh_telemetry(arm, &snap);
    if (err != ESP_OK || snap.online_servo_count != ARM_JOINT_COUNT) {
        ESP_LOGE(TAG, "保存停靠位失败: 需要全部 6 颗舵机在线 (当前在线 %u/6)", snap.online_servo_count);
        return ESP_ERR_INVALID_STATE;
    }

    float current_pose[ARM_JOINT_COUNT];
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        current_pose[i] = snap.joints[i].current_angle_deg;
    }

    err = arm_6dof_set_park_pose(arm, current_pose, save_to_nvs);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "已将当前折叠姿态记录为安全停靠位: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f]°",
                 arm->park_pose_deg[0], arm->park_pose_deg[1], arm->park_pose_deg[2],
                 arm->park_pose_deg[3], arm->park_pose_deg[4], arm->park_pose_deg[5]);
    }
    return err;
}

esp_err_t arm_6dof_park_and_relax(arm_6dof_t *arm, uint32_t duration_ms, bool relax_on_arrival)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    float target_park[ARM_JOINT_COUNT];
    uint32_t prev_stall_cnt = 0;

    arm_mutex_lock(arm);
    memcpy(target_park, arm->park_pose_deg, sizeof(target_park));
    prev_stall_cnt = arm->state.stall_event_count;
    arm_mutex_unlock(arm);

    const uint32_t move_ms = (duration_ms > 0U) ? duration_ms : 1200U;
    ESP_LOGI(TAG, "正在平滑折叠回安全停靠位 (耗时 %lu ms)...", (unsigned long)move_ms);

    esp_err_t err = arm_6dof_move_joints_sync(arm, target_park, move_ms);
    if (err != ESP_OK) {
        return err;
    }

    /*
     * 轮询等待全部关节平稳到位:
     * - 判定到位条件: 各在线关节误差 < 35 步 (约 3°) 且舵机 is_moving == false；
     * - 安全保护: 若归位途中触发了急停或防堵转保护，立即中止自动卸力，保持原地悬停防止半空掉臂!
     */
    const uint64_t wait_budget_ms = (uint64_t)move_ms + 900ULL;
    const uint64_t start_ms       = sts_hal_millis();
    uint8_t settled_streak        = 0;

    while ((sts_hal_millis() - start_ms) < wait_budget_ms) {
        sts_hal_delay_ms(40U);

        arm_state_snapshot_t snap;
        if (arm->monitor_running) {
            arm_6dof_get_cached_state(arm, &snap);
        } else {
            arm_6dof_refresh_telemetry(arm, &snap);
        }

        if (snap.estop_latched || snap.stall_event_count > prev_stall_cnt) {
            ESP_LOGW(TAG, "停靠途中检测到受阻或急停，已中止自动卸力并维持当前支撑姿态!");
            return ESP_ERR_INVALID_STATE;
        }

        bool all_settled = (snap.online_servo_count > 0U);
        for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
            if (!snap.joints[i].telemetry.online) {
                continue;
            }
            const int32_t pos_err = abs((int)snap.joints[i].target_steps - snap.joints[i].telemetry.position_steps);
            if (pos_err > 35 || snap.joints[i].telemetry.is_moving) {
                all_settled = false;
                break;
            }
        }

        if (all_settled) {
            settled_streak++;
            if (settled_streak >= 2U) {
                break; /* 连续两次确认停稳落座 */
            }
        } else {
            settled_streak = 0;
        }
    }

    if (relax_on_arrival) {
        err = arm_6dof_set_torque_all(arm, false);
        ESP_LOGI(TAG, "机械臂已平稳落座停靠位并自动关闭全部扭矩 (零待机功耗/零发热)");
    }
    return err;
}

/* ============================================================================
 * 4. 标定与 NVS Flash 持久化实现
 * ============================================================================ */

esp_err_t arm_6dof_calibrate_zero_current_pose(arm_6dof_t *arm, bool save_to_nvs)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    arm_state_snapshot_t snap;
    esp_err_t err = arm_6dof_refresh_telemetry(arm, &snap);
    if (err != ESP_OK || snap.online_servo_count != ARM_JOINT_COUNT) {
        ESP_LOGE(TAG, "零点标定失败: 必须全部 6 颗舵机在线才允许标定 (当前在线 %u/6)",
                 snap.online_servo_count);
        return ESP_ERR_INVALID_STATE;
    }

    arm_mutex_lock(arm);
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        int32_t pos = snap.joints[i].telemetry.position_steps;
        if (pos < STS3215_MIN_POS_STEP || pos > STS3215_MAX_POS_STEP) {
            arm_mutex_unlock(arm);
            ESP_LOGE(TAG, "关节 %s 步数异常 (%ld)，超出单圈 0~4095 范围",
                     arm->joints_cfg[i].name, (long)pos);
            return ESP_ERR_INVALID_RESPONSE;
        }
        arm->joints_cfg[i].zero_offset_steps   = (int16_t)pos;
        arm->state.joints[i].current_angle_deg = 0.0f;
        arm->state.joints[i].target_angle_deg  = 0.0f;
        arm->state.joints[i].target_steps      = (int16_t)pos;

        ESP_LOGI(TAG, "关节 %s (ID=%u) 新零点已设为编码器步数: %d",
                 arm->joints_cfg[i].name, arm->joints_cfg[i].servo_id, (int)pos);
    }
    arm_mutex_unlock(arm);

    if (save_to_nvs) {
        return arm_6dof_save_calib_to_nvs(arm);
    }
    return ESP_OK;
}

esp_err_t arm_6dof_configure_joint_limits(arm_6dof_t *arm,
                                          arm_joint_index_t joint_index,
                                          int8_t direction,
                                          float min_angle_deg,
                                          float max_angle_deg,
                                          bool save_to_nvs)
{
    if (arm == NULL || !arm->is_initialized || (size_t)joint_index >= ARM_JOINT_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    if (min_angle_deg >= max_angle_deg || (direction != 1 && direction != -1)) {
        return ESP_ERR_INVALID_ARG;
    }

    arm_mutex_lock(arm);
    arm->joints_cfg[joint_index].direction     = direction;
    arm->joints_cfg[joint_index].min_angle_deg = min_angle_deg;
    arm->joints_cfg[joint_index].max_angle_deg = max_angle_deg;
    arm_mutex_unlock(arm);

    if (save_to_nvs) {
        return arm_6dof_save_calib_to_nvs(arm);
    }
    return ESP_OK;
}

esp_err_t arm_6dof_save_calib_to_nvs(arm_6dof_t *arm)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    arm_nvs_calib_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = ARM_NVS_MAGIC;

    arm_mutex_lock(arm);
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        blob.zero_offset_steps[i]   = arm->joints_cfg[i].zero_offset_steps;
        blob.direction[i]           = arm->joints_cfg[i].direction;
        blob.min_angle_deg[i]       = arm->joints_cfg[i].min_angle_deg;
        blob.max_angle_deg[i]       = arm->joints_cfg[i].max_angle_deg;
        blob.max_torque_permille[i] = arm->joints_cfg[i].max_torque_permille;
    }
    arm_mutex_unlock(arm);

    blob.checksum = arm_calc_blob_checksum(&blob);

#ifndef STS_HOST_UNIT_TEST
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(ARM_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "打开 NVS 失败: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_blob(handle, ARM_NVS_BLOB_KEY, &blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "六轴标定参数已成功持久化保存到 NVS Flash");
    }
    return err;
#else
    (void)blob;
    return ESP_OK;
#endif
}

esp_err_t arm_6dof_load_calib_from_nvs(arm_6dof_t *arm)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

#ifndef STS_HOST_UNIT_TEST
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(ARM_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return err;
    }

    arm_nvs_calib_blob_t blob;
    size_t len = sizeof(blob);
    err = nvs_get_blob(handle, ARM_NVS_BLOB_KEY, &blob, &len);
    nvs_close(handle);

    if (err != ESP_OK) {
        return err;
    }
    if (len != sizeof(blob) ||
        blob.magic != ARM_NVS_MAGIC ||
        blob.checksum != arm_calc_blob_checksum(&blob)) {
        ESP_LOGW(TAG, "NVS 标定数据校验不匹配，忽略已损坏记录");
        return ESP_ERR_INVALID_CRC;
    }

    /*
     * 方案 2 核心原则：从 NVS 仅恢复机械装配相关的“零点编码器步数”与“正反方向极性”，
     * 绝不覆盖 `min_angle_deg` / `max_angle_deg` 安全移动范围！
     * 这样只要在源码 `main/board_config.h` 中修改了硬编码安全限位宏，重新烧录后 100% 立即生效！
     */
    arm_mutex_lock(arm);
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        arm->joints_cfg[i].zero_offset_steps = blob.zero_offset_steps[i];
        arm->joints_cfg[i].direction         = (blob.direction[i] < 0) ? -1 : 1;
    }
    arm_mutex_unlock(arm);
    return ESP_OK;
#else
    return ESP_ERR_NOT_FOUND;
#endif
}

esp_err_t arm_6dof_reset_calib_defaults(arm_6dof_t *arm)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    arm_mutex_lock(arm);
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        arm->joints_cfg[i].zero_offset_steps = STS3215_CENTER_POS_STEP;
        arm->joints_cfg[i].direction         = 1;
    }
    arm->state.has_custom_park_pose = false;
    arm_mutex_unlock(arm);

#ifndef STS_HOST_UNIT_TEST
    nvs_handle_t handle = 0;
    if (nvs_open(ARM_NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_erase_key(handle, ARM_NVS_BLOB_KEY);
        nvs_erase_key(handle, ARM_NVS_PARK_KEY);
        nvs_commit(handle);
        nvs_close(handle);
    }
#endif
    ESP_LOGI(TAG, "已重置零点与方向并清空 NVS 标定记录 (保留源码硬编码安全限位)");
    return ESP_OK;
}
