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
#define ARM_NVS_MAGIC                   0x534F3130UL /* "SO10" */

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

static uint32_t arm_calc_blob_checksum(const arm_nvs_calib_blob_t *blob)
{
    const uint8_t *bytes = (const uint8_t *)blob;
    const size_t len = offsetof(arm_nvs_calib_blob_t, checksum);
    uint32_t hash = 2166136261UL; /* FNV-1a 32-bit 哈希校验 */
    for (size_t i = 0; i < len; ++i) {
        hash ^= bytes[i];
        hash *= 16777619UL;
    }
    return hash;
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
        out_safety_cfg->min_bus_voltage_mv  = 9500U;  /* 12V 舵机低于 9.5V 告警 */
        out_safety_cfg->max_bus_voltage_mv  = 13500U; /* 高于 13.5V 过压告警 */
        out_safety_cfg->max_temperature_c   = 70U;    /* 超过 70°C 过温保护 */
        out_safety_cfg->max_current_ma      = 2400;   /* 2.4A 大电流告警 */
        out_safety_cfg->monitor_period_ms   = 100U;   /* 10Hz 后台状态同步 */
        out_safety_cfg->auto_estop_on_fault = true;   /* 严重过温/过载自动急停保护 */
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

    arm->state_mutex = arm_mutex_create();
    if (arm->state_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    arm->is_initialized      = true;
    arm->speed_scale_percent = 100U;

    /* 若启用 NVS，尝试加载历史零点标定数据 */
    if (load_nvs_calib) {
        esp_err_t nvs_err = arm_6dof_load_calib_from_nvs(arm);
        if (nvs_err == ESP_OK) {
            ESP_LOGI(TAG, "已从 NVS 加载机械臂历史标定参数");
        } else {
            ESP_LOGI(TAG, "NVS 中暂无历史标定数据，使用默认关节参数 (中位=2048)");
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

    uint32_t volt_sum_mv = 0;
    uint8_t  peak_temp   = 0;
    bool     severe_fault = false;

    arm_mutex_lock(arm);
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        arm->state.joints[i].telemetry = tels[i];
        if (tels[i].online) {
            arm->state.joints[i].current_angle_deg =
                arm_joint_steps_to_angle(&arm->joints_cfg[i], tels[i].position_steps);
            volt_sum_mv += tels[i].voltage_mv;
            if (tels[i].temperature_c > peak_temp) {
                peak_temp = tels[i].temperature_c;
            }
            /* 检查严重过温或硬件过流/过载/过温故障位 */
            if (tels[i].temperature_c >= arm->safety_cfg.max_temperature_c ||
                (tels[i].fault_flags & (STS_FAULT_OVER_TEMP | STS_FAULT_OVER_CURRENT | STS_FAULT_OVERLOAD))) {
                severe_fault = true;
            }
        }
    }

    arm->state.online_servo_count = ok_cnt;
    arm->state.avg_bus_voltage_mv = (ok_cnt > 0) ? (uint16_t)(volt_sum_mv / ok_cnt) : 0U;
    arm->state.peak_temperature_c = peak_temp;
    arm->state.last_update_ms     = sts_hal_millis();

    if (out_snap != NULL) {
        *out_snap = arm->state;
    }
    const bool need_auto_estop = severe_fault &&
                                 arm->safety_cfg.auto_estop_on_fault &&
                                 !arm->state.estop_latched;
    arm_mutex_unlock(arm);

    if (need_auto_estop) {
        ESP_LOGE(TAG, "检测到舵机过温/过流/过载保护故障! 自动触发全臂紧急卸力保护!");
        arm_6dof_emergency_stop(arm);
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
 * @brief 后台安全监控与遥测同步 FreeRTOS 任务函数
 */
static void arm_monitor_task_entry(void *arg)
{
    arm_6dof_t *arm = (arm_6dof_t *)arg;
    uint32_t low_volt_warn_divider = 0;

    ESP_LOGI(TAG, "后台安全监控任务已启动 (周期=%lu ms)", (unsigned long)arm->safety_cfg.monitor_period_ms);

    while (arm->monitor_running) {
        arm_state_snapshot_t snap;
        esp_err_t err = arm_6dof_refresh_telemetry(arm, &snap);

        if ((err == ESP_OK || err == ESP_ERR_INVALID_RESPONSE) && snap.online_servo_count > 0) {
            if (snap.avg_bus_voltage_mv > 0 &&
                snap.avg_bus_voltage_mv < arm->safety_cfg.min_bus_voltage_mv) {
                /* 每隔 50 次轮询（约 5 秒）提示一次欠压，避免刷屏 */
                if ((low_volt_warn_divider++ % 50U) == 0U) {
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
 * 3. 急停、扭矩控制与时间对齐多轴同步运动规划实现
 * ============================================================================ */

esp_err_t arm_6dof_emergency_stop(arm_6dof_t *arm)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    /* 第一时间向总线广播 0xFE 关闭所有舵机扭矩输出 */
    esp_err_t err = sts3215_set_torque(arm->servo_drv, STS_BROADCAST_ID, false);

    arm_mutex_lock(arm);
    arm->state.torque_enabled = false;
    arm->state.estop_latched  = true;
    arm_mutex_unlock(arm);

    ESP_LOGW(TAG, ">>> 紧急停止已执行! 全臂已卸力并进入急停锁存状态 <<<");
    return err;
}

esp_err_t arm_6dof_clear_estop(arm_6dof_t *arm)
{
    if (arm == NULL || !arm->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    arm_mutex_lock(arm);
    arm->state.estop_latched = false;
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
    const arm_joint_config_t jcfg = arm->joints_cfg[joint_index];
    const uint16_t scale_pct      = arm->speed_scale_percent;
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

    esp_err_t err = sts3215_write_pos_ex(arm->servo_drv, jcfg.servo_id, goal_steps, speed_cmd, acc_cmd);
    if (err == ESP_OK) {
        arm_mutex_lock(arm);
        arm->state.joints[joint_index].target_angle_deg = clamped_deg;
        arm->state.joints[joint_index].target_steps     = goal_steps;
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
    uint16_t scale_pct = 100U;

    arm_mutex_lock(arm);
    if (arm->state.estop_latched) {
        arm_mutex_unlock(arm);
        ESP_LOGE(TAG, "急停锁存中，拒绝执行六轴联动! 请先解除急停");
        return ESP_ERR_INVALID_STATE;
    }
    scale_pct = arm->speed_scale_percent;
    memcpy(local_cfg, arm->joints_cfg, sizeof(local_cfg));
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        start_steps[i] = arm->state.joints[i].telemetry.online
                             ? arm->state.joints[i].telemetry.position_steps
                             : arm->state.joints[i].target_steps;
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

    /* J1 ~ J5 归零位 0.0°，J6 夹爪保持当前目标开度不误松开手中物体 */
    float home_angles[ARM_JOINT_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    arm_mutex_lock(arm);
    home_angles[ARM_JOINT_GRIPPER] = arm->state.joints[ARM_JOINT_GRIPPER].target_angle_deg;
    arm_mutex_unlock(arm);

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
    const arm_joint_config_t gcfg = arm->joints_cfg[ARM_JOINT_GRIPPER];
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

    arm_mutex_lock(arm);
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        arm->joints_cfg[i].zero_offset_steps   = blob.zero_offset_steps[i];
        arm->joints_cfg[i].direction           = (blob.direction[i] < 0) ? -1 : 1;
        arm->joints_cfg[i].min_angle_deg       = blob.min_angle_deg[i];
        arm->joints_cfg[i].max_angle_deg       = blob.max_angle_deg[i];
        arm->joints_cfg[i].max_torque_permille = blob.max_torque_permille[i];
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

    arm_joint_config_t def_joints[ARM_JOINT_COUNT];
    arm_6dof_get_default_config(def_joints, NULL);

    arm_mutex_lock(arm);
    memcpy(arm->joints_cfg, def_joints, sizeof(arm->joints_cfg));
    arm_mutex_unlock(arm);

#ifndef STS_HOST_UNIT_TEST
    nvs_handle_t handle = 0;
    if (nvs_open(ARM_NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_erase_key(handle, ARM_NVS_BLOB_KEY);
        nvs_commit(handle);
        nvs_close(handle);
    }
#endif
    ESP_LOGI(TAG, "已恢复出厂默认关节标定参数并清空 NVS 记录");
    return ESP_OK;
}
