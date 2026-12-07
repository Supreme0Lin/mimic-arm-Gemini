/**
 * @file arm_6dof.h
 * @brief 六轴机械臂 (SO-101 / STS3215×6) 运动控制、时间同步插补、标定存储与安全守护层
 *
 * 【设计说明】
 * 本层处于设备驱动层 (`sts3215_drv`) 之上、应用层 (`main` / `arm_cli`) 之下，将“6 颗独立舵机”整合为一台完整的
 * “六自由度串联机械臂系统”，核心解决以下工程问题：
 * 1. **关节物理坐标系解耦**：上层只需关心直观的关节角度（单位：度 `deg`，如底座旋转 `+45°`、大臂俯仰 `-30°`）
 *    和夹爪开合百分比（`0% ~ 100%`），本层自动处理零点步数偏移、正反转方向系数、减速比与软限位裁剪。
 * 2. **六轴等时同步梯形轨迹规划**：给定目标姿态与期望耗时 $T$，严格求解各轴对称加减速段与匀速段的速度 $V_i$ 和加速度 $A_i$，
 *    使全部 6 个关节在关节空间中**同起、同加速、同减速、同时到达**，彻底消除多轴先后停顿与末端甩动；
 *    同时内置飞特固件防坑保护（避免 `Goal_Speed = 0` 被舵机识别为无限全速暴冲）。
 * 3. **末端夹爪柔性限扭控制**：独立限制 J6 夹爪运行扭矩上限，夹住物体时柔顺恒力保持，防止 12V 舵机堵转烧毁或压裂打印件。
 * 4. **掉电持久化零点标定 (NVS)**：支持卸力手掰示教标定机械臂零位，一键写入 ESP32-S3 片上 Flash NVS 分区。
 * 5. **后台状态轮询与安全看门狗**：独立 FreeRTOS 守护任务周期性更新 6 轴遥测缓存，监测 12V 母线欠压/过压、过温与过载告警，
 *    提供毫秒级硬件广播急停 (`arm_6dof_emergency_stop`)。
 */

#ifndef ARM_6DOF_H
#define ARM_6DOF_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "sts3215_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 机械臂总控制轴数（底座 -> 夹爪 共 6 个自由度） */
#define ARM_JOINT_COUNT                 6U

/**
 * @brief 六轴机械臂自下而上（底座 -> 夹爪）的关节索引枚举
 */
typedef enum {
    ARM_JOINT_BASE_YAW       = 0, /*!< J1 (ID=1): 底座水平旋转轴 (Base / Shoulder Pan) */
    ARM_JOINT_SHOULDER_PITCH = 1, /*!< J2 (ID=2): 肩部大臂俯仰轴 (Shoulder Lift / Pitch) */
    ARM_JOINT_ELBOW_FLEX     = 2, /*!< J3 (ID=3): 肘部小臂屈伸轴 (Elbow Flex) */
    ARM_JOINT_WRIST_PITCH    = 3, /*!< J4 (ID=4): 腕部俯仰轴     (Wrist Flex / Pitch) */
    ARM_JOINT_WRIST_ROLL     = 4, /*!< J5 (ID=5): 腕部旋转滚转轴 (Wrist Roll) */
    ARM_JOINT_GRIPPER        = 5, /*!< J6 (ID=6): 末端夹爪开合轴 (Gripper: 0%=全闭, 100%=全开) */
} arm_joint_index_t;

/**
 * @brief 单个机械臂关节的结构与运动学配置参数
 */
typedef struct {
    uint8_t  servo_id;              /*!< 对应的 STS3215 总线 ID (默认 1 ~ 6) */
    char     name[16];              /*!< 关节可读名称 (如 "J1_Base") */
    int8_t   direction;             /*!< 旋转方向极性: +1 表示正角度对应编码器步数递增，-1 表示反向 */
    int16_t  zero_offset_steps;     /*!< 关节物理 0.0° 对应的编码器原始步数 (默认 2048 中心点) */
    float    gear_ratio;            /*!< 外部机械传动比 (舵机转角 / 关节转角，SO-101 直驱为 1.0f) */
    float    min_angle_deg;         /*!< 软件最小安全角度限位 (度) */
    float    max_angle_deg;         /*!< 软件最大安全角度限位 (度) */
    uint16_t max_speed_steps_s;     /*!< 允许的最大编码器速度上限 (steps/s，防止飞车) */
    uint8_t  default_acc;           /*!< 默认加速度寄存器值 (1 ~ 254，单位 100 steps/s^2) */
    uint16_t max_torque_permille;   /*!< 运行期允许的最大扭矩千分比 (0 ~ 1000，夹爪建议 450~600) */
} arm_joint_config_t;

/**
 * @brief 机械臂安全保护与智能防堵转配置结构体
 */
typedef struct {
    uint16_t min_bus_voltage_mv;    /*!< 12V 母线最低工作电压告警阈值 (默认 9500 mV = 9.5V) */
    uint16_t max_bus_voltage_mv;    /*!< 12V 母线最高安全电压阈值 (默认 13500 mV = 13.5V) */
    uint8_t  max_temperature_c;     /*!< 舵机过温急停阈值 (默认 68 °C) */
    uint8_t  critical_unload_temp_c;/*!< 极限防烧毁断电阈值 (默认 78 °C：仅超过此极限温度才卸力断电，日常故障一律原地悬停防砸机!) */
    int32_t  max_current_ma;        /*!< 单轴峰值过流告警阈值 (默认 2200 mA) */
    uint32_t monitor_period_ms;     /*!< 后台安全与遥测轮询周期 (毫秒，默认 50ms 即 20Hz 高频守护) */
    bool     auto_estop_on_fault;   /*!< 检测到过温或硬件故障位时是否自动触发安全保护（默认触发 Freeze 原地悬停） */

    /* --- 方案 3: 250ms 智能防堵转/碰撞回退保护参数 --- */
    bool     enable_stall_guard;    /*!< 是否启用实时碰撞/顶死防堵转回退保护 (默认 true) */
    int32_t  stall_current_ma;      /*!< 堵转电流判定阈值 (默认 1100 mA) */
    int16_t  stall_load_permille;   /*!< 堵转负载千分比判定阈值 (默认 600 即 60.0% PWM 输出) */
    int32_t  stall_pos_err_steps;   /*!< 判定未到位的最小步数误差阈值 (默认 25 步 ≈ 2.2°) */
    int32_t  stall_max_speed_steps; /*!< 判定卡死停滞的最大速度绝对值阈值 (默认 35 steps/s) */
    uint32_t stall_detect_time_ms;  /*!< 持续堵转触发回退的判定时长 (默认 250 ms，远早于舵机内部 2s 掉扭矩保护!) */
    uint16_t hold_torque_permille;  /*!< 触发原地刹停/防堵转悬停后的安全维持扭矩千分比 (默认 700 = 70%，防砸机且不发烫) */
} arm_safety_config_t;

/**
 * @brief 单关节综合运行状态快照结构体
 */
typedef struct {
    float               current_angle_deg;  /*!< 根据最新编码器位置换算出的当前关节物理角度 (度) */
    float               target_angle_deg;   /*!< 最近一次下发的目标关节物理角度 (度) */
    int16_t             target_steps;       /*!< 最近一次下发的目标编码器步数 (0 ~ 4095) */
    bool                stall_relieved;     /*!< 本关节近期是否触发过防堵转自动回退泄力标志 */
    sts3215_telemetry_t telemetry;          /*!< 底层舵机完整遥测原始物理量 (电压/温度/负载/电流/在线状态等) */
} arm_joint_state_t;

/**
 * @brief 整台六轴机械臂的全局运行状态快照结构体（支持线程安全拷贝读取）
 */
typedef struct {
    bool              torque_enabled;               /*!< 当前全臂逻辑力矩使能状态 */
    bool              estop_latched;                /*!< 急停锁存标志（触发急停后需显式清除或重新运动恢复） */
    bool              has_custom_park_pose;         /*!< 是否已加载用户标定的专属安全折叠停靠位 */
    uint32_t          stall_event_count;            /*!< 系统启动以来累计成功拦截的堵转/碰撞回退次数 */
    uint8_t           online_servo_count;           /*!< 最近一轮扫描/轮询在线的舵机颗数 (正常应为 6) */
    uint16_t          avg_bus_voltage_mv;           /*!< 在线舵机汇报的平均母线供电电压 (mV) */
    uint8_t           peak_temperature_c;           /*!< 6 颗舵机中的最高温度 (°C) */
    uint64_t          last_update_ms;               /*!< 最近一次遥测刷新的系统毫秒时间戳 */
    arm_joint_state_t joints[ARM_JOINT_COUNT];      /*!< J1 ~ J6 六个关节各自的详细状态 */
} arm_state_snapshot_t;

/**
 * @brief 六轴机械臂主控制器句柄结构体
 */
typedef struct {
    bool                 is_initialized;            /*!< 控制器是否已初始化 */
    sts3215_drv_t       *servo_drv;                 /*!< 底层 STS3215 驱动句柄 */
    arm_joint_config_t   joints_cfg[ARM_JOINT_COUNT]; /*!< 6 个关节的运动学与限位配置表 */
    arm_safety_config_t  safety_cfg;                /*!< 安全保护与防堵转配置 */
    arm_state_snapshot_t state;                     /*!< 实时状态缓存 */
    float                park_pose_deg[ARM_JOINT_COUNT]; /*!< 方案 4: 安全折叠停靠姿态角 (度，支持硬编码默认或 NVS 标定) */
    uint64_t             stall_since_ms[ARM_JOINT_COUNT];/*!< 各关节进入疑似堵转状态的起始毫秒时间戳 (0 表示正常未堵转) */
    uint8_t              last_valid_temp_c[ARM_JOINT_COUNT];   /*!< 各关节最近一次通过物理合理性校验的真实温度 (°C，防单帧错包) */
    uint8_t              critical_temp_streak[ARM_JOINT_COUNT];/*!< 各关节连续检测到极限高温 (>=78°C) 的防抖确认计数 */
    uint8_t              fault_estop_streak[ARM_JOINT_COUNT];  /*!< 各关节连续检测到常规过温/硬件故障位的防抖确认计数 */
    void                *state_mutex;               /*!< 保护 `state` 与 `joints_cfg` 并发读写的互斥锁 */
    void                *monitor_task_handle;       /*!< 后台监控 FreeRTOS 任务句柄 */
    volatile bool        monitor_running;           /*!< 后台监控任务运行控制标志 */
    uint16_t             speed_scale_percent;       /*!< 全局运动速度倍率百分比 (10% ~ 200%，默认 100%) */
} arm_6dof_t;

/* ============================================================================
 * 1. 默认参数填充与生命周期管理 API
 * ============================================================================ */

/**
 * @brief 填充 SO-101 标准六轴机械臂（ID 1~6, 12V STS3215）的推荐默认关节配置与安全参数
 *
 * 默认关节设定：
 * - ID 1 (`J1_Base`):       中位 2048, 范围 `[-110°, +110°]`, 扭矩上限 100%
 * - ID 2 (`J2_Shoulder`):   中位 2048, 范围 `[-100°, +100°]`, 扭矩上限 100%
 * - ID 3 (`J3_Elbow`):      中位 2048, 范围 `[-97°,  +97°]`,  扭矩上限 100%
 * - ID 4 (`J4_WristPitch`): 中位 2048, 范围 `[-95°,  +95°]`,  扭矩上限 100%
 * - ID 5 (`J5_WristRoll`):  中位 2048, 范围 `[-160°, +160°]`, 扭矩上限 100%
 * - ID 6 (`J6_Gripper`):    中位 2048, 范围 `[0°,    +90°]`,  扭矩上限 50% (防堵转柔性夹持)
 *
 * @param[out] out_joints_cfg  长度为 6 的关节配置数组
 * @param[out] out_safety_cfg  安全保护配置结构体指针
 */
void arm_6dof_get_default_config(arm_joint_config_t out_joints_cfg[ARM_JOINT_COUNT],
                                 arm_safety_config_t *out_safety_cfg);

/**
 * @brief 初始化六轴机械臂控制器
 *
 * 【上电安全原则】
 * 初始化时**默认发送全臂卸力指令 (`torque = false`)**，并立即读取一次 6 个轴当前的真实物理位置，
 * 将目标角度同步为当前实际角度。这样即使上电时机械臂处于任意姿态，也绝不会发生剧烈猛甩回中！
 * 同时自动尝试从 ESP32-S3 NVS Flash 加载之前标定过的零点偏移参数（若无标定记录则使用传入配置）。
 *
 * @param[out] arm             机械臂控制器句柄
 * @param[in]  servo_drv       已初始化的 STS3215 驱动指针
 * @param[in]  joints_cfg      长度为 6 的初始关节参数表（传 NULL 则自动使用默认 SO-101 配置）
 * @param[in]  safety_cfg      安全监控参数指针（传 NULL 则自动使用默认安全阈值）
 * @param[in]  load_nvs_calib  是否自动从片上 NVS 读取已保存的零点与限位标定参数
 * @return ESP_OK 或初始化错误码
 */
esp_err_t arm_6dof_init(arm_6dof_t *arm,
                        sts3215_drv_t *servo_drv,
                        const arm_joint_config_t joints_cfg[ARM_JOINT_COUNT],
                        const arm_safety_config_t *safety_cfg,
                        bool load_nvs_calib);

/**
 * @brief 启动后台遥测刷新与安全看门狗 FreeRTOS 任务
 *
 * @param[inout] arm          机械臂控制器句柄
 * @param[in]    task_prio    FreeRTOS 任务优先级（建议 4 ~ 6）
 * @param[in]    stack_bytes  任务栈大小（建议 >= 4096 字节）
 * @return ESP_OK 或创建任务错误码
 */
esp_err_t arm_6dof_start_monitor(arm_6dof_t *arm, uint32_t task_prio, uint32_t stack_bytes);

/**
 * @brief 停止后台安全监控任务
 */
esp_err_t arm_6dof_stop_monitor(arm_6dof_t *arm);

/* ============================================================================
 * 2. 坐标换算纯函数 (角度 <-> 编码器原始步数)
 * ============================================================================ */

/**
 * @brief 根据指定关节配置，将关节物理角度 (`deg`) 换算为限幅后的 STS3215 编码器步数 (`0 ~ 4095`)
 *
 * 换算公式：`steps = round(zero_offset_steps + direction * angle_deg * gear_ratio * (4096 / 360))`
 * 并在换算前自动执行 `[min_angle_deg, max_angle_deg]` 软限位裁剪。
 *
 * @param[in]  jcfg            单关节配置指针
 * @param[in]  angle_deg       输入期望关节角 (度)
 * @param[out] out_clamped_deg 可选输出：被软限位裁剪后的实际合法关节角（可传 NULL）
 * @return 裁剪在 `[0, 4095]` 范围内的目标编码器步数
 */
int16_t arm_joint_angle_to_steps(const arm_joint_config_t *jcfg,
                                 float angle_deg,
                                 float *out_clamped_deg);

/**
 * @brief 根据指定关节配置，将编码器反馈步数还原为关节物理角度 (`deg`)
 *
 * @param[in] jcfg   单关节配置指针
 * @param[in] steps  编码器当前步数
 * @return 当前关节物理角度 (度)
 */
float arm_joint_steps_to_angle(const arm_joint_config_t *jcfg, int32_t steps);

/* ============================================================================
 * 3. 扭矩控制、急停、单轴运动与六轴时间同步联动 API
 * ============================================================================ */

/**
 * @brief 方案 1 核心接口：原地柔顺刹停悬停 (Freeze Hold in Place) —— 防掉臂砸机!
 *
 * 【核心机制】
 * 与传统断电自由落体急停不同，本函数**绝不关闭大臂/小臂支撑扭矩**：
 * 1. 第一时间同步采集全部 6 颗舵机当前的真实编码器位置步数；
 * 2. 立即通过单帧 `SYNC_WRITE` 将所有在线舵机的目标位置覆写为其当前的真实物理位置，瞬间将位置误差清零；
 * 3. 将承重关节动态扭矩调整为安全维持值 (`hold_torque_permille`, 默认 70%)，既稳稳托住机械臂不砸向桌面，
 *    又让顶死限位或碰撞受阻的关节瞬间停止堵转发热！
 *
 * @param[inout] arm            机械臂控制器句柄
 * @param[in]    latch_estop    是否同时置位 `estop_latched = true` 拦截后续运动指令（手动急停/严重故障传 true，单次防撞泄力可传 false）
 * @return ESP_OK 或总线错误码
 */
esp_err_t arm_6dof_freeze_hold(arm_6dof_t *arm, bool latch_estop);

/**
 * @brief 立即触发安全紧急停止 (默认执行 `arm_6dof_freeze_hold(arm, true)` 原地锁位悬停，防止悬空坠落砸坏机械臂)
 *
 * 锁存期间拒绝执行新的运动指令，直到调用 `arm_6dof_clear_estop()` 或重新执行 `arm_6dof_set_torque_all(true)`。
 * 若需要彻底松开力矩（手已扶稳机械臂），请调用 `arm_6dof_emergency_unload()` 或 `arm_6dof_set_torque_all(arm, false)`。
 *
 * @param[inout] arm  机械臂控制器句柄
 * @return ESP_OK 或总线错误码
 */
esp_err_t arm_6dof_emergency_stop(arm_6dof_t *arm);

/**
 * @brief 紧急断电卸力 (广播关闭全部 6 颗舵机力矩并锁存急停)
 *
 * @warning 调用后机械臂将在重力作用下自由下落! 仅在机械臂已放置平稳、人手已扶住或舵机超过 78°C 极限高温防烧毁时调用!
 */
esp_err_t arm_6dof_emergency_unload(arm_6dof_t *arm);

/**
 * @brief 解除急停锁存状态
 */
esp_err_t arm_6dof_clear_estop(arm_6dof_t *arm);

/**
 * @brief 一键开启或关闭全部 6 个关节的扭矩锁力
 *
 * - 当 `enable == true` 时：会先读取当前姿态同步目标值、下发各轴运行扭矩上限（含夹爪防堵转限扭），然后开启全臂扭矩并解除急停锁存；
 * - 当 `enable == false` 时：全臂进入柔顺卸力状态，你可以直接用手掰动机械臂进行姿态示教或零点标定。
 *
 * @param[inout] arm     机械臂控制器句柄
 * @param[in]    enable  true=锁力，false=卸力可手掰
 * @return ESP_OK 或通信错误码
 */
esp_err_t arm_6dof_set_torque_all(arm_6dof_t *arm, bool enable);

/**
 * @brief 单独开启或关闭某一个关节的扭矩（便于单轴手掰微调）
 *
 * @param[inout] arm          机械臂控制器句柄
 * @param[in]    joint_index  关节索引 `0 ~ 5` (对应 J1 ~ J6)
 * @param[in]    enable       true=锁力，false=卸力
 * @return ESP_OK 或错误码
 */
esp_err_t arm_6dof_set_joint_torque(arm_6dof_t *arm, arm_joint_index_t joint_index, bool enable);

/**
 * @brief 控制单个关节平滑运动到指定角度（支持指定运动耗时）
 *
 * @param[inout] arm          机械臂控制器句柄
 * @param[in]    joint_index  关节索引 `0 ~ 5` (对应 J1 ~ J6)
 * @param[in]    angle_deg    目标物理角度 (度，超出软限位会自动安全裁剪)
 * @param[in]    duration_ms  期望运动时间 (毫秒，如 `1000` 表示 1 秒平滑到位；传 `0` 则使用该轴默认中等安全速度)
 * @return ESP_OK 或错误码
 */
esp_err_t arm_6dof_move_single_joint(arm_6dof_t *arm,
                                     arm_joint_index_t joint_index,
                                     float angle_deg,
                                     uint32_t duration_ms);

/**
 * @brief 六轴时间对齐同步插补联动 (`SYNC_WRITE`) —— 机械臂核心运动接口
 *
 * 【算法说明】
 * 1. 对全部 6 个目标角度执行软限位裁剪并转换为目标编码器步数 $S_{\text{goal}, i}$；
 * 2. 读取各轴当前步数 $S_{\text{cur}, i}$，计算步数差 $\Delta S_i = |S_{\text{goal}, i} - S_{\text{cur}, i}|$；
 * 3. 基于对称梯形速度规划（加速时间 $t_r = \min(0.25 T, 0.35\text{s})$）：
 *    $V_i = \frac{\Delta S_i}{T - t_r}$, $A_i = \frac{V_i}{t_r}$。
 *    若任意轴所需速度超过 `max_speed_steps_s`，自动按比例等比拉长总时间 $T$，确保**六轴依然严格同步到达**且绝不超速；
 * 4. 通过单条 `sts3215_sync_write_pos_ex` 广播帧同时触发 6 颗舵机动作。
 *
 * @param[inout] arm                机械臂控制器句柄
 * @param[in]    target_angles_deg  长度为 6 的目标关节角数组 (单位: 度)
 * @param[in]    duration_ms        期望联动完成耗时 (毫秒，推荐 500 ~ 3000ms)
 * @return ESP_OK 或错误码
 */
esp_err_t arm_6dof_move_joints_sync(arm_6dof_t *arm,
                                    const float target_angles_deg[ARM_JOINT_COUNT],
                                    uint32_t duration_ms);

/**
 * @brief 一键平滑回到标定零位姿态 (`J1..J5 = 0°`, 夹爪保持当前开度或回到半开安全位)
 *
 * @param[inout] arm          机械臂控制器句柄
 * @param[in]    duration_ms  回零耗时 (毫秒，推荐 >= 1500ms)
 * @return ESP_OK 或错误码
 */
esp_err_t arm_6dof_move_home(arm_6dof_t *arm, uint32_t duration_ms);

/**
 * @brief 末端夹爪 (J6, ID=6) 专用开合百分比与柔性力控接口
 *
 * @param[inout] arm              机械臂控制器句柄
 * @param[in]    open_percent     开合百分比：`0.0f` = 完全闭合夹紧，`100.0f` = 完全张开（映射到 J6 的 `[min_angle, max_angle]`）
 * @param[in]    torque_permille  最大夹持力千分比 (`100 ~ 1000`，传 `0` 则沿用 J6 默认限扭值 `500`)
 * @param[in]    duration_ms      开合动作耗时 (毫秒，如 `500`)
 * @return ESP_OK 或错误码
 */
esp_err_t arm_6dof_set_gripper(arm_6dof_t *arm,
                               float open_percent,
                               uint16_t torque_permille,
                               uint32_t duration_ms);

/**
 * @brief 设置全局速度倍率百分比 (`10% ~ 200%`，默认 `100%`)
 *
 * 当倍率 > 100% 时（例如 `150%`），所有未强制卡死在舵机物理上限的动作耗时会自动按比例缩短、速度与加速度同步提升；
 * 当倍率 < 100% 时（例如 `40%`），适合精细慢速调试。
 *
 * @param[inout] arm            机械臂控制器句柄
 * @param[in]    scale_percent  速度百分比 (`10 ~ 200`)
 * @return ESP_OK 或 ESP_ERR_INVALID_ARG
 */
esp_err_t arm_6dof_set_speed_scale(arm_6dof_t *arm, uint16_t scale_percent);

/**
 * @brief 方案 4：配置安全折叠停靠位角度数组（可由 `board_config.h` 硬编码直接注入，或运行时更新）
 *
 * @param[inout] arm            机械臂控制器句柄
 * @param[in]    park_angles    长度为 6 的折叠停靠关节角数组 (度)
 * @param[in]    save_to_nvs    是否同时持久化写入 NVS Flash（代码硬编码初始化时传 false，手掰示教时可传 true）
 * @return ESP_OK 或错误码
 */
esp_err_t arm_6dof_set_park_pose(arm_6dof_t *arm,
                                 const float park_angles[ARM_JOINT_COUNT],
                                 bool save_to_nvs);

/**
 * @brief 方案 4 辅助：将当前手掰摆放好的安全折叠收缩姿势设为停靠位（并可选写入 NVS）
 */
esp_err_t arm_6dof_teach_park_pose_current(arm_6dof_t *arm, bool save_to_nvs);

/**
 * @brief 方案 4 核心接口：一键安全折叠归位停靠，并在平稳到位后自动卸力 (`park`)
 *
 * 【执行流程】
 * 1. 以柔和受控的速度将机械臂 6 个轴同步移动至 `park_pose_deg`（重心回落到底座支撑面上）；
 * 2. 阻塞轮询等待各关节真正进入静止到位窗口（或到达安全超时上限），并在等待期间同样受防堵转保护；
 * 3. 若 `relax_on_arrival == true`，确认停稳落座后自动关闭全部 6 轴扭矩，彻底消除待机电流与发热且绝不砸机！
 *
 * @param[inout] arm               机械臂控制器句柄
 * @param[in]    duration_ms       折叠归位运动耗时 (毫秒，传 0 默认使用柔和的 1200ms)
 * @param[in]    relax_on_arrival  到位停稳后是否自动关闭全部扭矩（日常停机/断电前强烈建议传 true）
 * @return ESP_OK 或错误码
 */
esp_err_t arm_6dof_park_and_relax(arm_6dof_t *arm, uint32_t duration_ms, bool relax_on_arrival);

/* ============================================================================
 * 4. 遥测刷新与状态读取 API
 * ============================================================================ */

/**
 * @brief 立即主动从总线采集一次全部 6 颗舵机的实时遥测并更新内部状态快照
 *
 * @param[inout] arm       机械臂控制器句柄
 * @param[out]   out_snap  可选输出：更新后的整机状态快照拷贝（不需要可传 NULL）
 * @return
 *  - ESP_OK: 6 颗舵机全部在线并刷新成功
 *  - ESP_ERR_INVALID_RESPONSE: 部分舵机在线（具体见 `out_snap->online_servo_count`）
 *  - ESP_ERR_TIMEOUT: 全部舵机无响应
 */
esp_err_t arm_6dof_refresh_telemetry(arm_6dof_t *arm, arm_state_snapshot_t *out_snap);

/**
 * @brief 零总线阻塞：线程安全地拷贝最近一次缓存的整机状态快照
 *
 * 适合高频 UI 刷新、日志打印或上位机状态上报调用，不会占用 UART1 总线。
 */
esp_err_t arm_6dof_get_cached_state(arm_6dof_t *arm, arm_state_snapshot_t *out_snap);

/* ============================================================================
 * 5. 零点标定、方向极性配置与 NVS Flash 持久化 API
 * ============================================================================ */

/**
 * @brief 软件零点标定：读取当前手掰摆放好的 6 个轴真实编码器步数，设为各轴 `0.0°` 零点（夹爪设为 `0°` 闭合基准）
 *
 * @note 标定前建议先执行 `arm_6dof_set_torque_all(arm, false)` 卸力，将机械臂手动摆正到标准零位姿态（夹爪闭合），
 *       再调用本函数；若 `save_to_nvs == true`，标定结果立即永久写入 ESP32-S3 Flash NVS，下次上电自动生效。
 *
 * @param[inout] arm          机械臂控制器句柄
 * @param[in]    save_to_nvs  是否同时持久化写入 NVS Flash
 * @return ESP_OK（要求 6 颗舵机全部在线可读，否则拒绝标定以防写入错误零点）
 */
esp_err_t arm_6dof_calibrate_zero_current_pose(arm_6dof_t *arm, bool save_to_nvs);

/**
 * @brief 修改单个关节的正反转方向极性 (`+1` 或 `-1`) 及软限位区间
 */
esp_err_t arm_6dof_configure_joint_limits(arm_6dof_t *arm,
                                          arm_joint_index_t joint_index,
                                          int8_t direction,
                                          float min_angle_deg,
                                          float max_angle_deg,
                                          bool save_to_nvs);

/**
 * @brief 将当前 6 个关节的零点偏移、旋转方向、软限位与最大扭矩参数保存到 ESP32-S3 NVS Flash
 */
esp_err_t arm_6dof_save_calib_to_nvs(arm_6dof_t *arm);

/**
 * @brief 从 ESP32-S3 NVS Flash 加载之前保存的关节标定参数
 *
 * @return ESP_OK 表示成功加载，ESP_ERR_NVS_NOT_FOUND 表示尚未保存过标定数据
 */
esp_err_t arm_6dof_load_calib_from_nvs(arm_6dof_t *arm);

/**
 * @brief 擦除 NVS 中的标定数据并恢复默认 SO-101 关节参数
 */
esp_err_t arm_6dof_reset_calib_defaults(arm_6dof_t *arm);

#ifdef __cplusplus
}
#endif

#endif /* ARM_6DOF_H */
