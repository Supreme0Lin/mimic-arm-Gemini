/**
 * @file sts3215_reg.h
 * @brief 飞特 Feetech STS3215 (12V 磁编码串行总线舵机) 完整内存寄存器地址表与物理常量定义
 *
 * 【硬件参数速览 - STS3215 12V 版】
 * - 额定电压范围: 9V ~ 12.6V (典型 12.0V 供电，峰值堵转扭矩约 30 kg·cm，堵转电流约 2.7A)
 * - 位置传感器:   12-bit 360° 绝对式磁编码器，单圈分辨率 4096 步 (0 ~ 4095)
 * - 步进角度换算: 1 step = 360° / 4096 ≈ 0.087890625°，中位数值 = 2048 (对应 180°)
 * - 字节序:       STS 全系列采用小端序 (Little-Endian，低字节在低地址，高字节在高地址)
 *
 * 【内存分区说明】
 * 1. EPROM 区 (地址 0x00 ~ 0x27)：掉电非易失保存，修改前必须先向 `STS_REG_LOCK (0x37)` 写入 `0` 解锁，
 *    修改完成后写回 `1` 上锁，切勿在高频运动循环中反复擦写 EPROM 以免耗尽 Flash 寿命。
 * 2. SRAM 区  (地址 0x28 ~ 0x46)：掉电复位，支持高频实时读写控制与遥测状态反馈。
 */

#ifndef STS3215_REG_H
#define STS3215_REG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. 物理分辨率与量纲换算常量
 * ============================================================================ */

#define STS3215_MODEL_NUMBER            777U        /*!< STS3215 出厂型号编码 (0x0309 = 777) */
#define STS3215_STEPS_PER_REV           4096        /*!< 单圈总编码器步数 (12-bit: 0 ~ 4095) */
#define STS3215_MIN_POS_STEP            0           /*!< 单圈标准模式最小步数 */
#define STS3215_CENTER_POS_STEP         2048        /*!< 单圈机械中位步数 (对应 180.0°) */
#define STS3215_MAX_POS_STEP            4095        /*!< 单圈标准模式最大步数 */

#define STS3215_DEG_PER_STEP            (360.0f / 4096.0f)  /*!< 每步对应的角度: 0.087890625° */
#define STS3215_STEPS_PER_DEG           (4096.0f / 360.0f)  /*!< 每度对应的步数: 11.3777778 steps/° */

#define STS3215_MAX_SPEED_STEPS_S       3400U       /*!< 12V 下典型最高空载速度上限 (约 50~60 RPM ≈ 3400~4096 steps/s) */
#define STS3215_MAX_ACC_VAL             254U        /*!< 加速度寄存器最大设定值 (单位: 100 steps/s^2, 0 表示最大瞬时加速度) */
#define STS3215_MAX_TORQUE_PERMILLE     1000U       /*!< 扭矩限制千分比上限 (1000 = 100.0% 额定最大输出) */

/* ============================================================================
 * 2. EPROM 只读区 (固件版本与舵机型号)
 * ============================================================================ */

#define STS_REG_FIRMWARE_MAJOR          0x00U   /*!< (0)  固件主版本号 (只读) */
#define STS_REG_FIRMWARE_MINOR          0x01U   /*!< (1)  固件次版本号 (只读) */
#define STS_REG_MODEL_L                 0x03U   /*!< (3)  舵机型号低字节 (只读) */
#define STS_REG_MODEL_H                 0x04U   /*!< (4)  舵机型号高字节 (只读) */

/* ============================================================================
 * 3. EPROM 读写配置区 (写前需向 0x37 写 0 解锁)
 * ============================================================================ */

#define STS_REG_ID                      0x05U   /*!< (5)  舵机总线唯一 ID (0 ~ 253，出厂默认 1) */
#define STS_REG_BAUD_RATE               0x06U   /*!< (6)  波特率档位序号 (0=1M, 1=500K, 2=250K, 3=128K, 4=115200...) */
#define STS_REG_RETURN_DELAY            0x07U   /*!< (7)  应答返回延时 (单位: 2us，默认 0) */
#define STS_REG_RESPONSE_LEVEL          0x08U   /*!< (8)  应答状态级别 (0=仅READ/PING返回应答, 1=除广播外所有指令均返回应答) */
#define STS_REG_MIN_ANGLE_LIMIT_L       0x09U   /*!< (9)  最小角度硬件限位低字节 (默认 0) */
#define STS_REG_MIN_ANGLE_LIMIT_H       0x0AU   /*!< (10) 最小角度硬件限位高字节 */
#define STS_REG_MAX_ANGLE_LIMIT_L       0x0BU   /*!< (11) 最大角度硬件限位低字节 (默认 4095) */
#define STS_REG_MAX_ANGLE_LIMIT_H       0x0CU   /*!< (12) 最大角度硬件限位高字节 */
#define STS_REG_MAX_TEMP_LIMIT          0x0DU   /*!< (13) 最高工作温度上限 (°C，默认 70°C) */
#define STS_REG_MAX_VOLTAGE_LIMIT       0x0EU   /*!< (14) 最高输入电压上限 (单位 0.1V，12V版通常为 140 = 14.0V) */
#define STS_REG_MIN_VOLTAGE_LIMIT       0x0FU   /*!< (15) 最低输入电压下限 (单位 0.1V，默认 40~90) */
#define STS_REG_MAX_TORQUE_LIMIT_L      0x10U   /*!< (16) EPROM 上电默认最大扭矩限制低字节 (0 ~ 1000) */
#define STS_REG_MAX_TORQUE_LIMIT_H      0x11U   /*!< (17) EPROM 上电默认最大扭矩限制高字节 */
#define STS_REG_UNLOAD_CONDITION        0x13U   /*!< (19) 保护卸载条件位掩码 */
#define STS_REG_LED_ALARM_CONDITION     0x14U   /*!< (20) LED 闪烁报警条件位掩码 */
#define STS_REG_POS_KP                  0x15U   /*!< (21) 位置环比例系数 Kp (默认 32) */
#define STS_REG_POS_KD                  0x16U   /*!< (22) 位置环微分系数 Kd (默认 32) */
#define STS_REG_POS_KI                  0x17U   /*!< (23) 位置环积分系数 Ki (默认 0) */
#define STS_REG_MIN_STARTUP_FORCE_L     0x18U   /*!< (24) 最小启动力矩低字节 */
#define STS_REG_MIN_STARTUP_FORCE_H     0x19U   /*!< (25) 最小启动力矩高字节 */
#define STS_REG_CW_DEAD_ZONE            0x1AU   /*!< (26) 顺时针不灵敏区死区步数 (默认 1) */
#define STS_REG_CCW_DEAD_ZONE           0x1BU   /*!< (27) 逆时针不灵敏区死区步数 (默认 1) */
#define STS_REG_PROTECTION_CURRENT_L    0x1CU   /*!< (28) 过流保护阈值低字节 (单位 6.5mA) */
#define STS_REG_PROTECTION_CURRENT_H    0x1DU   /*!< (29) 过流保护阈值高字节 */
#define STS_REG_ANGULAR_RESOLUTION      0x1EU   /*!< (30) 角度分辨率放大系数 (默认 1) */
#define STS_REG_POS_OFFSET_L            0x1FU   /*!< (31) 位置零点偏移校准值低字节 (Sign-Magnitude bit 11) */
#define STS_REG_POS_OFFSET_H            0x20U   /*!< (32) 位置零点偏移校准值高字节 */
#define STS_REG_OPERATION_MODE          0x21U   /*!< (33) 运行模式 (0=位置伺服模式, 1=恒速轮式模式, 2=PWM开环调压, 3=步进相对模式) */
#define STS_REG_PROTECTIVE_TORQUE       0x22U   /*!< (34) 过载保护后维持扭矩百分比 (默认 20) */
#define STS_REG_PROTECTION_TIME         0x23U   /*!< (35) 过载保护触发持续时间 (单位 10ms) */
#define STS_REG_OVERLOAD_TORQUE         0x24U   /*!< (36) 过载扭矩判定阈值百分比 (默认 80) */

/* ============================================================================
 * 4. SRAM 实时控制读写区 (上电运行期间高频控制)
 * ============================================================================ */

#define STS_REG_TORQUE_ENABLE           0x28U   /*!< (40) 扭矩开关: 0=卸力自由可掰动, 1=锁力使能, 128(0x80)=将当前位置校准为2048中位! */
#define STS_REG_ACC                     0x29U   /*!< (41) 目标加速度 (0~254，单位 100 steps/s^2；0 表示按最快斜率启动) */
#define STS_REG_GOAL_POSITION_L         0x2AU   /*!< (42) 目标位置低字节 (标准单圈 0~4095；多圈/步进含 bit15 符号位) */
#define STS_REG_GOAL_POSITION_H         0x2BU   /*!< (43) 目标位置高字节 */
#define STS_REG_GOAL_TIME_L             0x2CU   /*!< (44) 运行时间/PWM占空比低字节 (模式0下恒写0，模式2下为 PWM 开环输出) */
#define STS_REG_GOAL_TIME_H             0x2DU   /*!< (45) 运行时间/PWM占空比高字节 */
#define STS_REG_GOAL_SPEED_L            0x2EU   /*!< (46) 目标运行速度低字节 (单位 steps/s；模式1恒速下含 bit15 方向符号位) */
#define STS_REG_GOAL_SPEED_H            0x2FU   /*!< (47) 目标运行速度高字节 */
#define STS_REG_TORQUE_LIMIT_L          0x30U   /*!< (48) 运行时动态最大扭矩限制低字节 (0~1000，非常适合夹爪柔性防堵转控制) */
#define STS_REG_TORQUE_LIMIT_H          0x31U   /*!< (49) 运行时动态最大扭矩限制高字节 */
#define STS_REG_EEPROM_LOCK             0x37U   /*!< (55) EPROM 写保护锁: 0=解锁允许写 EPROM, 1=加锁保护(默认) */

/* ============================================================================
 * 5. SRAM 只读实时反馈区 (地址 56 ~ 70 连续 15 字节，可单次突发读完)
 * ============================================================================ */

#define STS_REG_PRESENT_POSITION_L      0x38U   /*!< (56) 当前实际位置低字节 (bit15 符号位) */
#define STS_REG_PRESENT_POSITION_H      0x39U   /*!< (57) 当前实际位置高字节 */
#define STS_REG_PRESENT_SPEED_L         0x3AU   /*!< (58) 当前实际转速低字节 (单位 steps/s，bit15 符号位) */
#define STS_REG_PRESENT_SPEED_H         0x3BU   /*!< (59) 当前实际转速高字节 */
#define STS_REG_PRESENT_LOAD_L          0x3CU   /*!< (60) 当前电机输出负载(PWM占空比)低字节 (0~1000，bit10 为方向符号位!) */
#define STS_REG_PRESENT_LOAD_H          0x3DU   /*!< (61) 当前电机输出负载高字节 */
#define STS_REG_PRESENT_VOLTAGE         0x3EU   /*!< (62) 当前母线供电电压 (单位 0.1V，如 120 = 12.0V) */
#define STS_REG_PRESENT_TEMPERATURE     0x3FU   /*!< (63) 当前舵机内部温度 (单位 1°C) */
#define STS_REG_ASYNC_WRITE_FLAG        0x40U   /*!< (64) 异步写挂起标志 */
#define STS_REG_SERVO_STATUS            0x41U   /*!< (65) 舵机硬件故障状态字 (见下方 STS_FAULT_* 位掩码) */
#define STS_REG_MOVING                  0x42U   /*!< (66) 运动中状态标志: 1=正在向目标移动, 0=已到位停止 */
#define STS_REG_PRESENT_CURRENT_L       0x45U   /*!< (69) 当前相电流/母线电流低字节 (单位 6.5mA，bit15 符号位) */
#define STS_REG_PRESENT_CURRENT_H       0x46U   /*!< (70) 当前电流高字节 */

#define STS_TELEMETRY_START_ADDR        STS_REG_PRESENT_POSITION_L  /*!< 批量遥测起始地址: 56 */
#define STS_TELEMETRY_BLOCK_LEN         15U                         /*!< 批量遥测总字节数: 56..70 共 15 字节 */

/* 扭矩寄存器特殊功能魔法值 */
#define STS_TORQUE_OFF                  0x00U   /*!< 关闭扭力（卸力可手掰） */
#define STS_TORQUE_ON                   0x01U   /*!< 开启扭力（位置闭环锁死） */
#define STS_TORQUE_CALIBRATE_MID        0x80U   /*!< 写入 128：舵机固件自动将当前输出轴位置标定为 2048 中心点并存入 EPROM */

/* ============================================================================
 * 6. 波特率档位、运行模式与硬件故障位枚举
 * ============================================================================ */

/**
 * @brief STS3215 寄存器 `0x06` 波特率枚举编码表
 */
typedef enum {
    STS_BAUD_1000000 = 0,   /*!< 1,000,000 bps (1Mbps，飞特出厂默认值) */
    STS_BAUD_500000  = 1,   /*!< 500,000 bps */
    STS_BAUD_250000  = 2,   /*!< 250,000 bps */
    STS_BAUD_128000  = 3,   /*!< 128,000 bps */
    STS_BAUD_115200  = 4,   /*!< 115,200 bps */
    STS_BAUD_76800   = 5,   /*!< 76,800 bps */
    STS_BAUD_57600   = 6,   /*!< 57,600 bps */
    STS_BAUD_38400   = 7,   /*!< 38,400 bps */
} sts_baud_code_t;

/**
 * @brief STS3215 寄存器 `0x21` 工作模式枚举
 */
typedef enum {
    STS_MODE_POSITION_SERVO = 0, /*!< 模式 0: 绝对位置伺服模式（机械臂关节默认标准模式） */
    STS_MODE_WHEEL_SPEED    = 1, /*!< 模式 1: 恒速连续旋转模式（轮式底盘电机模式） */
    STS_MODE_PWM_OPEN_LOOP  = 2, /*!< 模式 2: PWM 开环输出调压模式 */
    STS_MODE_STEP_RELATIVE  = 3, /*!< 模式 3: 步进相对位移模式 */
} sts_operation_mode_t;

/**
 * @brief STS3215 寄存器 `0x41` 及应答帧 Status 字段的硬件故障位掩码
 */
typedef enum {
    STS_FAULT_NONE          = 0x00,
    STS_FAULT_VOLTAGE       = (1U << 0), /*!< Bit 0: 供电过压或欠压告警 */
    STS_FAULT_SENSOR        = (1U << 1), /*!< Bit 1: 磁编码器角度传感器异常 */
    STS_FAULT_OVER_TEMP     = (1U << 2), /*!< Bit 2: 内部过温告警 */
    STS_FAULT_OVER_CURRENT  = (1U << 3), /*!< Bit 3: 过流告警 */
    STS_FAULT_ANGLE_LIMIT   = (1U << 4), /*!< Bit 4: 角度超限告警（部分固件） */
    STS_FAULT_OVERLOAD      = (1U << 5), /*!< Bit 5: 堵转过载保护触发告警 */
} sts_fault_flag_t;

#ifdef __cplusplus
}
#endif

#endif /* STS3215_REG_H */
