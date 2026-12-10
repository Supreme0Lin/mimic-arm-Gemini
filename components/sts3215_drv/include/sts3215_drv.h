/**
 * @file sts3215_drv.h
 * @brief 飞特 STS3215 串行总线舵机 - 设备驱动层 (Device Driver Layer)
 *
 * 【设计说明】
 * 本层面向“单颗或多颗 STS3215 舵机硬件实体”，将晦涩的寄存器地址和字节偏移封装为直观的工程函数：
 * - 支持单舵机与多舵机同步位置控制（带速度、梯形加速度规划的 `WritePosEx` / `SyncWritePosEx`）；
 * - 支持单次突发读取全部遥测物理量（位置、转速、负载千分比、电压 mV、温度 °C、电流 mA、运动状态与故障位）；
 * - 支持动态扭矩上限调节（夹爪防堵转）、一键硬件中位 2048 标定、安全 EEPROM 解锁改 ID/波特率；
 * - 内置**总线扫描与全自动链路诊断器** (`sts3215_auto_diagnose_bus`)：当接线或波特率不确定时，
 *   可自动遍历常用波特率（115200 / 1000000 / 500000 等）与 TX/RX 正反线序，秒级定位硬件链路状态。
 */

#ifndef STS3215_DRV_H
#define STS3215_DRV_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "sts3215_reg.h"
#include "sts_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 单颗 STS3215 舵机实时遥测反馈数据结构（已换算为标准工程物理单位）
 */
typedef struct {
    uint8_t  id;                /*!< 舵机 ID */
    bool     online;            /*!< 本次采集是否在线有效 */
    int32_t  position_steps;    /*!< 当前编码器位置步数（单圈标准模式 0 ~ 4095，2048 为中位） */
    int32_t  speed_steps_s;     /*!< 当前角速度（单位: steps/s，正负表示旋转方向） */
    int16_t  load_permille;     /*!< 当前电机驱动负载千分比（-1000 ~ +1000，对应 -100.0% ~ +100.0% PWM） */
    uint16_t voltage_mv;        /*!< 当前供电电压（单位: mV，例如 12100 表示 12.1V） */
    uint8_t  temperature_c;     /*!< 当前内部温度（单位: °C） */
    int32_t  current_ma;        /*!< 当前工作电流（单位: mA，按 6.5mA/LSB 换算） */
    bool     is_moving;         /*!< 是否正在运动（true=移动中，false=已到位静止） */
    uint8_t  fault_flags;       /*!< 硬件故障告警位掩码（0 表示健康，非 0 见 `sts_fault_flag_t`） */
} sts3215_telemetry_t;

/**
 * @brief 多舵机同步位置运动目标结构体（供 `sts3215_sync_write_pos_ex` 使用）
 */
typedef struct {
    uint8_t  id;                /*!< 目标舵机 ID */
    int16_t  position_steps;    /*!< 目标编码器步数（单圈模式 0 ~ 4095） */
    uint16_t speed_steps_s;     /*!< 目标最高运行速度（单位: steps/s，0 表示不限速全速运行） */
    uint8_t  acc;               /*!< 起停梯形加速度（0 ~ 254，单位: 100 steps/s^2，推荐 20~80 使启停柔和） */
} sts3215_pos_goal_t;

/**
 * @brief 自动链路诊断结果结构体
 */
typedef struct {
    bool     found_any;         /*!< 是否成功探测到至少 1 颗舵机 */
    uint32_t detected_baud;     /*!< 探测成功的 ESP32 UART 波特率 */
    int      detected_tx_gpio;  /*!< 探测成功的 TX 引脚号 */
    int      detected_rx_gpio;  /*!< 探测成功的 RX 引脚号 */
    bool     pins_were_swapped; /*!< 相比初始配置是否发生了 TX/RX 互换 */
    uint8_t  online_ids[16];    /*!< 扫描到的在线舵机 ID 列表（最多记录前 16 颗） */
    uint8_t  online_count;      /*!< 扫描到的在线舵机总数 */
} sts3215_diag_report_t;

/**
 * @brief STS3215 驱动句柄结构体
 */
typedef struct {
    sts_protocol_t *proto;          /*!< 绑定的底层协议与事务层实例指针 */
    bool sync_read_unsupported;     /*!< 自适应标志：若转接板主控不支持 0x82 广播读转发，自动记忆并切至单播快速轮询 */
} sts3215_drv_t;

/* ============================================================================
 * 1. 初始化、在线探测与自动诊断 API
 * ============================================================================ */

/**
 * @brief 初始化 STS3215 设备驱动对象
 *
 * @param[out] drv    驱动对象指针
 * @param[in]  proto  已初始化的 `sts_protocol_t` 协议层指针
 * @return ESP_OK 或 ESP_ERR_INVALID_ARG
 */
esp_err_t sts3215_init(sts3215_drv_t *drv, sts_protocol_t *proto);

/**
 * @brief Ping 指定舵机并读取其硬件型号编码（STS3215 典型返回 777）
 *
 * @param[in]  drv        驱动句柄
 * @param[in]  id         目标舵机 ID
 * @param[out] out_model  可选输出：舵机内部型号编码（可传 NULL）
 * @param[out] out_fault  可选输出：舵机状态字（可传 NULL）
 * @return ESP_OK 表示在线且成功读回型号
 */
esp_err_t sts3215_ping_and_read_model(sts3215_drv_t *drv,
                                      uint8_t id,
                                      uint16_t *out_model,
                                      uint8_t *out_fault);

/**
 * @brief 扫描指定 ID 区间 `[start_id, end_id]` 内所有在线的舵机
 *
 * @param[in]  drv           驱动句柄
 * @param[in]  start_id      起始 ID（例如 1）
 * @param[in]  end_id        结束 ID（例如 6 或 20，最大 253）
 * @param[out] out_ids       输出在线 ID 数组
 * @param[in]  max_out       `out_ids` 数组最大容量
 * @param[out] out_found_cnt 实际扫描到的在线舵机数量
 * @return ESP_OK（即使找到 0 颗也返回 ESP_OK，具体数量看 `*out_found_cnt`）
 */
esp_err_t sts3215_scan_range(sts3215_drv_t *drv,
                             uint8_t start_id,
                             uint8_t end_id,
                             uint8_t *out_ids,
                             size_t max_out,
                             size_t *out_found_cnt);

/**
 * @brief 智能全链路自动诊断：依次探测常用波特率 (当前值 / 115200 / 1000000 / 500000) 及正反 TX/RX 引脚
 *
 * 若在某组配置下成功扫描到 `[1 .. max_scan_id]` 范围内的舵机：
 * - 若 `keep_working_config == true`，则自动保留该能正常通信的波特率与引脚映射；
 * - 若未找到任何舵机，自动恢复诊断前的原始波特率与引脚配置，绝不破坏现场。
 *
 * @param[in]  drv                  驱动句柄
 * @param[in]  max_scan_id          每个档位测试的最大舵机 ID（针对六轴机械臂建议传 6 或 10，加快诊断速度）
 * @param[in]  keep_working_config  找到可用配置后是否直接生效保留
 * @param[out] out_report           诊断详细报告输出指针
 * @return ESP_OK 表示找到在线舵机，ESP_ERR_NOT_FOUND 表示所有组合均无响应
 */
esp_err_t sts3215_auto_diagnose_bus(sts3215_drv_t *drv,
                                    uint8_t max_scan_id,
                                    bool keep_working_config,
                                    sts3215_diag_report_t *out_report);

/* ============================================================================
 * 2. 扭矩开关、柔性限扭与运动控制 API
 * ============================================================================ */

/**
 * @brief 开启或关闭单个（或 0xFE 广播全部）舵机的扭矩输出
 *
 * @param[in] drv     驱动句柄
 * @param[in] id      舵机 ID（传 `STS_BROADCAST_ID` 可一键关闭/开启整条总线所有舵机扭力）
 * @param[in] enable  true = 锁力保持位置，false = 卸力自由状态（可人工手掰示教）
 * @return ESP_OK 或通信错误码
 */
esp_err_t sts3215_set_torque(sts3215_drv_t *drv, uint8_t id, bool enable);

/**
 * @brief 使用 SYNC_WRITE 同步设置多颗指定舵机的扭矩开关
 */
esp_err_t sts3215_sync_set_torque(sts3215_drv_t *drv,
                                  const uint8_t *ids,
                                  uint8_t count,
                                  bool enable);

/**
 * @brief 动态设置舵机运行期最大输出扭矩限制（SRAM 寄存器 `0x30`，掉电恢复 EPROM 默认值）
 *
 * 【应用场景】
 * 机械臂第 6 轴夹爪闭合抓紧物体时必然发生机械阻挡：若保持 100% 扭矩 (30kg·cm)，电流会飙升至 2A+ 并导致发热过载报警；
 * 将夹爪扭矩限制设为 `350 ~ 600` (35%~60%)，即可实现柔和恒力夹持。
 *
 * @param[in] drv              驱动句柄
 * @param[in] id               舵机 ID
 * @param[in] torque_permille  最大扭矩千分比 (0 ~ 1000，1000 代表 100%)
 * @return ESP_OK 或通信错误码
 */
esp_err_t sts3215_set_torque_limit(sts3215_drv_t *drv, uint8_t id, uint16_t torque_permille);

/**
 * @brief 单舵机带速度与梯形加速度的位置伺服指令 (`WritePosEx`)
 *
 * 一次性向 `0x29 ~ 0x2F` 连续写入 7 字节 `[ACC, Pos_L, Pos_H, Time_L(0), Time_H(0), Speed_L, Speed_H]`。
 * 注意：向目标位置寄存器写入后，STS3215 固件会自动使能扭矩输出。
 *
 * @param[in] drv             驱动句柄
 * @param[in] id              目标舵机 ID
 * @param[in] position_steps  目标位置步数 (标准单圈 0 ~ 4095)
 * @param[in] speed_steps_s   最高运行速度 (单位: steps/s，推荐 200 ~ 2400；0 表示不限速)
 * @param[in] acc             起停加速度 (0 ~ 254，单位: 100 steps/s^2，推荐 30 ~ 80)
 * @return ESP_OK 或通信错误码
 */
esp_err_t sts3215_write_pos_ex(sts3215_drv_t *drv,
                               uint8_t id,
                               int16_t position_steps,
                               uint16_t speed_steps_s,
                               uint8_t acc);

/**
 * @brief 多舵机单帧同步位置伺服指令 (`SyncWritePosEx`) —— 六轴平滑联动底层核心接口
 *
 * 将多个舵机各自的 `(目标步数, 目标速度, 加速度)` 打包进同一帧 `SYNC_WRITE (0x83)` 广播包一次发出，
 * 所有轴在同一微秒级时刻同时起步。
 *
 * @param[in] drv    驱动句柄
 * @param[in] goals  各轴运动目标数组
 * @param[in] count  舵机数量 (1 ~ `STS_MAX_SYNC_SERVOS`)
 * @return ESP_OK 或错误码
 */
esp_err_t sts3215_sync_write_pos_ex(sts3215_drv_t *drv,
                                    const sts3215_pos_goal_t *goals,
                                    uint8_t count);

/**
 * @brief 切换舵机工作模式（位置模式 / 恒速轮式模式 / PWM 开环模式 / 步进模式）
 *
 * @param[in] drv              驱动句柄
 * @param[in] id               目标舵机 ID
 * @param[in] mode             目标运行模式枚举
 * @param[in] save_to_eeprom   true = 解锁并永久写入 EPROM；false = 仅本次上电临时切换
 * @return ESP_OK 或错误码
 */
esp_err_t sts3215_set_mode(sts3215_drv_t *drv,
                           uint8_t id,
                           sts_operation_mode_t mode,
                           bool save_to_eeprom);

/**
 * @brief 恒速模式 (`STS_MODE_WHEEL_SPEED`) 下设置连续旋转速度与加速度
 *
 * @param[in] drv            驱动句柄
 * @param[in] id             舵机 ID
 * @param[in] speed_steps_s  带方向符号的速度 (-3400 ~ +3400 steps/s，0 为停止)
 * @param[in] acc            加减速斜率 (0 ~ 254)
 * @return ESP_OK 或错误码
 */
esp_err_t sts3215_write_wheel_speed(sts3215_drv_t *drv,
                                    uint8_t id,
                                    int16_t speed_steps_s,
                                    uint8_t acc);

/* ============================================================================
 * 3. 状态遥测读取 API (单播突发读 & 六轴 SYNC_READ 批量读)
 * ============================================================================ */

/**
 * @brief 将从寄存器 `56..70` 读出的 15 字节原始数组解析为物理量遥测结构体
 *
 * @param[in]  id        舵机 ID
 * @param[in]  raw_15b   长度为 15 字节的寄存器原始数据 (对应地址 `0x38 ~ 0x46`)
 * @param[in]  status_b  应答包携带的状态字节（会与寄存器 `65` 的故障位合并）
 * @param[out] out_tel   解析后的遥测物理量结构体
 */
void sts3215_parse_telemetry_block(uint8_t id,
                                   const uint8_t raw_15b[STS_TELEMETRY_BLOCK_LEN],
                                   uint8_t status_b,
                                   sts3215_telemetry_t *out_tel);

/**
 * @brief 单次事务读取指定舵机的完整 15 字节实时遥测状态（位置/速度/负载/电压/温度/电流/运动标志/故障码）
 *
 * @param[in]  drv      驱动句柄
 * @param[in]  id       目标舵机 ID
 * @param[out] out_tel  遥测结果输出指针
 * @return ESP_OK 或通信错误码
 */
esp_err_t sts3215_read_telemetry(sts3215_drv_t *drv, uint8_t id, sts3215_telemetry_t *out_tel);

/**
 * @brief 使用 `SYNC_READ` 单次批量读取多颗舵机的完整实时遥测状态
 *
 * @param[in]  drv            驱动句柄
 * @param[in]  ids            待查询舵机 ID 数组（如 `{1, 2, 3, 4, 5, 6}`）
 * @param[in]  count          舵机数量
 * @param[out] out_tel_array  输出遥测结构体数组（长度至少为 `count`，离线舵机的 `.online` 会被置为 `false`）
 * @param[out] out_ok_count   可选输出：成功读回的舵机数量（可传 NULL）
 * @return
 *  - ESP_OK: 全部舵机均成功读回
 *  - ESP_ERR_INVALID_RESPONSE: 部分舵机读回成功（具体看每个元素的 `.online` 字段）
 *  - ESP_ERR_TIMEOUT: 全部舵机均未响应
 */
esp_err_t sts3215_sync_read_telemetry(sts3215_drv_t *drv,
                                      const uint8_t *ids,
                                      uint8_t count,
                                      sts3215_telemetry_t *out_tel_array,
                                      uint8_t *out_ok_count);

/**
 * @brief 仅快速读取单个舵机当前编码器步数（2字节轻量读取）
 */
esp_err_t sts3215_read_position(sts3215_drv_t *drv, uint8_t id, int32_t *out_pos_steps);

/* ============================================================================
 * 4. 标定与 EPROM 参数持久化配置 API
 * ============================================================================ */

/**
 * @brief 硬件中位校准：将指定舵机当前输出轴所在的物理角度直接标定为编码器中心点 `2048`
 *
 * 【原理】向寄存器 `0x28 (STS_REG_TORQUE_ENABLE)` 写入特殊值 `128 (0x80)`，
 * STS3215 内部固件会自动计算当前磁编码角度与 `2048` 的差值并写入内部 `OFS` 偏移寄存器。
 *
 * @param[in] drv  驱动句柄
 * @param[in] id   目标舵机 ID（不可为广播 ID，建议逐轴确认无误后标定）
 * @return ESP_OK 或错误码
 */
esp_err_t sts3215_calibrate_midpoint(sts3215_drv_t *drv, uint8_t id);

/**
 * @brief 解锁或锁定舵机 EPROM 写保护 (`0x37`)
 *
 * @param[in] drv   驱动句柄
 * @param[in] id    目标舵机 ID
 * @param[in] lock  true = 加锁保护（日常运行态），false = 解锁允许修改 EPROM
 * @return ESP_OK 或错误码
 */
esp_err_t sts3215_set_eeprom_lock(sts3215_drv_t *drv, uint8_t id, bool lock);

/**
 * @brief 配置舵机位置环 PID 参数 (EPROM 区，先读后写，值不同才解锁写入并立即重新加锁)
 */
esp_err_t sts3215_set_pos_pid(sts3215_drv_t *drv, uint8_t id, uint8_t kp, uint8_t kd, uint8_t ki);

/**
 * @brief 安全修改舵机总线 ID 并永久保存到 EPROM
 *
 * 流程：检查新 ID 未被占用 -> 卸力 -> 解锁 EPROM -> 写新 ID -> 延时等待内部 Flash 写入 -> 用新 ID 重新加锁并 Ping 校验。
 *
 * @param[in] drv     驱动句柄
 * @param[in] old_id  当前舵机 ID
 * @param[in] new_id  新舵机 ID (0 ~ 253)
 * @return
 *  - ESP_OK: 改 ID 成功且新 ID 已响应
 *  - ESP_ERR_INVALID_STATE: 总线上已经存在另一颗 `new_id` 的舵机，拒绝覆盖以防 ID 冲突！
 */
esp_err_t sts3215_change_servo_id(sts3215_drv_t *drv, uint8_t old_id, uint8_t new_id);

/**
 * @brief 安全修改舵机内部通信波特率档位并永久保存到 EPROM
 *
 * @note 修改成功后，该舵机立即以新波特率工作；若整条总线直接相连，请记得同步调用 `sts_hal_set_baudrate()`。
 *
 * @param[in] drv        驱动句柄
 * @param[in] id         目标舵机 ID（支持单播或 `STS_BROADCAST_ID` 整条链统一修改）
 * @param[in] baud_code  目标波特率档位枚举 (`sts_baud_code_t`，如 `STS_BAUD_1000000` 或 `STS_BAUD_115200`)
 * @return ESP_OK 或错误码
 */
esp_err_t sts3215_change_servo_baud(sts3215_drv_t *drv, uint8_t id, sts_baud_code_t baud_code);

/**
 * @brief 辅助函数：将硬件故障位掩码格式化为人类可读字符串（用于串口日志诊断）
 *
 * @param[in]  fault_flags  故障位掩码
 * @param[out] buf          字符串输出缓冲区
 * @param[in]  buf_size     缓冲区字节大小
 * @return 指向 `buf` 的指针
 */
const char *sts3215_fault_to_string(uint8_t fault_flags, char *buf, size_t buf_size);

#ifdef __cplusplus
}
#endif

#endif /* STS3215_DRV_H */
