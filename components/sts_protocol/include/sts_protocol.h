/**
 * @file sts_protocol.h
 * @brief 飞特 SCS/STS 串行总线舵机 - 帧协议与事务层 (Transaction & Framing Layer)
 *
 * 【设计说明】
 * 本层位于 `sts_bus_hal`（硬件抽象层）之上、`sts3215_drv`（设备驱动层）之下，负责：
 * 1. 飞特二进制帧协议组包与解包：`[0xFF] [0xFF] [ID] [Length] [Inst/Status] [Params...] [Checksum]`
 * 2. STS 系列小端序（Little-Endian, 低字节在前）16位数据编解码与“最高位符号-数值码（Sign-Magnitude）”转换。
 * 3. 完整的请求-应答事务闭环：自动加解锁总线、清空残留缓存、自适应剔除单线半双工硬件回显（Echo）、
 *    校验帧头/ID/长度/Checksum、提取舵机硬件告警状态字（过压/过温/过流/过载），并在偶发干扰时自动重试。
 * 4. 高效多轴并发指令支持：`SYNC_WRITE (0x83)`（单帧同步控制 6 个轴）与 `SYNC_READ (0x82)`（单帧批量读取 6 个轴）。
 */

#ifndef STS_PROTOCOL_H
#define STS_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "sts_bus_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 飞特串行舵机标准协议常量定义
 * ============================================================================ */

#define STS_FRAME_HEADER_BYTE       0xFFU   /*!< 帧同步起始字节（连续两个 0xFF） */
#define STS_BROADCAST_ID            0xFEU   /*!< 广播 ID (254)：所有挂载舵机均接收执行，但不返回应答包 */
#define STS_MAX_UNICAST_ID          253U    /*!< 单播最大合法舵机 ID (0 ~ 253) */
#define STS_MAX_FRAME_SIZE          256U    /*!< 单帧缓冲区最大字节上限 */
#define STS_MAX_SYNC_SERVOS         16U     /*!< SyncWrite / SyncRead 单次支持的最大舵机数量（6轴绰绰有余） */

/**
 * @brief 飞特舵机标准指令集枚举 (Instruction Byte)
 */
typedef enum {
    STS_INST_PING       = 0x01, /*!< 查询在线状态指令：不读写寄存器，仅请求目标舵机返回状态包 */
    STS_INST_READ       = 0x02, /*!< 读内存表指令：参数为 [起始地址, 读取长度] */
    STS_INST_WRITE      = 0x03, /*!< 即时写内存表指令：收到后立即生效 */
    STS_INST_REG_WRITE  = 0x04, /*!< 异步缓存写指令：先把目标参数存入各舵机缓冲，等 ACTION 广播再同时执行 */
    STS_INST_REG_ACTION = 0x05, /*!< 触发异步写执行指令：常以 0xFE 广播发送，触发所有 REG_WRITE 同步动作 */
    STS_INST_RESET      = 0x06, /*!< 恢复出厂设置指令：将 EEPROM 参数恢复默认值（注：部分固件会重置或保留 ID） */
    STS_INST_SYNC_READ  = 0x82, /*!< 同步批量读指令：一条广播请求让多个舵机按序依次回传相同地址段的数据 */
    STS_INST_SYNC_WRITE = 0x83, /*!< 同步批量写指令：一条广播帧同时向多个舵机写入相同地址段的不同数据（无回包） */
} sts_instruction_t;

/**
 * @brief 同步批量读 (`SYNC_READ`) 单个舵机的结果槽位结构体
 */
typedef struct {
    uint8_t id;                 /*!< 目标舵机 ID */
    bool    ok;                 /*!< 该舵机本轮是否成功回包并通过 Checksum 校验 */
    uint8_t servo_status;       /*!< 舵机回包携带的硬件告警状态字节 (0 表示正常，非 0 见故障位掩码) */
    uint8_t data[32];           /*!< 读取到的寄存器原始数据拷贝（最多支持单次读取 32 字节连续寄存器） */
} sts_sync_read_slot_t;

/**
 * @brief 协议与事务层上下文结构体
 */
typedef struct {
    sts_bus_hal_t *hal;         /*!< 绑定的底层硬件抽象层句柄 */
    uint32_t timeout_ms;        /*!< 单次事务默认应答超时时间（毫秒，115200 波特率下建议 12~20ms） */
    uint8_t  max_retries;       /*!< 单播读写校验失败或超时时的自动重发次数（建议 1~2 次） */
    bool     expect_write_ack;  /*!< 普通单播 WRITE 指令是否等待应答包（对应舵机寄存器 8 返回级别 Level=1，默认 true） */
} sts_protocol_t;

/* ============================================================================
 * 纯算法编解码内联/辅助函数（与硬件无关，便于单元测试与跨层复用）
 * ============================================================================ */

/**
 * @brief 计算飞特协议校验和 (Checksum)
 *
 * 计算公式：`Checksum = ~(ID + Length + Inst_or_Status + Param_0 + ... + Param_{N-1}) & 0xFF`
 * 注意：帧头的两个 `0xFF` 不参与校验和累加。
 *
 * @param[in] body_without_header  指向从 `ID` 字段开始的缓冲区（不含前两个 0xFF）
 * @param[in] body_len             参与累加的字节数（不含末尾 Checksum 本身）
 * @return 1 字节按位取反校验和
 */
uint8_t sts_calc_checksum(const uint8_t *body_without_header, size_t body_len);

/**
 * @brief 将主机 16 位无符号整数拆分为 STS 小端序双字节（低字节在前，高字节在后）
 *
 * @param[in]  val      16 位无符号数值
 * @param[out] out_low  低 8 位字节输出指针
 * @param[out] out_high 高 8 位字节输出指针
 */
static inline void sts_le16_encode(uint16_t val, uint8_t *out_low, uint8_t *out_high)
{
    *out_low  = (uint8_t)(val & 0xFFU);
    *out_high = (uint8_t)((val >> 8) & 0xFFU);
}

/**
 * @brief 将 STS 小端序双字节还原为主机 16 位无符号整数
 *
 * @param[in] low   低 8 位字节
 * @param[in] high  高 8 位字节
 * @return 组合后的 16 位无符号整数
 */
static inline uint16_t sts_le16_decode(uint8_t low, uint8_t high)
{
    return (uint16_t)(((uint16_t)high << 8) | (uint16_t)low);
}

/**
 * @brief 将有符号整数编码为飞特“符号-数值码（Sign-Magnitude）”16位无符号字
 *
 * 【原理解析】
 * 飞特 STS3215 的位置（多圈/步进模式）、速度、电流、零位偏移以及负载并不是用标准 C 语言补码存储负数，
 * 而是用某个指定比特位（如 bit 15 或 bit 10）表示方向符号（1=负，0=正），其余低位存储绝对值幅值。
 *
 * @param[in] value     带符号物理量整数
 * @param[in] sign_bit  符号位所在的 bit 索引（位置/速度/电流传 15，负载传 10）
 * @return 编码后的 16 位寄存器原始字
 */
uint16_t sts_sign_mag_encode(int32_t value, uint8_t sign_bit);

/**
 * @brief 将飞特“符号-数值码（Sign-Magnitude）”16位寄存器原始字解码为 C 语言有符号整数
 *
 * @param[in] raw_word  从寄存器读出的 16 位无符号原始字
 * @param[in] sign_bit  符号位所在的 bit 索引（位置/速度/电流传 15，负载传 10）
 * @return 解码后的带符号整数
 */
int32_t sts_sign_mag_decode(uint16_t raw_word, uint8_t sign_bit);

/* ============================================================================
 * 协议与事务层核心 API
 * ============================================================================ */

/**
 * @brief 初始化飞特协议事务层对象
 *
 * @param[out] proto             待初始化的协议层句柄
 * @param[in]  hal               已初始化的 `sts_bus_hal_t` 指针
 * @param[in]  timeout_ms        默认单帧等待超时时间（毫秒，传 0 则默认使用 15ms）
 * @param[in]  max_retries       单播通信失败时的自动重试次数
 * @param[in]  expect_write_ack  单播写指令是否等待舵机返回状态应答包（出厂默认 Level=1 均会返回，传 true）
 * @return
 *  - ESP_OK: 成功
 *  - ESP_ERR_INVALID_ARG: 参数为空或 HAL 未初始化
 */
esp_err_t sts_proto_init(sts_protocol_t *proto,
                         sts_bus_hal_t *hal,
                         uint32_t timeout_ms,
                         uint8_t max_retries,
                         bool expect_write_ack);

/**
 * @brief 发送 PING 指令检测指定 ID 的舵机是否在线
 *
 * @note 内部已针对半双工回显做防误判消歧：若收到与 PING 请求完全一致的 6 字节（恰好对应 Status=0x01 欠压位），
 *       会自动追加一次异长寄存器读取二次核验，杜绝空载回显导致的“假在线”。
 *
 * @param[in]  proto             协议层句柄
 * @param[in]  id                目标舵机 ID (0 ~ 253，不支持 0xFE 广播 Ping)
 * @param[out] out_servo_status  可选输出：舵机当前硬件状态告警位（不需要可传 NULL）
 * @return
 *  - ESP_OK: 舵机在线且校验通过
 *  - ESP_ERR_TIMEOUT: 舵机无响应（掉线/断电/波特率不匹配/线序反）
 *  - ESP_ERR_INVALID_CRC: 收到响应但校验和错误
 */
esp_err_t sts_proto_ping(sts_protocol_t *proto, uint8_t id, uint8_t *out_servo_status);

/**
 * @brief 读取单个舵机连续一段内存表寄存器 (`INST_READ = 0x02`)
 *
 * @param[in]  proto             协议层句柄
 * @param[in]  id                目标舵机 ID (0 ~ 253)
 * @param[in]  mem_addr          起始寄存器地址
 * @param[out] out_data          输出数据缓冲区
 * @param[in]  read_len          要读取的连续字节长度 (1 ~ 64)
 * @param[out] out_servo_status  可选输出：舵机硬件状态告警字（不需要可传 NULL）
 * @return ESP_OK / ESP_ERR_TIMEOUT / ESP_ERR_INVALID_CRC / ESP_ERR_INVALID_RESPONSE
 */
esp_err_t sts_proto_read(sts_protocol_t *proto,
                         uint8_t id,
                         uint8_t mem_addr,
                         uint8_t *out_data,
                         uint8_t read_len,
                         uint8_t *out_servo_status);

/**
 * @brief 便捷封装：读取单个舵机 1 字节寄存器
 */
esp_err_t sts_proto_read_u8(sts_protocol_t *proto,
                            uint8_t id,
                            uint8_t mem_addr,
                            uint8_t *out_val,
                            uint8_t *out_servo_status);

/**
 * @brief 便捷封装：读取单个舵机 2 字节小端寄存器（自动拼装为 uint16_t）
 */
esp_err_t sts_proto_read_u16(sts_protocol_t *proto,
                             uint8_t id,
                             uint8_t mem_addr,
                             uint16_t *out_val,
                             uint8_t *out_servo_status);

/**
 * @brief 向单个（或广播）舵机连续一段寄存器即时写入数据 (`INST_WRITE = 0x03`)
 *
 * @param[in]  proto             协议层句柄
 * @param[in]  id                目标舵机 ID (0 ~ 253，或 0xFE 广播写)
 * @param[in]  mem_addr          起始寄存器地址
 * @param[in]  data              待写入数据缓冲区
 * @param[in]  write_len         写入字节数
 * @param[out] out_servo_status  可选输出：舵机应答状态字（广播或关闭应答时置 0，可传 NULL）
 * @return ESP_OK 或通信错误码
 */
esp_err_t sts_proto_write(sts_protocol_t *proto,
                          uint8_t id,
                          uint8_t mem_addr,
                          const uint8_t *data,
                          uint8_t write_len,
                          uint8_t *out_servo_status);

/**
 * @brief 便捷封装：向舵机写入 1 字节寄存器
 */
esp_err_t sts_proto_write_u8(sts_protocol_t *proto,
                             uint8_t id,
                             uint8_t mem_addr,
                             uint8_t val,
                             uint8_t *out_servo_status);

/**
 * @brief 便捷封装：向舵机写入 2 字节小端寄存器
 */
esp_err_t sts_proto_write_u16(sts_protocol_t *proto,
                              uint8_t id,
                              uint8_t mem_addr,
                              uint16_t val,
                              uint8_t *out_servo_status);

/**
 * @brief 异步缓存写寄存器 (`INST_REG_WRITE = 0x04`)
 *
 * 写入的数据暂存在目标舵机的缓冲寄存器中不会立刻动作，直到收到 `sts_proto_reg_action()` 才统一执行。
 */
esp_err_t sts_proto_reg_write(sts_protocol_t *proto,
                              uint8_t id,
                              uint8_t mem_addr,
                              const uint8_t *data,
                              uint8_t write_len,
                              uint8_t *out_servo_status);

/**
 * @brief 触发异步写指令同时生效 (`INST_REG_ACTION = 0x05`)
 *
 * 默认使用广播 ID `0xFE` 发送，让总线上所有之前收到 `REG_WRITE` 的舵机在同一时刻启动运动。
 *
 * @param[in] proto 协议层句柄
 * @param[in] id    目标舵机 ID（通常传 `STS_BROADCAST_ID`）
 * @return ESP_OK 或发送错误码
 */
esp_err_t sts_proto_reg_action(sts_protocol_t *proto, uint8_t id);

/**
 * @brief 同步批量写多个舵机的同一段连续寄存器 (`INST_SYNC_WRITE = 0x83`) —— 六轴联动核心指令
 *
 * 【为什么机械臂联动必须用 SYNC_WRITE】
 * 如果依次给 1~6 号舵机发 6 条单播 `WRITE` 并等待 6 次回包，在 115200 波特率下 6 个轴启动会存在十余毫秒的先后错位。
 * 使用 `SYNC_WRITE` 只发**一帧广播包**，包含全部 6 颗舵机各自的目标参数，所有舵机在同一帧结束瞬间同时动作，无回包阻塞，吞吐率提升数倍！
 *
 * 帧格式：`[0xFF][0xFF][0xFE][(data_len+1)*count + 4][0x83][mem_addr][data_len] { [ID_i][Data_i...] }*count [Checksum]`
 *
 * @param[in] proto          协议层句柄
 * @param[in] ids            舵机 ID 数组（长度为 `servo_count`）
 * @param[in] servo_count    参与同步写的舵机数量 (1 ~ `STS_MAX_SYNC_SERVOS`)
 * @param[in] mem_addr       每个舵机要写入的起始寄存器地址（如 `0x29` 加速度起始）
 * @param[in] flat_data      按舵机顺序紧密排列的数据缓冲区，总字节数为 `servo_count * each_data_len`
 * @param[in] each_data_len  每个舵机写入的字节长度（如 `WritePosEx` 为 7 字节）
 * @return ESP_OK 或参数/发送错误码
 */
esp_err_t sts_proto_sync_write(sts_protocol_t *proto,
                               const uint8_t *ids,
                               uint8_t servo_count,
                               uint8_t mem_addr,
                               const uint8_t *flat_data,
                               uint8_t each_data_len);

/**
 * @brief 同步批量读多个舵机的同一段连续寄存器 (`INST_SYNC_READ = 0x82`) —— 六轴状态采集核心指令
 *
 * 发送一条广播请求帧后，列表中的舵机会按 `slots[0].id ... slots[count-1].id` 的顺序依次回传数据包。
 * 即使其中某颗舵机断线未响应，也不会影响其余在线舵机的数据正常解析，结果分别填入对应的 `slots[i]`。
 *
 * @param[in]    proto             协议层句柄
 * @param[inout] slots             输入各槽位待查询的 `id`，输出各槽位的 `ok`、`servo_status` 与 `data`
 * @param[in]    servo_count       待查询舵机数量 (1 ~ `STS_MAX_SYNC_SERVOS`)
 * @param[in]    mem_addr          起始寄存器地址（如 `56` 当前位置低字节）
 * @param[in]    read_len          每个舵机要读取的连续字节长度 (1 ~ 32)
 * @param[out]   out_success_count 可选输出：本轮成功收到有效回包的舵机个数（不需要可传 NULL）
 * @return
 *  - ESP_OK: 全部 `servo_count` 颗舵机均成功回包
 *  - ESP_ERR_TIMEOUT: 没有任何舵机回包 (`success_count == 0`)
 *  - ESP_ERR_INVALID_RESPONSE: 部分舵机回包成功，部分舵机掉线 (`0 < success_count < servo_count`)
 */
esp_err_t sts_proto_sync_read(sts_protocol_t *proto,
                              sts_sync_read_slot_t *slots,
                              uint8_t servo_count,
                              uint8_t mem_addr,
                              uint8_t read_len,
                              uint8_t *out_success_count);

/**
 * @brief 发送恢复出厂参数指令 (`INST_RESET = 0x06`)
 */
esp_err_t sts_proto_reset(sts_protocol_t *proto, uint8_t id, uint8_t *out_servo_status);

#ifdef __cplusplus
}
#endif

#endif /* STS_PROTOCOL_H */
