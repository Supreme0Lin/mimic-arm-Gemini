/**
 * @file sts_protocol.c
 * @brief 飞特 SCS/STS 串行总线舵机 - 帧协议与事务层实现
 */

#include "sts_protocol.h"
#include <string.h>
#include "esp_log.h"

static const char *TAG = "sts_proto";

/* 默认超时与发送等待上限 */
#define STS_DEFAULT_TIMEOUT_MS          18U
#define STS_TX_DONE_TIMEOUT_MS          25U
#define STS_SYNC_READ_IDLE_GAP_MS       4U

uint8_t sts_calc_checksum(const uint8_t *body_without_header, size_t body_len)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < body_len; ++i) {
        sum += body_without_header[i];
    }
    return (uint8_t)(~(sum & 0xFFU));
}

uint16_t sts_sign_mag_encode(int32_t value, uint8_t sign_bit)
{
    if (sign_bit >= 16) {
        sign_bit = 15;
    }
    const uint16_t mag_mask = (uint16_t)((1U << sign_bit) - 1U);
    if (value < 0) {
        uint32_t abs_val = (uint32_t)(-value);
        if (abs_val > mag_mask) {
            abs_val = mag_mask;
        }
        return (uint16_t)((1U << sign_bit) | (uint16_t)abs_val);
    } else {
        uint32_t pos_val = (uint32_t)value;
        if (pos_val > mag_mask) {
            pos_val = mag_mask;
        }
        return (uint16_t)pos_val;
    }
}

int32_t sts_sign_mag_decode(uint16_t raw_word, uint8_t sign_bit)
{
    if (sign_bit >= 16) {
        sign_bit = 15;
    }
    const uint16_t sign_mask = (uint16_t)(1U << sign_bit);
    const uint16_t mag_mask  = (uint16_t)(sign_mask - 1U);
    int32_t magnitude = (int32_t)(raw_word & mag_mask);
    return (raw_word & sign_mask) ? -magnitude : magnitude;
}

esp_err_t sts_proto_init(sts_protocol_t *proto,
                         sts_bus_hal_t *hal,
                         uint32_t timeout_ms,
                         uint8_t max_retries,
                         bool expect_write_ack)
{
    if (proto == NULL || hal == NULL || !hal->is_initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    proto->hal              = hal;
    proto->timeout_ms       = (timeout_ms > 0) ? timeout_ms : STS_DEFAULT_TIMEOUT_MS;
    proto->max_retries      = max_retries;
    proto->expect_write_ack = expect_write_ack;
    return ESP_OK;
}

/**
 * @brief 内部辅助函数：组装标准请求帧（PING / READ / WRITE / REG_WRITE / REG_ACTION / RESET）
 *
 * 帧结构：
 * - 无内存地址参数指令（如 PING / ACTION / RESET）: `[FF][FF][ID][0x02][Inst][Checksum]` (共 6 字节)
 * - 带内存地址参数指令（如 READ / WRITE）:          `[FF][FF][ID][param_len + 3][Inst][MemAddr][Params...][Checksum]`
 */
static size_t sts_build_std_packet(uint8_t *out_frame,
                                   uint8_t id,
                                   sts_instruction_t inst,
                                   bool has_mem_addr,
                                   uint8_t mem_addr,
                                   const uint8_t *params,
                                   uint8_t param_len)
{
    out_frame[0] = STS_FRAME_HEADER_BYTE;
    out_frame[1] = STS_FRAME_HEADER_BYTE;
    out_frame[2] = id;

    if (!has_mem_addr) {
        out_frame[3] = 2U; /* Length = Inst(1) + Checksum(1) */
        out_frame[4] = (uint8_t)inst;
        out_frame[5] = sts_calc_checksum(&out_frame[2], 3U);
        return 6U;
    }

    const uint8_t msg_len = (uint8_t)(param_len + 3U); /* Inst(1) + MemAddr(1) + Params(N) + Checksum(1) */
    out_frame[3] = msg_len;
    out_frame[4] = (uint8_t)inst;
    out_frame[5] = mem_addr;
    if (params != NULL && param_len > 0) {
        memcpy(&out_frame[6], params, param_len);
    }
    const size_t body_len = (size_t)param_len + 4U; /* ID + Len + Inst + MemAddr + Params */
    out_frame[2U + body_len] = sts_calc_checksum(&out_frame[2], body_len);
    return 3U + body_len;
}

/**
 * @brief 内部辅助函数：在字节流缓冲区中定位并校验指定舵机 ID 的状态回包
 *
 * 状态回包结构：`[0xFF][0xFF][ID][expected_data_len + 2][Status][Data_0 ... Data_{N-1}][Checksum]`
 *
 * @param[in]  stream             接收到的原始字节流（已剔除可能的 TX 回显）
 * @param[in]  stream_len         字节流有效长度
 * @param[in]  expected_id        期望匹配的舵机 ID
 * @param[in]  expected_data_len  期望的数据载荷长度（不含 Status 和 Checksum；如 Ping/Write 应答为 0）
 * @param[out] out_data           数据载荷拷贝目标（expected_data_len == 0 时可为 NULL）
 * @param[out] out_status         舵机状态字输出指针（可为 NULL）
 * @return
 *  - ESP_OK: 找到完整帧且校验和正确
 *  - ESP_ERR_INVALID_CRC: 找到帧头/ID/长度匹配的帧，但校验和错误
 *  - ESP_ERR_NOT_FOUND: 字节流中未找到匹配的完整帧
 */
static esp_err_t sts_parse_reply_from_stream(const uint8_t *stream,
                                             size_t stream_len,
                                             uint8_t expected_id,
                                             uint8_t expected_data_len,
                                             uint8_t *out_data,
                                             uint8_t *out_status)
{
    const size_t frame_len = (size_t)expected_data_len + 6U;
    if (stream_len < frame_len) {
        return ESP_ERR_NOT_FOUND;
    }

    bool saw_crc_error = false;

    /* 滑动窗口搜索 [0xFF, 0xFF, expected_id] 帧头，能够自动跨过总线切换瞬间的单个杂散前导 0xFF 字节 */
    for (size_t pos = 0; pos + frame_len <= stream_len; ++pos) {
        if (stream[pos] != STS_FRAME_HEADER_BYTE || stream[pos + 1] != STS_FRAME_HEADER_BYTE) {
            continue;
        }
        /* 若紧跟的还是 0xFF（例如连续 3 个 0xFF 前导），继续后移一格 */
        if (stream[pos + 2] == STS_FRAME_HEADER_BYTE) {
            continue;
        }
        if (stream[pos + 2] != expected_id) {
            continue;
        }
        if (stream[pos + 3] != (uint8_t)(expected_data_len + 2U)) {
            continue;
        }

        const uint8_t rx_cksum   = stream[pos + frame_len - 1U];
        const uint8_t calc_cksum = sts_calc_checksum(&stream[pos + 2U], (size_t)expected_data_len + 3U);
        if (rx_cksum != calc_cksum) {
            saw_crc_error = true;
            continue;
        }

        if (out_status != NULL) {
            *out_status = stream[pos + 4U];
        }
        if (out_data != NULL && expected_data_len > 0) {
            memcpy(out_data, &stream[pos + 5U], expected_data_len);
        }
        return ESP_OK;
    }

    return saw_crc_error ? ESP_ERR_INVALID_CRC : ESP_ERR_NOT_FOUND;
}

/**
 * @brief 内部核心单次收发引擎（兼容“带主控转发板无回显”与“纯硬件半双工带回显”两种电路）
 *
 * 【半双工回显自适应剔除逻辑】
 * 1. 清空 RX 残留后发送 `tx_frame`（长度 `tx_len`）。
 * 2. 若不需要应答包（如广播帧 `0xFE`），直接返回 `ESP_OK`。
 * 3. 先按无回显场景读取 `reply_frame_len = expected_data_len + 6` 个字节：
 *    - 若微雪板带主控转发（无回显），这 `reply_frame_len` 字节就是完整舵机回包，立即解析返回，零额外等待！
 *    - 若检测到收到的前缀与刚才发出的 `tx_frame` 字节逐一吻合，说明当前物理链路存在单线硬件回显（Echo），
 *      立即补读剩余的 `tx_len` 字节，把前 `tx_len` 个回显字节剥离后再送入解析器。
 *
 * @param[out] out_ambiguous_echo 输出标志：仅当收到字节数恰好等于 `tx_len` 且与 `tx_frame` 完全一致、后续无新字节时置 true
 */
static esp_err_t sts_transceive_once(sts_protocol_t *proto,
                                     const uint8_t *tx_frame,
                                     size_t tx_len,
                                     bool wait_reply,
                                     uint8_t expected_id,
                                     uint8_t expected_data_len,
                                     uint8_t *out_data,
                                     uint8_t *out_status,
                                     bool *out_ambiguous_echo)
{
    if (out_ambiguous_echo != NULL) {
        *out_ambiguous_echo = false;
    }

    esp_err_t err = sts_hal_flush_rx(proto->hal);
    if (err != ESP_OK) {
        return err;
    }

    err = sts_hal_write_bytes(proto->hal, tx_frame, tx_len, STS_TX_DONE_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    if (!wait_reply) {
        if (out_status != NULL) {
            *out_status = 0;
        }
        return ESP_OK;
    }

    const size_t reply_frame_len = (size_t)expected_data_len + 6U;
    uint8_t rx_buf[STS_MAX_FRAME_SIZE * 2U];
    if ((tx_len + reply_frame_len + 4U) > sizeof(rx_buf)) {
        return ESP_ERR_NO_MEM;
    }

    size_t got_first = 0;
    sts_hal_read_exact(proto->hal, rx_buf, reply_frame_len, &got_first, proto->timeout_ms);
    if (got_first == 0) {
        return ESP_ERR_TIMEOUT;
    }

    size_t total_rx = got_first;
    const size_t cmp_len = (got_first < tx_len) ? got_first : tx_len;

    /* 判断前导字节是否为自身发送帧的硬件回显 */
    if (cmp_len >= 4U && memcmp(rx_buf, tx_frame, cmp_len) == 0) {
        const size_t target_with_echo = tx_len + reply_frame_len;
        if (total_rx < target_with_echo) {
            size_t got_more = 0;
            sts_hal_read_exact(proto->hal,
                               rx_buf + total_rx,
                               target_with_echo - total_rx,
                               &got_more,
                               proto->timeout_ms);
            total_rx += got_more;
        }

        if (total_rx > tx_len) {
            /* 收到回显之后的真实舵机应答字节，剥离前 tx_len 个回显字节后解析 */
            err = sts_parse_reply_from_stream(rx_buf + tx_len,
                                              total_rx - tx_len,
                                              expected_id,
                                              expected_data_len,
                                              out_data,
                                              out_status);
            if (err == ESP_ERR_NOT_FOUND && total_rx == target_with_echo) {
                size_t extra = 0;
                sts_hal_read_exact(proto->hal, rx_buf + total_rx, 2U, &extra, 3U);
                if (extra > 0) {
                    total_rx += extra;
                    err = sts_parse_reply_from_stream(rx_buf + tx_len,
                                                      total_rx - tx_len,
                                                      expected_id,
                                                      expected_data_len,
                                                      out_data,
                                                      out_status);
                }
            }
            if (err == ESP_ERR_NOT_FOUND) {
                return ESP_ERR_TIMEOUT;
            }
            return err;
        }

        /*
         * 边界情况：只收到了 tx_len 个与发送帧一模一样的字节，后面再无任何字节。
         * - 对于绝大部分指令（如 WRITE 或 READ 长度 != 2），发送帧格式根本不可能是合法回包，`sts_parse_reply_from_stream` 会直接返回 NOT_FOUND -> TIMEOUT。
         * - 唯独对于 PING 指令 (`FF FF ID 02 01 Cksum`)，若无回显且舵机恰好处于 Status=0x01（电压告警）时，真实回包与请求帧同构！
         *   因此标记 `out_ambiguous_echo = true`，交由 `sts_proto_ping` 用异长读指令做一次 100% 确定的消歧验证。
         */
        if (total_rx == tx_len && tx_len == reply_frame_len) {
            esp_err_t parse_err = sts_parse_reply_from_stream(rx_buf,
                                                              total_rx,
                                                              expected_id,
                                                              expected_data_len,
                                                              out_data,
                                                              out_status);
            if (parse_err == ESP_OK) {
                if (out_ambiguous_echo != NULL) {
                    *out_ambiguous_echo = true;
                }
                return ESP_OK;
            }
        }
        return ESP_ERR_TIMEOUT;
    }

    /* 无回显路径：直接解析接收缓冲区；若因前导 1~2 个杂散毛刺字节导致长度差一点，补读最多 2 字节 */
    err = sts_parse_reply_from_stream(rx_buf,
                                      total_rx,
                                      expected_id,
                                      expected_data_len,
                                      out_data,
                                      out_status);
    if (err == ESP_ERR_NOT_FOUND && total_rx == reply_frame_len) {
        size_t extra = 0;
        sts_hal_read_exact(proto->hal, rx_buf + total_rx, 2U, &extra, 3U);
        if (extra > 0) {
            total_rx += extra;
            err = sts_parse_reply_from_stream(rx_buf,
                                              total_rx,
                                              expected_id,
                                              expected_data_len,
                                              out_data,
                                              out_status);
        }
    }

    if (err == ESP_ERR_NOT_FOUND) {
        return ESP_ERR_TIMEOUT;
    }
    return err;
}

/**
 * @brief 内部带总线互斥锁与自动重试的标准事务封装
 */
static esp_err_t sts_execute_transaction(sts_protocol_t *proto,
                                         const uint8_t *tx_frame,
                                         size_t tx_len,
                                         bool wait_reply,
                                         uint8_t expected_id,
                                         uint8_t expected_data_len,
                                         uint8_t *out_data,
                                         uint8_t *out_status,
                                         bool *out_ambiguous_echo)
{
    esp_err_t lock_err = sts_hal_lock(proto->hal, proto->timeout_ms * 4U + 50U);
    if (lock_err != ESP_OK) {
        return lock_err;
    }

    esp_err_t last_err = ESP_FAIL;
    const uint8_t attempts = wait_reply ? (uint8_t)(proto->max_retries + 1U) : 1U;

    for (uint8_t attempt = 0; attempt < attempts; ++attempt) {
        last_err = sts_transceive_once(proto,
                                       tx_frame,
                                       tx_len,
                                       wait_reply,
                                       expected_id,
                                       expected_data_len,
                                       out_data,
                                       out_status,
                                       out_ambiguous_echo);
        if (last_err == ESP_OK) {
            break;
        }
        /* 若还要重试，给总线留出 1ms 平静窗口 */
        if (attempt + 1U < attempts) {
            sts_hal_delay_ms(1);
        }
    }

    sts_hal_unlock(proto->hal);
    return last_err;
}

esp_err_t sts_proto_ping(sts_protocol_t *proto, uint8_t id, uint8_t *out_servo_status)
{
    if (proto == NULL || proto->hal == NULL || id > STS_MAX_UNICAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx_frame[8];
    size_t tx_len = sts_build_std_packet(tx_frame, id, STS_INST_PING, false, 0, NULL, 0);

    bool ambiguous_echo = false;
    uint8_t status = 0;
    esp_err_t err = sts_execute_transaction(proto,
                                            tx_frame,
                                            tx_len,
                                            true,
                                            id,
                                            0,
                                            NULL,
                                            &status,
                                            &ambiguous_echo);
    if (err != ESP_OK) {
        return err;
    }

    /*
     * 如果收到与 PING 请求包字节完全一致的 6 字节（Status == 0x01），追加一次读取寄存器 0x05 (ID, 1字节) 的核验：
     * 因为 READ(1字节) 的请求帧长度为 8 字节，而应答帧长度为 7 字节，二者绝不可能因空载回显而混淆。
     */
    if (ambiguous_echo) {
        uint8_t echoed_id = 0;
        err = sts_proto_read_u8(proto, id, 0x05U, &echoed_id, &status);
        if (err != ESP_OK || echoed_id != id) {
            return ESP_ERR_TIMEOUT;
        }
    }

    if (out_servo_status != NULL) {
        *out_servo_status = status;
    }
    return ESP_OK;
}

esp_err_t sts_proto_read(sts_protocol_t *proto,
                         uint8_t id,
                         uint8_t mem_addr,
                         uint8_t *out_data,
                         uint8_t read_len,
                         uint8_t *out_servo_status)
{
    if (proto == NULL || proto->hal == NULL || out_data == NULL ||
        id > STS_MAX_UNICAST_ID || read_len == 0 || read_len > 64U) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx_frame[16];
    size_t tx_len = sts_build_std_packet(tx_frame, id, STS_INST_READ, true, mem_addr, &read_len, 1U);

    return sts_execute_transaction(proto,
                                   tx_frame,
                                   tx_len,
                                   true,
                                   id,
                                   read_len,
                                   out_data,
                                   out_servo_status,
                                   NULL);
}

esp_err_t sts_proto_read_u8(sts_protocol_t *proto,
                            uint8_t id,
                            uint8_t mem_addr,
                            uint8_t *out_val,
                            uint8_t *out_servo_status)
{
    return sts_proto_read(proto, id, mem_addr, out_val, 1U, out_servo_status);
}

esp_err_t sts_proto_read_u16(sts_protocol_t *proto,
                             uint8_t id,
                             uint8_t mem_addr,
                             uint16_t *out_val,
                             uint8_t *out_servo_status)
{
    if (out_val == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t raw[2] = {0, 0};
    esp_err_t err = sts_proto_read(proto, id, mem_addr, raw, 2U, out_servo_status);
    if (err == ESP_OK) {
        *out_val = sts_le16_decode(raw[0], raw[1]);
    }
    return err;
}

esp_err_t sts_proto_write(sts_protocol_t *proto,
                          uint8_t id,
                          uint8_t mem_addr,
                          const uint8_t *data,
                          uint8_t write_len,
                          uint8_t *out_servo_status)
{
    if (proto == NULL || proto->hal == NULL || data == NULL || write_len == 0 || write_len > 64U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (id > STS_MAX_UNICAST_ID && id != STS_BROADCAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx_frame[80];
    size_t tx_len = sts_build_std_packet(tx_frame, id, STS_INST_WRITE, true, mem_addr, data, write_len);

    const bool wait_ack = (id != STS_BROADCAST_ID) && proto->expect_write_ack;
    return sts_execute_transaction(proto,
                                   tx_frame,
                                   tx_len,
                                   wait_ack,
                                   id,
                                   0,
                                   NULL,
                                   out_servo_status,
                                   NULL);
}

esp_err_t sts_proto_write_u8(sts_protocol_t *proto,
                             uint8_t id,
                             uint8_t mem_addr,
                             uint8_t val,
                             uint8_t *out_servo_status)
{
    return sts_proto_write(proto, id, mem_addr, &val, 1U, out_servo_status);
}

esp_err_t sts_proto_write_u16(sts_protocol_t *proto,
                              uint8_t id,
                              uint8_t mem_addr,
                              uint16_t val,
                              uint8_t *out_servo_status)
{
    uint8_t raw[2];
    sts_le16_encode(val, &raw[0], &raw[1]);
    return sts_proto_write(proto, id, mem_addr, raw, 2U, out_servo_status);
}

esp_err_t sts_proto_reg_write(sts_protocol_t *proto,
                              uint8_t id,
                              uint8_t mem_addr,
                              const uint8_t *data,
                              uint8_t write_len,
                              uint8_t *out_servo_status)
{
    if (proto == NULL || proto->hal == NULL || data == NULL || write_len == 0 || write_len > 64U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (id > STS_MAX_UNICAST_ID && id != STS_BROADCAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx_frame[80];
    size_t tx_len = sts_build_std_packet(tx_frame, id, STS_INST_REG_WRITE, true, mem_addr, data, write_len);

    const bool wait_ack = (id != STS_BROADCAST_ID) && proto->expect_write_ack;
    return sts_execute_transaction(proto,
                                   tx_frame,
                                   tx_len,
                                   wait_ack,
                                   id,
                                   0,
                                   NULL,
                                   out_servo_status,
                                   NULL);
}

esp_err_t sts_proto_reg_action(sts_protocol_t *proto, uint8_t id)
{
    if (proto == NULL || proto->hal == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (id > STS_MAX_UNICAST_ID && id != STS_BROADCAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx_frame[8];
    size_t tx_len = sts_build_std_packet(tx_frame, id, STS_INST_REG_ACTION, false, 0, NULL, 0);

    const bool wait_ack = (id != STS_BROADCAST_ID) && proto->expect_write_ack;
    return sts_execute_transaction(proto,
                                   tx_frame,
                                   tx_len,
                                   wait_ack,
                                   id,
                                   0,
                                   NULL,
                                   NULL,
                                   NULL);
}

esp_err_t sts_proto_sync_write(sts_protocol_t *proto,
                               const uint8_t *ids,
                               uint8_t servo_count,
                               uint8_t mem_addr,
                               const uint8_t *flat_data,
                               uint8_t each_data_len)
{
    if (proto == NULL || proto->hal == NULL || ids == NULL || flat_data == NULL ||
        servo_count == 0 || servo_count > STS_MAX_SYNC_SERVOS || each_data_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 计算飞特协议定义的 Length 字段: (L + 1) * N + 4 */
    const size_t per_servo_bytes = (size_t)each_data_len + 1U;
    const size_t msg_len_calc    = per_servo_bytes * (size_t)servo_count + 4U;
    const size_t total_frame_len = msg_len_calc + 4U; /* FF FF FE Len ... */

    if (msg_len_calc > 250U || total_frame_len > STS_MAX_FRAME_SIZE) {
        ESP_LOGE(TAG, "SYNC_WRITE 帧超长: %u 字节", (unsigned)total_frame_len);
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t tx_frame[STS_MAX_FRAME_SIZE];
    tx_frame[0] = STS_FRAME_HEADER_BYTE;
    tx_frame[1] = STS_FRAME_HEADER_BYTE;
    tx_frame[2] = STS_BROADCAST_ID;
    tx_frame[3] = (uint8_t)msg_len_calc;
    tx_frame[4] = (uint8_t)STS_INST_SYNC_WRITE;
    tx_frame[5] = mem_addr;
    tx_frame[6] = each_data_len;

    size_t offset = 7U;
    for (uint8_t i = 0; i < servo_count; ++i) {
        if (ids[i] > STS_MAX_UNICAST_ID) {
            return ESP_ERR_INVALID_ARG;
        }
        tx_frame[offset++] = ids[i];
        memcpy(&tx_frame[offset], flat_data + ((size_t)i * each_data_len), each_data_len);
        offset += each_data_len;
    }

    tx_frame[offset] = sts_calc_checksum(&tx_frame[2], offset - 2U);
    offset += 1U;

    /* 广播指令无应答包，仅加锁发送即可 */
    return sts_execute_transaction(proto,
                                   tx_frame,
                                   offset,
                                   false,
                                   STS_BROADCAST_ID,
                                   0,
                                   NULL,
                                   NULL,
                                   NULL);
}

esp_err_t sts_proto_sync_read(sts_protocol_t *proto,
                              sts_sync_read_slot_t *slots,
                              uint8_t servo_count,
                              uint8_t mem_addr,
                              uint8_t read_len,
                              uint8_t *out_success_count)
{
    if (out_success_count != NULL) {
        *out_success_count = 0;
    }
    if (proto == NULL || proto->hal == NULL || slots == NULL ||
        servo_count == 0 || servo_count > STS_MAX_SYNC_SERVOS ||
        read_len == 0 || read_len > sizeof(slots[0].data)) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 先复位所有槽位状态 */
    for (uint8_t i = 0; i < servo_count; ++i) {
        if (slots[i].id > STS_MAX_UNICAST_ID) {
            return ESP_ERR_INVALID_ARG;
        }
        slots[i].ok           = false;
        slots[i].servo_status = 0;
        memset(slots[i].data, 0, read_len);
    }

    /* 组装 SYNC_READ 广播请求帧: [FF][FF][FE][N+4][0x82][mem_addr][read_len][ID_1...ID_N][Checksum] */
    uint8_t tx_frame[32];
    const uint8_t msg_len = (uint8_t)(servo_count + 4U);
    tx_frame[0] = STS_FRAME_HEADER_BYTE;
    tx_frame[1] = STS_FRAME_HEADER_BYTE;
    tx_frame[2] = STS_BROADCAST_ID;
    tx_frame[3] = msg_len;
    tx_frame[4] = (uint8_t)STS_INST_SYNC_READ;
    tx_frame[5] = mem_addr;
    tx_frame[6] = read_len;

    for (uint8_t i = 0; i < servo_count; ++i) {
        tx_frame[7U + i] = slots[i].id;
    }
    const size_t body_len = (size_t)servo_count + 5U; /* FE + Len + 0x82 + Addr + ReadLen + IDs */
    tx_frame[2U + body_len] = sts_calc_checksum(&tx_frame[2], body_len);
    const size_t tx_len = 3U + body_len;

    const size_t each_reply_len   = (size_t)read_len + 6U;
    const size_t expected_all_len = (size_t)servo_count * each_reply_len;
    uint8_t rx_stream[STS_MAX_SYNC_SERVOS * 38U + 32U];
    const size_t max_capture_len = (tx_len + expected_all_len < sizeof(rx_stream))
                                       ? (tx_len + expected_all_len)
                                       : sizeof(rx_stream);

    esp_err_t lock_err = sts_hal_lock(proto->hal, proto->timeout_ms * 4U + 50U);
    if (lock_err != ESP_OK) {
        return lock_err;
    }

    sts_hal_flush_rx(proto->hal);
    esp_err_t tx_err = sts_hal_write_bytes(proto->hal, tx_frame, tx_len, STS_TX_DONE_TIMEOUT_MS);
    if (tx_err != ESP_OK) {
        sts_hal_unlock(proto->hal);
        return tx_err;
    }

    /*
     * 计算整批回包总超时：例如 115200 波特率下每字节约 87us，6 颗舵机各回 21 字节共 126 字节约 11ms，
     * 加上舵机内部处理时间，给定 `timeout_ms + servo_count * 4ms` 的总上限，同时利用 `4ms` 帧间静默提前退出。
     */
    const uint32_t burst_timeout_ms = proto->timeout_ms + (uint32_t)servo_count * 4U;
    size_t stream_len = 0;
    sts_hal_read_stream(proto->hal,
                        rx_stream,
                        max_capture_len,
                        &stream_len,
                        burst_timeout_ms,
                        STS_SYNC_READ_IDLE_GAP_MS);

    sts_hal_unlock(proto->hal);

    if (stream_len == 0) {
        return ESP_ERR_TIMEOUT;
    }

    /* 若前导字节是 SYNC_READ 请求帧本身的半双工回显，跳过它 */
    size_t parse_offset = 0;
    if (stream_len >= tx_len && memcmp(rx_stream, tx_frame, tx_len) == 0) {
        parse_offset = tx_len;
    }

    if (stream_len <= parse_offset) {
        return ESP_ERR_TIMEOUT;
    }

    const uint8_t *payload_stream = rx_stream + parse_offset;
    const size_t   payload_len    = stream_len - parse_offset;

    uint8_t ok_cnt = 0;
    for (uint8_t i = 0; i < servo_count; ++i) {
        esp_err_t per_err = sts_parse_reply_from_stream(payload_stream,
                                                        payload_len,
                                                        slots[i].id,
                                                        read_len,
                                                        slots[i].data,
                                                        &slots[i].servo_status);
        if (per_err == ESP_OK) {
            slots[i].ok = true;
            ok_cnt++;
        }
    }

    if (out_success_count != NULL) {
        *out_success_count = ok_cnt;
    }

    if (ok_cnt == 0) {
        return ESP_ERR_TIMEOUT;
    }
    return (ok_cnt == servo_count) ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t sts_proto_reset(sts_protocol_t *proto, uint8_t id, uint8_t *out_servo_status)
{
    if (proto == NULL || proto->hal == NULL || id > STS_MAX_UNICAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx_frame[8];
    size_t tx_len = sts_build_std_packet(tx_frame, id, STS_INST_RESET, false, 0, NULL, 0);

    return sts_execute_transaction(proto,
                                   tx_frame,
                                   tx_len,
                                   proto->expect_write_ack,
                                   id,
                                   0,
                                   NULL,
                                   out_servo_status,
                                   NULL);
}
