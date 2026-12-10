/**
 * @file sts3215_drv.c
 * @brief 飞特 STS3215 串行总线舵机 - 设备驱动层实现
 */

#include "sts3215_drv.h"
#include <stdio.h>
#include <string.h>
#include "esp_log.h"

static const char *TAG = "sts3215";

/* EPROM 擦写后留给舵机内部 MCU 写 Flash 的安全等待时间 (ms) */
#define STS_EEPROM_WRITE_SETTLE_MS      25U

esp_err_t sts3215_init(sts3215_drv_t *drv, sts_protocol_t *proto)
{
    if (drv == NULL || proto == NULL || proto->hal == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    drv->proto                 = proto;
    drv->sync_read_unsupported = false;
    return ESP_OK;
}

esp_err_t sts3215_ping_and_read_model(sts3215_drv_t *drv,
                                      uint8_t id,
                                      uint16_t *out_model,
                                      uint8_t *out_fault)
{
    if (drv == NULL || drv->proto == NULL || id > STS_MAX_UNICAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t status = 0;
    esp_err_t err = sts_proto_ping(drv->proto, id, &status);
    if (err != ESP_OK) {
        return err;
    }

    if (out_model != NULL) {
        uint16_t model = 0;
        err = sts_proto_read_u16(drv->proto, id, STS_REG_MODEL_L, &model, &status);
        if (err != ESP_OK) {
            return err;
        }
        *out_model = model;
    }

    if (out_fault != NULL) {
        *out_fault = status;
    }
    return ESP_OK;
}

esp_err_t sts3215_scan_range(sts3215_drv_t *drv,
                             uint8_t start_id,
                             uint8_t end_id,
                             uint8_t *out_ids,
                             size_t max_out,
                             size_t *out_found_cnt)
{
    if (out_found_cnt != NULL) {
        *out_found_cnt = 0;
    }
    if (drv == NULL || drv->proto == NULL || out_found_cnt == NULL ||
        start_id > end_id || end_id > STS_MAX_UNICAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 扫描期间临时把重试次数降为 0 并缩短单次超时，避免遍历空 ID 耗时过长 */
    const uint8_t  saved_retries = drv->proto->max_retries;
    const uint32_t saved_timeout = drv->proto->timeout_ms;
    drv->proto->max_retries = 0;
    if (drv->proto->timeout_ms > 10U) {
        drv->proto->timeout_ms = 10U;
    }

    size_t found = 0;
    for (uint16_t id = start_id; id <= end_id; ++id) {
        if (sts_proto_ping(drv->proto, (uint8_t)id, NULL) == ESP_OK) {
            if (out_ids != NULL && found < max_out) {
                out_ids[found] = (uint8_t)id;
            }
            found++;
        }
    }

    drv->proto->max_retries = saved_retries;
    drv->proto->timeout_ms  = saved_timeout;
    *out_found_cnt = found;
    return ESP_OK;
}

esp_err_t sts3215_auto_diagnose_bus(sts3215_drv_t *drv,
                                    uint8_t max_scan_id,
                                    bool keep_working_config,
                                    sts3215_diag_report_t *out_report)
{
    if (drv == NULL || drv->proto == NULL || drv->proto->hal == NULL || out_report == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (max_scan_id == 0 || max_scan_id > STS_MAX_UNICAST_ID) {
        max_scan_id = 6U;
    }

    memset(out_report, 0, sizeof(*out_report));

    sts_bus_hal_t *hal = drv->proto->hal;
    const uint32_t orig_baud = hal->baud_rate;

    /* 候选波特率表：优先检测当前设定波特率，其次覆盖 115200 / 1000000 / 500000 / 250000 / 57600 */
    const uint32_t candidate_bauds[] = {
        orig_baud,
        115200U,
        1000000U,
        500000U,
        250000U,
        57600U
    };
    const size_t num_bauds = sizeof(candidate_bauds) / sizeof(candidate_bauds[0]);

    /* 外层循环测试“当前线序 (swap=0)”与“交换 TX/RX 线序 (swap=1)” */
    for (int pin_phase = 0; pin_phase < 2; ++pin_phase) {
        if (pin_phase == 1) {
            ESP_LOGI(TAG, "正在尝试通过 GPIO 矩阵交换 TX/RX 线序继续诊断...");
            sts_hal_swap_pins(hal);
        }

        for (size_t b = 0; b < num_bauds; ++b) {
            uint32_t test_baud = candidate_bauds[b];
            /* 跳过与 candidate_bauds[0] 重复的当前波特率，避免重复扫描两次 */
            if (b > 0 && test_baud == orig_baud) {
                continue;
            }

            sts_hal_set_baudrate(hal, test_baud);
            sts_hal_delay_ms(5);

            size_t found_cnt = 0;
            sts3215_scan_range(drv,
                               1U,
                               max_scan_id,
                               out_report->online_ids,
                               sizeof(out_report->online_ids),
                               &found_cnt);

            if (found_cnt > 0) {
                out_report->found_any         = true;
                out_report->detected_baud     = test_baud;
                out_report->detected_tx_gpio  = hal->tx_gpio_num;
                out_report->detected_rx_gpio  = hal->rx_gpio_num;
                out_report->pins_were_swapped = (pin_phase == 1);
                out_report->online_count      = (found_cnt > 16U) ? 16U : (uint8_t)found_cnt;

                ESP_LOGI(TAG, "诊断成功! 波特率=%lu, TX=GPIO%d, RX=GPIO%d, 发现 %u 颗舵机",
                         (unsigned long)test_baud, hal->tx_gpio_num, hal->rx_gpio_num, (unsigned)found_cnt);

                if (!keep_working_config) {
                    if (pin_phase == 1) {
                        sts_hal_swap_pins(hal);
                    }
                    sts_hal_set_baudrate(hal, orig_baud);
                }
                return ESP_OK;
            }
        }
    }

    /* 若两轮均未找到任何舵机，将引脚与波特率完整还原回初始配置 */
    sts_hal_swap_pins(hal); /* 第二轮做过一次 swap，再 swap 一次即恢复初始 TX/RX */
    sts_hal_set_baudrate(hal, orig_baud);
    return ESP_ERR_NOT_FOUND;
}

esp_err_t sts3215_set_torque(sts3215_drv_t *drv, uint8_t id, bool enable)
{
    if (drv == NULL || drv->proto == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return sts_proto_write_u8(drv->proto,
                              id,
                              STS_REG_TORQUE_ENABLE,
                              enable ? STS_TORQUE_ON : STS_TORQUE_OFF,
                              NULL);
}

esp_err_t sts3215_sync_set_torque(sts3215_drv_t *drv,
                                  const uint8_t *ids,
                                  uint8_t count,
                                  bool enable)
{
    if (drv == NULL || drv->proto == NULL || ids == NULL || count == 0 || count > STS_MAX_SYNC_SERVOS) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t payload[STS_MAX_SYNC_SERVOS];
    memset(payload, enable ? STS_TORQUE_ON : STS_TORQUE_OFF, count);
    return sts_proto_sync_write(drv->proto, ids, count, STS_REG_TORQUE_ENABLE, payload, 1U);
}

esp_err_t sts3215_set_torque_limit(sts3215_drv_t *drv, uint8_t id, uint16_t torque_permille)
{
    if (drv == NULL || drv->proto == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (torque_permille > STS3215_MAX_TORQUE_PERMILLE) {
        torque_permille = STS3215_MAX_TORQUE_PERMILLE;
    }
    return sts_proto_write_u16(drv->proto, id, STS_REG_TORQUE_LIMIT_L, torque_permille, NULL);
}

/**
 * @brief 内部辅助函数：将单轴运动三元组 (pos, speed, acc) 打包为 `0x29..0x2F` 的 7 字节连续内存块
 */
static void sts3215_pack_pos_ex_7bytes(int16_t position_steps,
                                       uint16_t speed_steps_s,
                                       uint8_t acc,
                                       uint8_t out_7b[7])
{
    if (acc > STS3215_MAX_ACC_VAL) {
        acc = STS3215_MAX_ACC_VAL;
    }
    const uint16_t encoded_pos = sts_sign_mag_encode(position_steps, 15U);

    out_7b[0] = acc;                        /* 0x29: ACC */
    sts_le16_encode(encoded_pos,   &out_7b[1], &out_7b[2]); /* 0x2A..0x2B: Goal Position */
    out_7b[3] = 0U;                         /* 0x2C: Goal Time L (STS3215 位置模式不用时间字，由 Speed+ACC 决定) */
    out_7b[4] = 0U;                         /* 0x2D: Goal Time H */
    sts_le16_encode(speed_steps_s, &out_7b[5], &out_7b[6]); /* 0x2E..0x2F: Goal Speed */
}

esp_err_t sts3215_write_pos_ex(sts3215_drv_t *drv,
                               uint8_t id,
                               int16_t position_steps,
                               uint16_t speed_steps_s,
                               uint8_t acc)
{
    if (drv == NULL || drv->proto == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t buf[7];
    sts3215_pack_pos_ex_7bytes(position_steps, speed_steps_s, acc, buf);
    return sts_proto_write(drv->proto, id, STS_REG_ACC, buf, sizeof(buf), NULL);
}

esp_err_t sts3215_sync_write_pos_ex(sts3215_drv_t *drv,
                                    const sts3215_pos_goal_t *goals,
                                    uint8_t count)
{
    if (drv == NULL || drv->proto == NULL || goals == NULL ||
        count == 0 || count > STS_MAX_SYNC_SERVOS) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t ids[STS_MAX_SYNC_SERVOS];
    uint8_t flat_payload[STS_MAX_SYNC_SERVOS * 7U];

    for (uint8_t i = 0; i < count; ++i) {
        ids[i] = goals[i].id;
        sts3215_pack_pos_ex_7bytes(goals[i].position_steps,
                                   goals[i].speed_steps_s,
                                   goals[i].acc,
                                   &flat_payload[(size_t)i * 7U]);
    }

    return sts_proto_sync_write(drv->proto, ids, count, STS_REG_ACC, flat_payload, 7U);
}

esp_err_t sts3215_set_mode(sts3215_drv_t *drv,
                           uint8_t id,
                           sts_operation_mode_t mode,
                           bool save_to_eeprom)
{
    if (drv == NULL || drv->proto == NULL || (uint8_t)mode > STS_MODE_STEP_RELATIVE) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 切换工作模式前先关闭力矩输出，防止切换瞬间产生电机冲击 */
    esp_err_t err = sts3215_set_torque(drv, id, false);
    if (err != ESP_OK) {
        return err;
    }

    if (save_to_eeprom) {
        err = sts3215_set_eeprom_lock(drv, id, false);
        if (err != ESP_OK) {
            return err;
        }
    }

    err = sts_proto_write_u8(drv->proto, id, STS_REG_OPERATION_MODE, (uint8_t)mode, NULL);
    if (save_to_eeprom) {
        sts_hal_delay_ms(STS_EEPROM_WRITE_SETTLE_MS);
        sts3215_set_eeprom_lock(drv, id, true);
    }
    return err;
}

esp_err_t sts3215_write_wheel_speed(sts3215_drv_t *drv,
                                    uint8_t id,
                                    int16_t speed_steps_s,
                                    uint8_t acc)
{
    if (drv == NULL || drv->proto == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (acc > STS3215_MAX_ACC_VAL) {
        acc = STS3215_MAX_ACC_VAL;
    }

    esp_err_t err = sts_proto_write_u8(drv->proto, id, STS_REG_ACC, acc, NULL);
    if (err != ESP_OK) {
        return err;
    }

    uint16_t encoded_spd = sts_sign_mag_encode(speed_steps_s, 15U);
    return sts_proto_write_u16(drv->proto, id, STS_REG_GOAL_SPEED_L, encoded_spd, NULL);
}

void sts3215_parse_telemetry_block(uint8_t id,
                                   const uint8_t raw_15b[STS_TELEMETRY_BLOCK_LEN],
                                   uint8_t status_b,
                                   sts3215_telemetry_t *out_tel)
{
    if (raw_15b == NULL || out_tel == NULL) {
        return;
    }

    const uint16_t raw_pos  = sts_le16_decode(raw_15b[0],  raw_15b[1]);  /* 56..57 */
    const uint16_t raw_spd  = sts_le16_decode(raw_15b[2],  raw_15b[3]);  /* 58..59 */
    const uint16_t raw_load = sts_le16_decode(raw_15b[4],  raw_15b[5]);  /* 60..61 (bit10 符号!) */
    const uint8_t  raw_volt = raw_15b[6];                                /* 62: 0.1V */
    const uint8_t  raw_temp = raw_15b[7];                                /* 63: 1°C */
    const uint8_t  reg_stat = raw_15b[9];                                /* 65: 故障位 */
    const uint8_t  moving   = raw_15b[10];                               /* 66: 运动标志 */
    const uint16_t raw_curr = sts_le16_decode(raw_15b[13], raw_15b[14]); /* 69..70: 6.5mA */

    const int32_t curr_lsb = sts_sign_mag_decode(raw_curr, 15U);

    out_tel->id             = id;
    out_tel->online         = true;
    out_tel->position_steps = sts_sign_mag_decode(raw_pos, 15U);
    out_tel->speed_steps_s  = sts_sign_mag_decode(raw_spd, 15U);
    out_tel->load_permille  = (int16_t)sts_sign_mag_decode(raw_load, 10U);
    out_tel->voltage_mv     = (uint16_t)raw_volt * 100U;
    out_tel->temperature_c  = raw_temp;
    out_tel->current_ma     = (curr_lsb * 13) / 2; /* 精确整数换算: 1 LSB = 6.5 mA = 13 / 2 mA */
    out_tel->is_moving      = (moving != 0U);
    out_tel->fault_flags    = (uint8_t)(status_b | reg_stat);
}

esp_err_t sts3215_read_telemetry(sts3215_drv_t *drv, uint8_t id, sts3215_telemetry_t *out_tel)
{
    if (drv == NULL || drv->proto == NULL || out_tel == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(out_tel, 0, sizeof(*out_tel));
    out_tel->id = id;

    uint8_t raw[STS_TELEMETRY_BLOCK_LEN];
    uint8_t status_b = 0;
    esp_err_t err = sts_proto_read(drv->proto,
                                   id,
                                   STS_TELEMETRY_START_ADDR,
                                   raw,
                                   STS_TELEMETRY_BLOCK_LEN,
                                   &status_b);
    if (err != ESP_OK) {
        out_tel->online = false;
        return err;
    }

    sts3215_parse_telemetry_block(id, raw, status_b, out_tel);
    return ESP_OK;
}

esp_err_t sts3215_sync_read_telemetry(sts3215_drv_t *drv,
                                      const uint8_t *ids,
                                      uint8_t count,
                                      sts3215_telemetry_t *out_tel_array,
                                      uint8_t *out_ok_count)
{
    if (out_ok_count != NULL) {
        *out_ok_count = 0;
    }
    if (drv == NULL || drv->proto == NULL || ids == NULL || out_tel_array == NULL ||
        count == 0 || count > STS_MAX_SYNC_SERVOS) {
        return ESP_ERR_INVALID_ARG;
    }

    sts_sync_read_slot_t slots[STS_MAX_SYNC_SERVOS];
    for (uint8_t i = 0; i < count; ++i) {
        slots[i].id = ids[i];
        memset(&out_tel_array[i], 0, sizeof(sts3215_telemetry_t));
        out_tel_array[i].id     = ids[i];
        out_tel_array[i].online = false;
    }

    uint8_t ok_cnt = 0;
    esp_err_t err = ESP_ERR_TIMEOUT;

    if (!drv->sync_read_unsupported) {
        err = sts_proto_sync_read(drv->proto,
                                  slots,
                                  count,
                                  STS_TELEMETRY_START_ADDR,
                                  STS_TELEMETRY_BLOCK_LEN,
                                  &ok_cnt);
    }

    /*
     * 兼容性兜底：如果微雪带主控转发板上的固件未实现 0x82 SYNC_READ 转发（表现为 ok_cnt == 0），
     * 自动优雅降级为逐颗单播读取 `sts3215_read_telemetry` 并记忆该特性，后续直接走零等待单播轮询！
     */
    if (ok_cnt == 0) {
        for (uint8_t i = 0; i < count; ++i) {
            if (sts3215_read_telemetry(drv, ids[i], &out_tel_array[i]) == ESP_OK) {
                ok_cnt++;
            }
        }
        if (ok_cnt > 0 && !drv->sync_read_unsupported) {
            drv->sync_read_unsupported = true;
            ESP_LOGW(TAG, "检测到当前控制板不转发 0x82 SYNC_READ，已自动切换为高速单播遥测模式");
        }
        if (out_ok_count != NULL) {
            *out_ok_count = ok_cnt;
        }
        if (ok_cnt == 0) {
            return ESP_ERR_TIMEOUT;
        }
        return (ok_cnt == count) ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
    }

    for (uint8_t i = 0; i < count; ++i) {
        if (slots[i].ok) {
            sts3215_parse_telemetry_block(slots[i].id,
                                          slots[i].data,
                                          slots[i].servo_status,
                                          &out_tel_array[i]);
        }
    }

    if (out_ok_count != NULL) {
        *out_ok_count = ok_cnt;
    }
    return err;
}

esp_err_t sts3215_read_position(sts3215_drv_t *drv, uint8_t id, int32_t *out_pos_steps)
{
    if (drv == NULL || drv->proto == NULL || out_pos_steps == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint16_t raw = 0;
    esp_err_t err = sts_proto_read_u16(drv->proto, id, STS_REG_PRESENT_POSITION_L, &raw, NULL);
    if (err == ESP_OK) {
        *out_pos_steps = sts_sign_mag_decode(raw, 15U);
    }
    return err;
}

esp_err_t sts3215_calibrate_midpoint(sts3215_drv_t *drv, uint8_t id)
{
    if (drv == NULL || drv->proto == NULL || id > STS_MAX_UNICAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 向扭矩开关寄存器 0x28 写入魔法值 128 (0x80)，触发内部中位校准并等待写 EPROM 稳定 */
    esp_err_t err = sts_proto_write_u8(drv->proto,
                                       id,
                                       STS_REG_TORQUE_ENABLE,
                                       STS_TORQUE_CALIBRATE_MID,
                                       NULL);
    if (err == ESP_OK) {
        sts_hal_delay_ms(STS_EEPROM_WRITE_SETTLE_MS);
    }
    return err;
}

esp_err_t sts3215_set_eeprom_lock(sts3215_drv_t *drv, uint8_t id, bool lock)
{
    if (drv == NULL || drv->proto == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return sts_proto_write_u8(drv->proto, id, STS_REG_EEPROM_LOCK, lock ? 1U : 0U, NULL);
}

esp_err_t sts3215_set_pos_pid(sts3215_drv_t *drv, uint8_t id, uint8_t kp, uint8_t kd, uint8_t ki)
{
    if (drv == NULL || drv->proto == NULL || id > STS_MAX_UNICAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t cur_kp = 0U, cur_kd = 0U, cur_ki = 0U;
    esp_err_t err = sts_proto_read_u8(drv->proto, id, STS_REG_POS_KP, &cur_kp, NULL);
    if (err != ESP_OK) {
        return err;
    }
    err = sts_proto_read_u8(drv->proto, id, STS_REG_POS_KD, &cur_kd, NULL);
    if (err != ESP_OK) {
        return err;
    }
    err = sts_proto_read_u8(drv->proto, id, STS_REG_POS_KI, &cur_ki, NULL);
    if (err != ESP_OK) {
        return err;
    }

    if (cur_kp == kp && cur_kd == kd && cur_ki == ki) {
        return ESP_OK;
    }

    err = sts3215_set_eeprom_lock(drv, id, false);
    if (err != ESP_OK) {
        return err;
    }

    if (cur_kp != kp) {
        err = sts_proto_write_u8(drv->proto, id, STS_REG_POS_KP, kp, NULL);
        if (err == ESP_OK) {
            sts_hal_delay_ms(STS_EEPROM_WRITE_SETTLE_MS);
        }
    }
    if (err == ESP_OK && cur_kd != kd) {
        err = sts_proto_write_u8(drv->proto, id, STS_REG_POS_KD, kd, NULL);
        if (err == ESP_OK) {
            sts_hal_delay_ms(STS_EEPROM_WRITE_SETTLE_MS);
        }
    }
    if (err == ESP_OK && cur_ki != ki) {
        err = sts_proto_write_u8(drv->proto, id, STS_REG_POS_KI, ki, NULL);
        if (err == ESP_OK) {
            sts_hal_delay_ms(STS_EEPROM_WRITE_SETTLE_MS);
        }
    }

    sts3215_set_eeprom_lock(drv, id, true);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "舵机 ID=%u 位置环 PID 已更新: Kp=%u->%u, Kd=%u->%u, Ki=%u->%u",
                 id, cur_kp, kp, cur_kd, kd, cur_ki, ki);
    }
    return err;
}

esp_err_t sts3215_change_servo_id(sts3215_drv_t *drv, uint8_t old_id, uint8_t new_id)
{
    if (drv == NULL || drv->proto == NULL ||
        old_id > STS_MAX_UNICAST_ID || new_id > STS_MAX_UNICAST_ID) {
        return ESP_ERR_INVALID_ARG;
    }
    if (old_id == new_id) {
        return ESP_OK;
    }

    /* 1. 防呆检查：确认目标 new_id 当前在总线上无人占用，防止两颗舵机同 ID 撞包瘫痪 */
    if (sts_proto_ping(drv->proto, new_id, NULL) == ESP_OK) {
        ESP_LOGE(TAG, "拒绝修改 ID: 目标 ID=%u 在总线上已存在在线设备!", new_id);
        return ESP_ERR_INVALID_STATE;
    }

    /* 2. 确认 old_id 在线 */
    esp_err_t err = sts_proto_ping(drv->proto, old_id, NULL);
    if (err != ESP_OK) {
        return err;
    }

    /* 3. 卸力 -> 解锁 EPROM -> 写新 ID（注意写完新 ID 瞬间舵机可能已按新 ID 或旧 ID 处理，故关闭应答检查并在之后 Ping 新 ID） */
    sts3215_set_torque(drv, old_id, false);
    err = sts3215_set_eeprom_lock(drv, old_id, false);
    if (err != ESP_OK) {
        return err;
    }

    const bool saved_ack = drv->proto->expect_write_ack;
    drv->proto->expect_write_ack = false;
    sts_proto_write_u8(drv->proto, old_id, STS_REG_ID, new_id, NULL);
    drv->proto->expect_write_ack = saved_ack;

    sts_hal_delay_ms(STS_EEPROM_WRITE_SETTLE_MS);

    /* 4. 使用新 ID 重新锁定 EPROM 并 Ping 校验是否真正改写成功 */
    sts3215_set_eeprom_lock(drv, new_id, true);
    sts_hal_delay_ms(5);
    return sts_proto_ping(drv->proto, new_id, NULL);
}

esp_err_t sts3215_change_servo_baud(sts3215_drv_t *drv, uint8_t id, sts_baud_code_t baud_code)
{
    if (drv == NULL || drv->proto == NULL || (uint8_t)baud_code > STS_BAUD_38400) {
        return ESP_ERR_INVALID_ARG;
    }

    sts3215_set_torque(drv, id, false);
    esp_err_t err = sts3215_set_eeprom_lock(drv, id, false);
    if (err != ESP_OK && id != STS_BROADCAST_ID) {
        return err;
    }

    /* 写入波特率瞬间舵机串口分频改变，应答包已是新波特率，故临时关闭旧波特率下的应答等待 */
    const bool saved_ack = drv->proto->expect_write_ack;
    drv->proto->expect_write_ack = false;
    err = sts_proto_write_u8(drv->proto, id, STS_REG_BAUD_RATE, (uint8_t)baud_code, NULL);
    drv->proto->expect_write_ack = saved_ack;

    sts_hal_delay_ms(STS_EEPROM_WRITE_SETTLE_MS);
    return err;
}

const char *sts3215_fault_to_string(uint8_t fault_flags, char *buf, size_t buf_size)
{
    if (buf == NULL || buf_size == 0) {
        return "";
    }
    if (fault_flags == STS_FAULT_NONE) {
        snprintf(buf, buf_size, "OK");
        return buf;
    }

    buf[0] = '\0';
    size_t used = 0;
    const struct {
        uint8_t bit;
        const char *name;
    } table[] = {
        { STS_FAULT_VOLTAGE,      "VOLT" },
        { STS_FAULT_SENSOR,       "SENS" },
        { STS_FAULT_OVER_TEMP,    "TEMP" },
        { STS_FAULT_OVER_CURRENT, "CURR" },
        { STS_FAULT_ANGLE_LIMIT,  "ANG"  },
        { STS_FAULT_OVERLOAD,     "LOAD" },
    };

    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); ++i) {
        if (fault_flags & table[i].bit) {
            int n = snprintf(buf + used,
                             buf_size - used,
                             "%s%s",
                             (used > 0) ? "|" : "",
                             table[i].name);
            if (n > 0 && (size_t)n < (buf_size - used)) {
                used += (size_t)n;
            }
        }
    }
    return buf;
}
