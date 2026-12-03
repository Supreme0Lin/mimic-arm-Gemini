/**
 * @file mock_sts_bus_hal.c
 * @brief 虚拟六轴 STS3215 串联总线仿真器（实现 `sts_bus_hal.h` 全部接口，用于无硬件全栈回归测试）
 *
 * 【仿真能力】
 * 1. 在内存中完整模拟 6 颗飞特 STS3215 舵机 (ID 1~6) 的 72 字节寄存器表（含型号 777、12.1V 电压、温度、位置更新等）；
 * 2. 支持切换 `enable_half_duplex_echo`：测试“微雪带主控板（无回显）”与“纯硬件半双工板（带回显）”两种物理电路；
 * 3. 支持切换 `drop_sync_read`：模拟部分转接板不转发 `0x82 SYNC_READ`，验证驱动自动降级为单播轮询；
 * 4. 支持模拟波特率不匹配与 TX/RX 线序接反，验证 `sts3215_auto_diagnose_bus` 的全自动故障自愈能力！
 */

#include "sts_bus_hal.h"
#include "sts_protocol.h"
#include "sts3215_reg.h"
#include <stdio.h>
#include <string.h>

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

/* 暴露给测试主程序控制的全局仿真环境 */
sim_bus_env_t g_sim_bus;

void sim_bus_reset_6dof_arm(uint32_t required_baud, int req_tx, int req_rx)
{
    memset(&g_sim_bus, 0, sizeof(g_sim_bus));
    g_sim_bus.required_baud    = required_baud;
    g_sim_bus.required_tx_gpio = req_tx;
    g_sim_bus.required_rx_gpio = req_rx;

    for (uint8_t id = 1; id <= 6; ++id) {
        sim_servo_t *s = &g_sim_bus.servos[id];
        s->present     = true;
        s->status_bits = 0x00;

        /* 写入型号 777 (0x0309 小端) */
        sts_le16_encode(STS3215_MODEL_NUMBER, &s->mem[STS_REG_MODEL_L], &s->mem[STS_REG_MODEL_H]);
        s->mem[STS_REG_ID]            = id;
        s->mem[STS_REG_BAUD_RATE]     = STS_BAUD_1000000;
        s->mem[STS_REG_EEPROM_LOCK]   = 1U;
        s->mem[STS_REG_TORQUE_ENABLE] = 0U;

        /* 初始位置设为 2048，电压 12.1V (121)，温度 34°C，电流 20 LSB (130mA) */
        sts_le16_encode(2048U, &s->mem[STS_REG_PRESENT_POSITION_L], &s->mem[STS_REG_PRESENT_POSITION_H]);
        sts_le16_encode(1000U, &s->mem[STS_REG_TORQUE_LIMIT_L],     &s->mem[STS_REG_TORQUE_LIMIT_H]);
        s->mem[STS_REG_PRESENT_VOLTAGE]     = 121U;
        s->mem[STS_REG_PRESENT_TEMPERATURE] = 34U;
        sts_le16_encode(20U, &s->mem[STS_REG_PRESENT_CURRENT_L], &s->mem[STS_REG_PRESENT_CURRENT_H]);
    }
}

static void sim_append_rx(const uint8_t *bytes, size_t len)
{
    if (g_sim_bus.rx_len + len <= sizeof(g_sim_bus.rx_fifo)) {
        memcpy(g_sim_bus.rx_fifo + g_sim_bus.rx_len, bytes, len);
        g_sim_bus.rx_len += len;
    }
}

static void sim_send_status_packet(uint8_t id, uint8_t status, const uint8_t *payload, uint8_t payload_len)
{
    uint8_t pkt[64];
    pkt[0] = 0xFFU;
    pkt[1] = 0xFFU;
    pkt[2] = id;
    pkt[3] = (uint8_t)(payload_len + 2U);
    pkt[4] = status;
    if (payload != NULL && payload_len > 0) {
        memcpy(&pkt[5], payload, payload_len);
    }
    pkt[5U + payload_len] = sts_calc_checksum(&pkt[2], (size_t)payload_len + 3U);
    sim_append_rx(pkt, (size_t)payload_len + 6U);
}

static void sim_apply_servo_write(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len)
{
    if (id > STS_MAX_UNICAST_ID || !g_sim_bus.servos[id].present) {
        return;
    }
    sim_servo_t *s = &g_sim_bus.servos[id];
    if ((size_t)addr + len > sizeof(s->mem)) {
        return;
    }

    /* 处理特殊中位校准魔法值 0x80 */
    if (addr == STS_REG_TORQUE_ENABLE && len == 1U && data[0] == STS_TORQUE_CALIBRATE_MID) {
        sts_le16_encode(2048U, &s->mem[STS_REG_PRESENT_POSITION_L], &s->mem[STS_REG_PRESENT_POSITION_H]);
        s->mem[STS_REG_TORQUE_ENABLE] = 0U;
        return;
    }

    /* 处理修改舵机 ID */
    if (addr == STS_REG_ID && len == 1U && s->mem[STS_REG_EEPROM_LOCK] == 0U) {
        uint8_t new_id = data[0];
        if (new_id <= STS_MAX_UNICAST_ID && new_id != id) {
            g_sim_bus.servos[new_id] = *s;
            g_sim_bus.servos[new_id].mem[STS_REG_ID] = new_id;
            s->present = false;
        }
        return;
    }

    memcpy(&s->mem[addr], data, len);

    /* 若写入了目标位置 (0x2A..0x2B)，仿真器自动将当前位置同步到目标位置并置扭矩 ON */
    if (addr <= STS_REG_GOAL_POSITION_L && (addr + len) >= (STS_REG_GOAL_POSITION_H + 1U)) {
        s->mem[STS_REG_PRESENT_POSITION_L] = s->mem[STS_REG_GOAL_POSITION_L];
        s->mem[STS_REG_PRESENT_POSITION_H] = s->mem[STS_REG_GOAL_POSITION_H];
        s->mem[STS_REG_TORQUE_ENABLE]      = 1U;
    }
}

esp_err_t sts_hal_init(sts_bus_hal_t *bus, const sts_hal_config_t *cfg)
{
    if (bus == NULL || cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(bus, 0, sizeof(*bus));
    bus->is_initialized      = true;
    bus->uart_port           = cfg->uart_port;
    bus->tx_gpio_num         = cfg->tx_gpio_num;
    bus->rx_gpio_num         = cfg->rx_gpio_num;
    bus->baud_rate           = cfg->baud_rate;
    bus->turnaround_delay_us = cfg->turnaround_delay_us;
    bus->bus_mutex           = (void *)0x1;
    return ESP_OK;
}

esp_err_t sts_hal_deinit(sts_bus_hal_t *bus)
{
    if (bus == NULL || !bus->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    bus->is_initialized = false;
    return ESP_OK;
}

esp_err_t sts_hal_lock(sts_bus_hal_t *bus, uint32_t timeout_ms)
{
    (void)timeout_ms;
    return (bus != NULL && bus->is_initialized) ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t sts_hal_unlock(sts_bus_hal_t *bus)
{
    return (bus != NULL && bus->is_initialized) ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t sts_hal_set_baudrate(sts_bus_hal_t *bus, uint32_t baud_rate)
{
    if (bus == NULL || !bus->is_initialized || baud_rate == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    bus->baud_rate = baud_rate;
    return ESP_OK;
}

esp_err_t sts_hal_swap_pins(sts_bus_hal_t *bus)
{
    if (bus == NULL || !bus->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    int tmp          = bus->tx_gpio_num;
    bus->tx_gpio_num = bus->rx_gpio_num;
    bus->rx_gpio_num = tmp;
    return ESP_OK;
}

esp_err_t sts_hal_flush_rx(sts_bus_hal_t *bus)
{
    if (bus == NULL || !bus->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    g_sim_bus.rx_len      = 0;
    g_sim_bus.rx_read_pos = 0;
    return ESP_OK;
}

esp_err_t sts_hal_write_bytes(sts_bus_hal_t *bus,
                              const uint8_t *data,
                              size_t len,
                              uint32_t tx_done_timeout_ms)
{
    (void)tx_done_timeout_ms;
    if (bus == NULL || !bus->is_initialized || data == NULL || len < 6U) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 1. 如果引脚接对且开启了硬件半双工回显，先把主机发出的整帧原样回显进 RX FIFO */
    const bool pins_ok = (bus->tx_gpio_num == g_sim_bus.required_tx_gpio &&
                          bus->rx_gpio_num == g_sim_bus.required_rx_gpio);
    if (pins_ok && g_sim_bus.enable_half_duplex_echo) {
        sim_append_rx(data, len);
    }

    /* 2. 如果引脚接反或波特率与总线不匹配，舵机无法正确解码，静默不回包 */
    if (!pins_ok || bus->baud_rate != g_sim_bus.required_baud) {
        return ESP_OK;
    }

    /* 3. 校验请求帧头与 Checksum */
    if (data[0] != 0xFFU || data[1] != 0xFFU) {
        return ESP_OK;
    }
    const uint8_t id      = data[2];
    const uint8_t msg_len = data[3];
    const uint8_t inst    = data[4];
    if ((size_t)msg_len + 4U != len) {
        return ESP_OK;
    }
    if (sts_calc_checksum(&data[2], len - 3U) != data[len - 1U]) {
        return ESP_OK;
    }

    /* 4. 分发模拟舵机指令 */
    if (inst == STS_INST_PING && id <= STS_MAX_UNICAST_ID) {
        if (g_sim_bus.servos[id].present) {
            sim_send_status_packet(id, g_sim_bus.servos[id].status_bits, NULL, 0);
        }
    } else if (inst == STS_INST_READ && id <= STS_MAX_UNICAST_ID) {
        uint8_t addr = data[5];
        uint8_t rlen = data[6];
        if (g_sim_bus.servos[id].present && (size_t)addr + rlen <= sizeof(g_sim_bus.servos[id].mem)) {
            sim_send_status_packet(id,
                                   g_sim_bus.servos[id].status_bits,
                                   &g_sim_bus.servos[id].mem[addr],
                                   rlen);
        }
    } else if (inst == STS_INST_WRITE) {
        uint8_t addr = data[5];
        uint8_t wlen = (uint8_t)(msg_len - 3U);
        if (id == STS_BROADCAST_ID) {
            for (uint16_t sid = 0; sid <= STS_MAX_UNICAST_ID; ++sid) {
                sim_apply_servo_write((uint8_t)sid, addr, &data[6], wlen);
            }
        } else if (id <= STS_MAX_UNICAST_ID && g_sim_bus.servos[id].present) {
            sim_apply_servo_write(id, addr, &data[6], wlen);
            /* 注意：若刚修改了 ID 寄存器，原 ID 已迁移，不再按旧 ID 发应答 */
            if (addr != STS_REG_ID) {
                sim_send_status_packet(id, g_sim_bus.servos[id].status_bits, NULL, 0);
            }
        }
    } else if (inst == STS_INST_SYNC_WRITE && id == STS_BROADCAST_ID) {
        uint8_t addr     = data[5];
        uint8_t each_len = data[6];
        size_t pos       = 7U;
        while (pos + 1U + each_len <= len - 1U) {
            uint8_t sid = data[pos++];
            sim_apply_servo_write(sid, addr, &data[pos], each_len);
            pos += each_len;
        }
    } else if (inst == STS_INST_SYNC_READ && id == STS_BROADCAST_ID) {
        if (!g_sim_bus.drop_sync_read) {
            uint8_t addr = data[5];
            uint8_t rlen = data[6];
            uint8_t cnt  = (uint8_t)(msg_len - 4U);
            for (uint8_t i = 0; i < cnt; ++i) {
                uint8_t sid = data[7U + i];
                if (sid <= STS_MAX_UNICAST_ID && g_sim_bus.servos[sid].present) {
                    sim_send_status_packet(sid,
                                           g_sim_bus.servos[sid].status_bits,
                                           &g_sim_bus.servos[sid].mem[addr],
                                           rlen);
                }
            }
        }
    }

    return ESP_OK;
}

esp_err_t sts_hal_read_exact(sts_bus_hal_t *bus,
                             uint8_t *buf,
                             size_t expected_len,
                             size_t *out_read_len,
                             uint32_t timeout_ms)
{
    (void)bus;
    (void)timeout_ms;
    size_t avail   = g_sim_bus.rx_len - g_sim_bus.rx_read_pos;
    size_t to_copy = (avail < expected_len) ? avail : expected_len;
    if (to_copy > 0) {
        memcpy(buf, g_sim_bus.rx_fifo + g_sim_bus.rx_read_pos, to_copy);
        g_sim_bus.rx_read_pos += to_copy;
    }
    *out_read_len = to_copy;
    return (to_copy == expected_len) ? ESP_OK : ESP_ERR_TIMEOUT;
}

esp_err_t sts_hal_read_stream(sts_bus_hal_t *bus,
                              uint8_t *buf,
                              size_t max_len,
                              size_t *out_read_len,
                              uint32_t total_timeout_ms,
                              uint32_t idle_gap_ms)
{
    (void)bus;
    (void)total_timeout_ms;
    (void)idle_gap_ms;
    size_t avail   = g_sim_bus.rx_len - g_sim_bus.rx_read_pos;
    size_t to_copy = (avail < max_len) ? avail : max_len;
    if (to_copy > 0) {
        memcpy(buf, g_sim_bus.rx_fifo + g_sim_bus.rx_read_pos, to_copy);
        g_sim_bus.rx_read_pos += to_copy;
    }
    *out_read_len = to_copy;
    return (to_copy > 0) ? ESP_OK : ESP_ERR_TIMEOUT;
}

uint64_t sts_hal_millis(void)
{
    g_sim_bus.sim_millis += 1ULL;
    return g_sim_bus.sim_millis;
}

void sts_hal_delay_ms(uint32_t ms)
{
    g_sim_bus.sim_millis += ms;
}

void sts_hal_delay_us(uint32_t us)
{
    (void)us;
}
