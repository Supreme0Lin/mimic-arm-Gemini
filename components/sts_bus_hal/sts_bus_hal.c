/**
 * @file sts_bus_hal.c
 * @brief 飞特串行总线舵机 - ESP32-S3 硬件抽象层实现 (适配 ESP-IDF v6.1)
 */

#include "sts_bus_hal.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

static const char *TAG = "sts_hal";

/* 默认环形缓冲区最小安全尺寸，防止调用方传入过小值导致 ESP-IDF 报错 */
#define STS_HAL_MIN_RX_BUF_SIZE     256
#define STS_HAL_MIN_TX_BUF_SIZE     256

/**
 * @brief 内部辅助函数：配置 RX 引脚上拉，防止单线半双工总线在空闲/断线期间产生浮空噪声假字节
 */
static void sts_hal_configure_pin_pullup(int rx_gpio_num)
{
    if (rx_gpio_num >= 0) {
        gpio_pullup_en((gpio_num_t)rx_gpio_num);
    }
}

esp_err_t sts_hal_init(sts_bus_hal_t *bus, const sts_hal_config_t *cfg)
{
    if (bus == NULL || cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (cfg->tx_gpio_num < 0 || cfg->rx_gpio_num < 0 || cfg->tx_gpio_num == cfg->rx_gpio_num) {
        ESP_LOGE(TAG, "非法 GPIO 配置: TX=%d, RX=%d", cfg->tx_gpio_num, cfg->rx_gpio_num);
        return ESP_ERR_INVALID_ARG;
    }
    if (bus->is_initialized) {
        ESP_LOGW(TAG, "UART%d 已经初始化，跳过重复初始化", bus->uart_port);
        return ESP_OK;
    }

    memset(bus, 0, sizeof(sts_bus_hal_t));

    /* 1. 创建递归互斥锁：允许同一任务在高层组合操作（如解锁EEPROM->写ID->加锁）中安全重入 */
    SemaphoreHandle_t mutex = xSemaphoreCreateRecursiveMutex();
    if (mutex == NULL) {
        ESP_LOGE(TAG, "创建总线互斥锁失败 (内存不足)");
        return ESP_ERR_NO_MEM;
    }

    /* 2. 配置飞特 STS 系列标准串口参数: 8 数据位, 无奇偶校验, 1 停止位, 无硬件流控 */
    const uart_config_t uart_cfg = {
        .baud_rate  = (int)cfg->baud_rate,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    size_t rx_buf = (cfg->rx_buf_size >= STS_HAL_MIN_RX_BUF_SIZE) ? cfg->rx_buf_size : STS_HAL_MIN_RX_BUF_SIZE;
    size_t tx_buf = (cfg->tx_buf_size >= STS_HAL_MIN_TX_BUF_SIZE) ? cfg->tx_buf_size : 0;

    /* 3. 安装 ESP-IDF UART 驱动 */
    esp_err_t err = uart_driver_install((uart_port_t)cfg->uart_port, (int)rx_buf, (int)tx_buf, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install(UART%d) 失败: %s", cfg->uart_port, esp_err_to_name(err));
        vSemaphoreDelete(mutex);
        return err;
    }

    err = uart_param_config((uart_port_t)cfg->uart_port, &uart_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config(UART%d) 失败: %s", cfg->uart_port, esp_err_to_name(err));
        uart_driver_delete((uart_port_t)cfg->uart_port);
        vSemaphoreDelete(mutex);
        return err;
    }

    /* 4. 映射 TX/RX 到指定的 ESP32-S3 引脚 (GPIO 17 / GPIO 18) */
    err = uart_set_pin((uart_port_t)cfg->uart_port,
                       cfg->tx_gpio_num,
                       cfg->rx_gpio_num,
                       UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin(TX=%d, RX=%d) 失败: %s",
                 cfg->tx_gpio_num, cfg->rx_gpio_num, esp_err_to_name(err));
        uart_driver_delete((uart_port_t)cfg->uart_port);
        vSemaphoreDelete(mutex);
        return err;
    }

    sts_hal_configure_pin_pullup(cfg->rx_gpio_num);
    uart_flush_input((uart_port_t)cfg->uart_port);

    bus->uart_port           = cfg->uart_port;
    bus->tx_gpio_num         = cfg->tx_gpio_num;
    bus->rx_gpio_num         = cfg->rx_gpio_num;
    bus->baud_rate           = cfg->baud_rate;
    bus->turnaround_delay_us = cfg->turnaround_delay_us;
    bus->bus_mutex           = (void *)mutex;
    bus->is_initialized      = true;

    ESP_LOGI(TAG, "总线 HAL 初始化完成: UART%d | TX=GPIO%d, RX=GPIO%d | 波特率=%lu bps",
             bus->uart_port, bus->tx_gpio_num, bus->rx_gpio_num, (unsigned long)bus->baud_rate);
    return ESP_OK;
}

esp_err_t sts_hal_deinit(sts_bus_hal_t *bus)
{
    if (bus == NULL || !bus->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uart_driver_delete((uart_port_t)bus->uart_port);
    if (bus->bus_mutex != NULL) {
        vSemaphoreDelete((SemaphoreHandle_t)bus->bus_mutex);
        bus->bus_mutex = NULL;
    }
    bus->is_initialized = false;
    return ESP_OK;
}

esp_err_t sts_hal_lock(sts_bus_hal_t *bus, uint32_t timeout_ms)
{
    if (bus == NULL || !bus->is_initialized || bus->bus_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    TickType_t ticks = (timeout_ms == UINT32_MAX) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    if (ticks == 0 && timeout_ms > 0) {
        ticks = 1;
    }

    if (xSemaphoreTakeRecursive((SemaphoreHandle_t)bus->bus_mutex, ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t sts_hal_unlock(sts_bus_hal_t *bus)
{
    if (bus == NULL || !bus->is_initialized || bus->bus_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreGiveRecursive((SemaphoreHandle_t)bus->bus_mutex);
    return ESP_OK;
}

esp_err_t sts_hal_set_baudrate(sts_bus_hal_t *bus, uint32_t baud_rate)
{
    if (bus == NULL || !bus->is_initialized || baud_rate == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = sts_hal_lock(bus, 200);
    if (err != ESP_OK) {
        return err;
    }

    /* 等待当前正在发送的数据排空后再切换波特率分频器 */
    uart_wait_tx_done((uart_port_t)bus->uart_port, pdMS_TO_TICKS(50));
    err = uart_set_baudrate((uart_port_t)bus->uart_port, baud_rate);
    if (err == ESP_OK) {
        bus->baud_rate = baud_rate;
        uart_flush_input((uart_port_t)bus->uart_port);
        ESP_LOGI(TAG, "UART%d 波特率已更新为 %lu bps", bus->uart_port, (unsigned long)baud_rate);
    }

    sts_hal_unlock(bus);
    return err;
}

esp_err_t sts_hal_swap_pins(sts_bus_hal_t *bus)
{
    if (bus == NULL || !bus->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = sts_hal_lock(bus, 200);
    if (err != ESP_OK) {
        return err;
    }

    int new_tx = bus->rx_gpio_num;
    int new_rx = bus->tx_gpio_num;

    /* 先解除旧引脚映射的干扰并重新路由信号到交换后的 GPIO */
    err = uart_set_pin((uart_port_t)bus->uart_port,
                       new_tx,
                       new_rx,
                       UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE);
    if (err == ESP_OK) {
        bus->tx_gpio_num = new_tx;
        bus->rx_gpio_num = new_rx;
        sts_hal_configure_pin_pullup(new_rx);
        uart_flush_input((uart_port_t)bus->uart_port);
        ESP_LOGI(TAG, "UART%d 引脚已通过 GPIO 矩阵软件交换: 当前 TX=GPIO%d, RX=GPIO%d",
                 bus->uart_port, bus->tx_gpio_num, bus->rx_gpio_num);
    }

    sts_hal_unlock(bus);
    return err;
}

esp_err_t sts_hal_flush_rx(sts_bus_hal_t *bus)
{
    if (bus == NULL || !bus->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    return uart_flush_input((uart_port_t)bus->uart_port);
}

esp_err_t sts_hal_write_bytes(sts_bus_hal_t *bus,
                              const uint8_t *data,
                              size_t len,
                              uint32_t tx_done_timeout_ms)
{
    if (bus == NULL || !bus->is_initialized || data == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    int written = uart_write_bytes((uart_port_t)bus->uart_port, data, len);
    if (written < 0 || (size_t)written != len) {
        ESP_LOGE(TAG, "UART%d 写入不完整: 期望 %u, 实际 %d", bus->uart_port, (unsigned)len, written);
        return ESP_FAIL;
    }

    /* 阻塞等待硬件 TX FIFO 的最后一个停止位彻底发出引脚 */
    TickType_t wait_ticks = pdMS_TO_TICKS(tx_done_timeout_ms);
    if (wait_ticks == 0 && tx_done_timeout_ms > 0) {
        wait_ticks = 1;
    }
    esp_err_t err = uart_wait_tx_done((uart_port_t)bus->uart_port, wait_ticks);
    if (err != ESP_OK) {
        return err;
    }

    /* 若配置了半双工方向切换微秒保护时间，稍作等待 */
    if (bus->turnaround_delay_us > 0) {
        sts_hal_delay_us(bus->turnaround_delay_us);
    }
    return ESP_OK;
}

esp_err_t sts_hal_read_exact(sts_bus_hal_t *bus,
                             uint8_t *buf,
                             size_t expected_len,
                             size_t *out_read_len,
                             uint32_t timeout_ms)
{
    if (out_read_len != NULL) {
        *out_read_len = 0;
    }
    if (bus == NULL || !bus->is_initialized || buf == NULL || out_read_len == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (expected_len == 0) {
        return ESP_OK;
    }

    const int64_t deadline_us = esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL);
    size_t total_read = 0;

    while (total_read < expected_len) {
        int64_t remaining_us = deadline_us - esp_timer_get_time();
        if (remaining_us <= 0) {
            break;
        }

        /* 每次以小颗粒 Tick 等待（最大切片 2ms），确保字节到齐瞬间就能唤醒返回，提升高频控制帧率 */
        uint32_t slice_ms = (uint32_t)((remaining_us + 999LL) / 1000LL);
        if (slice_ms > 2) {
            slice_ms = 2;
        }
        TickType_t wait_ticks = pdMS_TO_TICKS(slice_ms);
        if (wait_ticks == 0) {
            wait_ticks = 1;
        }

        int got = uart_read_bytes((uart_port_t)bus->uart_port,
                                  buf + total_read,
                                  (uint32_t)(expected_len - total_read),
                                  wait_ticks);
        if (got > 0) {
            total_read += (size_t)got;
        }
    }

    *out_read_len = total_read;
    return (total_read == expected_len) ? ESP_OK : ESP_ERR_TIMEOUT;
}

esp_err_t sts_hal_read_stream(sts_bus_hal_t *bus,
                              uint8_t *buf,
                              size_t max_len,
                              size_t *out_read_len,
                              uint32_t total_timeout_ms,
                              uint32_t idle_gap_ms)
{
    if (out_read_len != NULL) {
        *out_read_len = 0;
    }
    if (bus == NULL || !bus->is_initialized || buf == NULL || out_read_len == NULL || max_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    const int64_t hard_deadline_us = esp_timer_get_time() + ((int64_t)total_timeout_ms * 1000LL);
    int64_t last_rx_time_us = 0;
    size_t total_read = 0;

    while (total_read < max_len) {
        int64_t now_us = esp_timer_get_time();
        if (now_us >= hard_deadline_us) {
            break;
        }
        /* 若已经收到过数据，且距离最后一个字节已超过帧间静默窗口 idle_gap_ms，说明本轮多机应答已结束 */
        if (total_read > 0 && idle_gap_ms > 0) {
            if ((now_us - last_rx_time_us) >= ((int64_t)idle_gap_ms * 1000LL)) {
                break;
            }
        }

        int got = uart_read_bytes((uart_port_t)bus->uart_port,
                                  buf + total_read,
                                  (uint32_t)(max_len - total_read),
                                  pdMS_TO_TICKS(1));
        if (got > 0) {
            total_read += (size_t)got;
            last_rx_time_us = esp_timer_get_time();
        }
    }

    *out_read_len = total_read;
    return (total_read > 0) ? ESP_OK : ESP_ERR_TIMEOUT;
}

uint64_t sts_hal_millis(void)
{
    return (uint64_t)(esp_timer_get_time() / 1000ULL);
}

void sts_hal_delay_ms(uint32_t ms)
{
    if (ms == 0) {
        return;
    }
    TickType_t ticks = pdMS_TO_TICKS(ms);
    vTaskDelay(ticks > 0 ? ticks : 1);
}

void sts_hal_delay_us(uint32_t us)
{
    if (us > 0) {
        esp_rom_delay_us(us);
    }
}
