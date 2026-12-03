/**
 * @file sts_bus_hal.h
 * @brief 飞特串行总线舵机 - 硬件抽象层 (HAL Layer)
 *
 * 【设计说明】
 * 本层负责隔离 ESP32-S3 具体的外设硬件操作（UART 控制器、GPIO 矩阵映射、高精度定时器与 FreeRTOS 互斥锁），
 * 为上层的 `sts_protocol`（协议与事务层）提供统一的字节流收发与总线互斥接口。
 *
 * 【针对当前硬件链路的特别适配】
 * - 连接拓扑: ESP32-S3 (GPIO17=TX, GPIO18=RX, GND) -> 微雪舵机控制板 (UART A档) -> 6颗 STS3215 (12V 串联)
 * - 支持运行时动态修改波特率 (`sts_hal_set_baudrate`)，例如在 115200 与 1000000 之间无缝切换探测。
 * - 利用 ESP32-S3 的 GPIO Matrix 特性，支持运行时软件一键交换 TX/RX 引脚 (`sts_hal_swap_pins`)，
 *   即使杜邦线 TX/RX 接反也无需手动拔插硬件。
 * - 内置 FreeRTOS 递归互斥锁，确保后台状态轮询任务与前台运动控制/命令行任务并发访问串口时绝对安全。
 */

#ifndef STS_BUS_HAL_H
#define STS_BUS_HAL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief UART 总线硬件初始化配置结构体
 */
typedef struct {
    int uart_port;                  /*!< ESP32-S3 UART 端口号，例如 UART_NUM_1 (避免占用调试口 UART_NUM_0) */
    int tx_gpio_num;                /*!< ESP32-S3 发送引脚号 (默认 GPIO 17) */
    int rx_gpio_num;                /*!< ESP32-S3 接收引脚号 (默认 GPIO 18) */
    uint32_t baud_rate;             /*!< 通信波特率，默认 115200 (亦支持 1000000 等速率) */
    size_t rx_buf_size;             /*!< UART 底层环形接收缓冲区字节数 (建议 >= 512，满足 6 轴 SyncRead 突发回包) */
    size_t tx_buf_size;             /*!< UART 底层环形发送缓冲区字节数 (建议 >= 256，0 表示阻塞直写 FIFO) */
    uint32_t turnaround_delay_us;   /*!< 半双工收发方向切换保护延时(微秒)，通常设 50~150us 防止尾比特截断 */
} sts_hal_config_t;

/**
 * @brief 总线硬件句柄结构体
 * @note 内部字段由 HAL 层维护，上层调用者将其视为上下文对象即可，支持多路 UART 扩展（如主从双臂）
 */
typedef struct {
    bool is_initialized;            /*!< 驱动是否已完成初始化标志 */
    int uart_port;                  /*!< 当前绑定的 UART 端口号 */
    int tx_gpio_num;                /*!< 当前生效的 TX GPIO 引脚号 */
    int rx_gpio_num;                /*!< 当前生效的 RX GPIO 引脚号 */
    uint32_t baud_rate;             /*!< 当前生效的波特率 */
    uint32_t turnaround_delay_us;   /*!< 发送完毕后的方向切换保护等待时间 (us) */
    void *bus_mutex;                /*!< 总线互斥锁句柄 (底层为 FreeRTOS SemaphoreHandle_t，用 void* 解耦头文件) */
    void *user_ctx;                 /*!< 预留给宿主机单元测试 (Host Mock) 或扩展钩子的私有上下文指针 */
} sts_bus_hal_t;

/**
 * @brief 初始化舵机串口总线硬件与互斥锁
 *
 * 完成动作：
 * 1. 创建递归互斥锁（允许同一线程嵌套加锁，如组合事务中包含多次单步读写）。
 * 2. 配置 UART 数据格式为飞特标准 8N1（8 数据位、无校验、1 停止位、禁用硬件流控）。
 * 3. 通过 GPIO 矩阵绑定 TX/RX 引脚并为 RX 引脚启用内部上拉，抑制单线空闲态毛刺。
 * 4. 安装 UART 驱动并清空收发 FIFO。
 *
 * @param[out] bus  待初始化的总线句柄指针
 * @param[in]  cfg  硬件配置参数指针
 * @return
 *  - ESP_OK: 初始化成功
 *  - ESP_ERR_INVALID_ARG: 参数为空或引脚非法
 *  - ESP_ERR_NO_MEM: 内存或互斥锁分配失败
 *  - 其他 esp_err_t: ESP-IDF UART 底层驱动返回的错误码
 */
esp_err_t sts_hal_init(sts_bus_hal_t *bus, const sts_hal_config_t *cfg);

/**
 * @brief 反初始化舵机串口总线并释放系统资源
 *
 * @param[inout] bus 总线句柄指针
 * @return
 *  - ESP_OK: 卸载成功
 *  - ESP_ERR_INVALID_STATE: 总线尚未初始化
 */
esp_err_t sts_hal_deinit(sts_bus_hal_t *bus);

/**
 * @brief 获取总线独占访问锁（线程安全保护）
 *
 * 在一次完整的“请求帧发送 -> 状态回包接收”事务期间必须持有该锁，
 * 防止另一个任务中途插入字节导致总线上两个数据包交织损坏。
 *
 * @param[in] bus         总线句柄指针
 * @param[in] timeout_ms  最大等待加锁超时时间（毫秒）
 * @return
 *  - ESP_OK: 成功获得总线锁
 *  - ESP_ERR_TIMEOUT: 等待锁超时
 *  - ESP_ERR_INVALID_STATE: 总线未初始化
 */
esp_err_t sts_hal_lock(sts_bus_hal_t *bus, uint32_t timeout_ms);

/**
 * @brief 释放总线独占访问锁
 *
 * @param[in] bus 总线句柄指针
 * @return
 *  - ESP_OK: 成功释放锁
 *  - ESP_ERR_INVALID_STATE: 总线未初始化
 */
esp_err_t sts_hal_unlock(sts_bus_hal_t *bus);

/**
 * @brief 运行时动态修改 ESP32-S3 UART 总线波特率
 *
 * 应用场景：
 * - 自动扫描探测舵机处于 115200 还是 1000000 波特率；
 * - 修改舵机波特率寄存器后，主控同步切换到新波特率继续通信。
 *
 * @param[inout] bus        总线句柄指针
 * @param[in]    baud_rate  新波特率（如 115200, 500000, 1000000）
 * @return
 *  - ESP_OK: 切换成功
 *  - 其他: 参数无效或底层设置失败
 */
esp_err_t sts_hal_set_baudrate(sts_bus_hal_t *bus, uint32_t baud_rate);

/**
 * @brief 运行时软件交换 TX 与 RX 引脚映射
 *
 * 微雪部分转接板的 TX/RX 丝印按上位机视角标注（要求 TX 接 TX、RX 接 RX），初学者极易接反。
 * ESP32-S3 所有通用 GPIO 均支持通过 GPIO 交换矩阵重映射 UART 信号，调用本函数即可在软件层面
 * 互换当前 `tx_gpio_num` 与 `rx_gpio_num`，免拆杜邦线快速排查通信故障。
 *
 * @param[inout] bus 总线句柄指针
 * @return
 *  - ESP_OK: 引脚互换成功
 *  - 其他: 底层重映射失败
 */
esp_err_t sts_hal_swap_pins(sts_bus_hal_t *bus);

/**
 * @brief 清空 UART 接收环形缓冲区与硬件 RX FIFO 中的残留字节
 *
 * 在每次下发新指令帧之前调用，确保上一次超时残留的字节或半双工回显不会污染本次解析。
 *
 * @param[in] bus 总线句柄指针
 * @return ESP_OK 或底层错误码
 */
esp_err_t sts_hal_flush_rx(sts_bus_hal_t *bus);

/**
 * @brief 向总线完整发送一帧字节流，并阻塞等待硬件移位寄存器发送完毕
 *
 * @param[in] bus                 总线句柄指针
 * @param[in] data                待发送数据缓冲区
 * @param[in] len                 待发送字节长度
 * @param[in] tx_done_timeout_ms  等待物理发送完成的超时时间（毫秒）
 * @return
 *  - ESP_OK: 全部字节已从 TX 引脚物理发出
 *  - ESP_ERR_TIMEOUT: 发送阻塞超时
 *  - ESP_FAIL: 写入字节数不完整
 */
esp_err_t sts_hal_write_bytes(sts_bus_hal_t *bus,
                              const uint8_t *data,
                              size_t len,
                              uint32_t tx_done_timeout_ms);

/**
 * @brief 定长/超时字节读取函数：尝试读取指定数量的字节，收满即刻返回
 *
 * 采用高精度微秒计时器 (`esp_timer_get_time`) 计算截止时间：
 * - 一旦累计读满 `expected_len` 字节，立即返回，绝不多等一个多余毫秒；
 * - 若到达 `timeout_ms` 仍未收满，则返回实际已收到的字节数供上层判断超时或部分帧。
 *
 * @param[in]  bus           总线句柄指针
 * @param[out] buf           接收数据存放缓冲区
 * @param[in]  expected_len  期望读取的字节数
 * @param[out] out_read_len  实际读取到的字节数（不可为 NULL）
 * @param[in]  timeout_ms    本次读取的总超时时间（毫秒）
 * @return
 *  - ESP_OK: 成功读满 `expected_len` 字节
 *  - ESP_ERR_TIMEOUT: 超时（此时 `*out_read_len < expected_len`）
 */
esp_err_t sts_hal_read_exact(sts_bus_hal_t *bus,
                             uint8_t *buf,
                             size_t expected_len,
                             size_t *out_read_len,
                             uint32_t timeout_ms);

/**
 * @brief 突发流式读取函数（专为多舵机 `SYNC_READ` 批量回包优化）
 *
 * 当主机广播一条 `SYNC_READ` 指令后，6 颗舵机会按列表顺序依次抢占总线回传各自的数据包。
 * 如果中间某颗舵机掉线未回包，单纯等待总长度会白白卡死到最大超时。
 * 本函数同时监控两个超时阈值：
 * 1. `total_timeout_ms`：等待首字节及整批数据的总上限；
 * 2. `idle_gap_ms`：一旦开始收到数据后，若连续 `idle_gap_ms` 毫秒无新字节到达，判定总线本轮回传已结束并提前返回。
 *
 * @param[in]  bus               总线句柄指针
 * @param[out] buf               接收缓冲区
 * @param[in]  max_len           缓冲区最大容量（若提前填满也立即返回）
 * @param[out] out_read_len      实际累计读取到的字节数
 * @param[in]  total_timeout_ms  整批读取最大总耗时（毫秒）
 * @param[in]  idle_gap_ms       收到首字节后的帧间静默截止时间（毫秒）
 * @return
 *  - ESP_OK: 至少读取到 1 个字节
 *  - ESP_ERR_TIMEOUT: 总超时内未收到任何字节 (`*out_read_len == 0`)
 */
esp_err_t sts_hal_read_stream(sts_bus_hal_t *bus,
                              uint8_t *buf,
                              size_t max_len,
                              size_t *out_read_len,
                              uint32_t total_timeout_ms,
                              uint32_t idle_gap_ms);

/**
 * @brief 获取系统单调递增毫秒时间戳（封装 esp_timer）
 *
 * @return 系统启动至今的毫秒数
 */
uint64_t sts_hal_millis(void);

/**
 * @brief 任务级毫秒延时（让出 CPU 给其他 FreeRTOS 任务）
 *
 * @param[in] ms 延时毫秒数
 */
void sts_hal_delay_ms(uint32_t ms);

/**
 * @brief 微秒级精确忙等待延时（仅用于极短的总线方向切换间隔，切勿传入大数值）
 *
 * @param[in] us 延时微秒数
 */
void sts_hal_delay_us(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif /* STS_BUS_HAL_H */
