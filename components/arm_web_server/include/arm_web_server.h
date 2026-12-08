/**
 * @file arm_web_server.h
 * @brief SO-101 六轴机械臂 Wi-Fi 网络管理 (STA + SoftAP 自动兜底) 与 WebSocket 3D 数字孪生实时通信服务
 *
 * 【核心职责】
 * 1. 非阻塞 Wi-Fi 联网：优先读取 NVS 中通过串口 `wifi set <ssid> <pass>` 动态保存的路由器配置（若无则回退使用
 *    编译期传入的默认 SSID/密码）；连接超时后自动启用 `SO101-Arm-AP` 热点 (`192.168.4.1`)，绝不阻塞串口 CLI 与安全守护启动。
 * 2. WebSocket 双向 JSON 总线 (`/ws`)：
 *    - 客户端接入时自动下发一次 `config` 帧（同步固件硬编码的 6 轴安全限位 `[min, max]` 与速度倍率）；
 *    - 后台独立任务以 10Hz (`100ms`) 零串口阻塞地调用 `arm_6dof_get_cached_state()` 广播 `state` 实时遥测帧；
 *    - 解析前端发来的 `set_joints`、`set_joint`、`grip`、`torque`、`set_speed`、`action` (`home`/`park`/`estop`/`freeze`/`clear_estop`) 与 `ping` 指令。
 * 3. 异步安全停靠线程：针对耗时较长的 `park` 动作，自动派发至独立工作任务执行，防止阻塞 `esp_http_server` 事件循环。
 */

#ifndef ARM_WEB_SERVER_H
#define ARM_WEB_SERVER_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "arm_6dof.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Wi-Fi 与 WebSocket 服务初始化配置结构体
 */
typedef struct {
    const char *default_sta_ssid;       /*!< 编译期默认路由器 Wi-Fi SSID（若 NVS 已保存动态配置则优先使用 NVS） */
    const char *default_sta_pass;       /*!< 编译期默认路由器 Wi-Fi 密码 */
    uint8_t     sta_max_retry;          /*!< STA 连接失败最大重试次数（超出后自动回退至 SoftAP 热点模式） */
    const char *ap_ssid;                /*!< SoftAP 兜底热点名称（例如 "SO101-Arm-AP"） */
    const char *ap_pass;                /*!< SoftAP 兜底热点密码（至少 8 位，例如 "12345678"；为空则为开放热点） */
    uint8_t     ap_channel;             /*!< SoftAP 信道 (1 ~ 13) */
    uint8_t     ap_max_conn;            /*!< SoftAP 最大允许接入客户端数 */
    uint16_t    http_port;              /*!< HTTP / WebSocket 服务监听端口（默认 80 -> ws://<IP>/ws） */
    uint32_t    ws_broadcast_period_ms; /*!< WebSocket 状态遥测广播周期 (ms，推荐 100ms = 10Hz) */
} arm_web_server_config_t;

/**
 * @brief 当前网络与 WebSocket 服务运行状态快照（供串口 `wifi` 命令查询打印）
 */
typedef struct {
    bool     is_running;                /*!< Web 服务是否已启动 */
    bool     sta_connected;             /*!< 是否已成功连接外部路由器 STA 并拿到 IP */
    bool     ap_active;                 /*!< SoftAP 热点当前是否处于激活状态 */
    char     active_ssid[33];           /*!< 当前连接的路由器 SSID 或自身开启的热点 SSID */
    char     ip_addr[16];               /*!< 当前生效的本机 IPv4 地址字符串 (如 "192.168.1.105" 或 "192.168.4.1") */
    uint16_t http_port;                 /*!< WebSocket 服务端口号 */
    uint32_t ws_client_count;           /*!< 当前在线的浏览器 3D 数字孪生 WebSocket 客户端数量 */
} arm_web_server_status_t;

/**
 * @brief 启动 Wi-Fi 网络管理与 WebSocket 3D 数字孪生服务器（全异步非阻塞启动）
 *
 * @param[in] arm  已初始化的六轴机械臂主控制器指针
 * @param[in] cfg  Wi-Fi 与 WebSocket 配置参数指针
 * @return ESP_OK 或初始化错误码
 */
esp_err_t arm_web_server_start(arm_6dof_t *arm, const arm_web_server_config_t *cfg);

/**
 * @brief 查询当前 Wi-Fi 模式、IP 地址与 WebSocket 在线客户端数
 *
 * @param[out] out_status  状态快照输出指针
 * @return ESP_OK 或 ESP_ERR_INVALID_ARG
 */
esp_err_t arm_web_server_get_status(arm_web_server_status_t *out_status);

/**
 * @brief 运行时动态修改路由器 Wi-Fi 账号密码，持久化存入 NVS 并立即异步重连 STA
 *
 * 适合在 `idf.py monitor` 终端直接通过 `wifi set <SSID> <PASSWORD>` 配网，免重新编译固件。
 *
 * @param[in] ssid      目标路由器 Wi-Fi 名称 (1 ~ 32 字节)
 * @param[in] password  目标路由器 Wi-Fi 密码 (开放网络可传 NULL 或 "")
 * @return ESP_OK 或错误码
 */
esp_err_t arm_web_server_set_sta_credentials(const char *ssid, const char *password);

/**
 * @brief 强制切换至 SoftAP 自建热点模式 (`192.168.4.1`)，适合无外部路由器环境直连调试
 */
esp_err_t arm_web_server_switch_to_ap(void);

/**
 * @brief 单条 2.4GHz Wi-Fi 扫描结果信息结构体（供串口 `wifi scan` 命令格式化输出）
 */
typedef struct {
    char    ssid[33];           /*!< 路由器 Wi-Fi 名称 */
    int8_t  rssi;               /*!< 信号接收强度 (dBm，例如 -45 极强，-85 较弱) */
    uint8_t channel;            /*!< 2.4GHz 信道号 (1 ~ 13) */
    char    auth_str[16];       /*!< 加密方式简述 (如 "WPA2-PSK" / "WPA2/WPA3" / "OPEN") */
} arm_wifi_scan_item_t;

/**
 * @brief 清除 NVS 中保存的动态 Wi-Fi 凭证
 */
esp_err_t arm_web_server_clear_saved_wifi(void);

/**
 * @brief 扫描周边可用的 2.4GHz Wi-Fi 热点列表（按信号强度从强到弱返回）
 *
 * @note 若当前处于纯 SoftAP 模式，会自动临时开启 AP+STA 共存接口完成扫描（不会踢掉当前连在热点上的设备）。
 *
 * @param[out] out_items    扫描结果输出数组
 * @param[in]  max_items    输出数组容量上限（推荐 16 ~ 24）
 * @param[out] out_count    实际扫描到的可用热点数量
 * @return ESP_OK 或扫描错误码
 */
esp_err_t arm_web_server_scan_ap_list(arm_wifi_scan_item_t *out_items,
                                      size_t max_items,
                                      size_t *out_count);

#ifdef __cplusplus
}
#endif

#endif /* ARM_WEB_SERVER_H */
