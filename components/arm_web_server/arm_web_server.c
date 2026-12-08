/**
 * @file arm_web_server.c
 * @brief SO-101 六轴机械臂 Wi-Fi (STA+SoftAP) 与 WebSocket 3D 数字孪生实时服务器实现 (ESP-IDF v6.1)
 */

#include "arm_web_server.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>

#include "cJSON.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "arm_web";

/* NVS Wi-Fi 凭证持久化命名空间与键名 */
#define ARM_WIFI_NVS_NS             "arm_wifi"
#define ARM_WIFI_KEY_SSID           "sta_ssid"
#define ARM_WIFI_KEY_PASS           "sta_pass"

/* 最大同时接入的 WebSocket 浏览器客户端数量 */
#define ARM_WS_MAX_CLIENTS          6U

/* WebSocket 单帧接收缓冲区上限 (字节) */
#define ARM_WS_MAX_RX_LEN           1024U

/**
 * @brief 内部全局 Web 服务运行上下文结构体
 */
typedef struct {
    bool                    initialized;
    arm_6dof_t             *arm;
    arm_web_server_config_t cfg;
    char                    sta_ssid[33];
    char                    sta_pass[65];
    char                    ap_ssid[33];
    char                    ap_pass[65];

    esp_netif_t            *sta_netif;
    esp_netif_t            *ap_netif;
    httpd_handle_t          httpd;

    SemaphoreHandle_t       lock;
    int                     ws_fds[ARM_WS_MAX_CLIENTS];

    bool                    sta_connected;
    bool                    ap_active;
    bool                    manual_ap_only;
    uint8_t                 sta_retry_cnt;
    char                    ip_str[16];

    volatile bool           park_job_busy;
    uint32_t                park_job_duration_ms;
} arm_web_ctx_t;

static arm_web_ctx_t s_web = {0};

/* ============================================================================
 * 1. WebSocket 客户端连接池管理辅助函数
 * ============================================================================ */

/**
 * @brief 将新接入的 WebSocket 客户端套接字加入活跃广播池
 */
static void ws_client_add(int fd)
{
    if (fd < 0 || s_web.lock == NULL) {
        return;
    }
    xSemaphoreTake(s_web.lock, portMAX_DELAY);
    for (size_t i = 0; i < ARM_WS_MAX_CLIENTS; ++i) {
        if (s_web.ws_fds[i] == fd) {
            xSemaphoreGive(s_web.lock);
            return;
        }
    }
    for (size_t i = 0; i < ARM_WS_MAX_CLIENTS; ++i) {
        if (s_web.ws_fds[i] < 0) {
            s_web.ws_fds[i] = fd;
            ESP_LOGI(TAG, "3D 数字孪生客户端已连接 (fd=%d)", fd);
            break;
        }
    }
    xSemaphoreGive(s_web.lock);
}

/**
 * @brief 从活跃广播池移除已断开的客户端套接字
 */
static void ws_client_remove(int fd)
{
    if (fd < 0 || s_web.lock == NULL) {
        return;
    }
    xSemaphoreTake(s_web.lock, portMAX_DELAY);
    for (size_t i = 0; i < ARM_WS_MAX_CLIENTS; ++i) {
        if (s_web.ws_fds[i] == fd) {
            s_web.ws_fds[i] = -1;
            ESP_LOGI(TAG, "3D 数字孪生客户端已断开 (fd=%d)", fd);
        }
    }
    xSemaphoreGive(s_web.lock);
}

/**
 * @brief 统计当前活跃的 WebSocket 客户端数量并拷贝 fd 快照
 */
static size_t ws_client_snapshot(int out_fds[ARM_WS_MAX_CLIENTS])
{
    size_t cnt = 0;
    if (s_web.lock == NULL) {
        return 0;
    }
    xSemaphoreTake(s_web.lock, portMAX_DELAY);
    for (size_t i = 0; i < ARM_WS_MAX_CLIENTS; ++i) {
        if (s_web.ws_fds[i] >= 0) {
            if (out_fds != NULL) {
                out_fds[cnt] = s_web.ws_fds[i];
            }
            cnt++;
        }
    }
    xSemaphoreGive(s_web.lock);
    return cnt;
}

/**
 * @brief 向指定 WebSocket 客户端异步发送一段 JSON 文本帧
 */
static esp_err_t ws_send_text_async(int fd, const char *json_str)
{
    if (s_web.httpd == NULL || fd < 0 || json_str == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (httpd_ws_get_fd_info(s_web.httpd, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
        ws_client_remove(fd);
        return ESP_ERR_INVALID_STATE;
    }

    httpd_ws_frame_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type    = HTTPD_WS_TYPE_TEXT;
    pkt.payload = (uint8_t *)json_str;
    pkt.len     = strlen(json_str);

    esp_err_t err = httpd_ws_send_frame_async(s_web.httpd, fd, &pkt);
    if (err != ESP_OK) {
        ws_client_remove(fd);
    }
    return err;
}

/* ============================================================================
 * 2. JSON 协议序列化（`config` 配置同步帧 & `state` 10Hz 实时遥测帧）
 * ============================================================================ */

/**
 * @brief 保留两位小数的紧凑浮点四舍五入辅助函数，减小 JSON 体积并提高可读性
 */
static double round_2dec(float v)
{
    return floor((double)v * 100.0 + 0.5) / 100.0;
}

/**
 * @brief 构建固件安全限位与关节配置 JSON 字符串 (`{"type":"config", ...}`)
 */
static char *build_config_json(arm_6dof_t *arm)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }

    cJSON_AddStringToObject(root, "type", "config");
    cJSON_AddNumberToObject(root, "speed_scale", arm->speed_scale_percent);

    cJSON *joints_arr = cJSON_AddArrayToObject(root, "joints");
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        const arm_joint_config_t *jc = &arm->joints_cfg[i];
        cJSON *jobj = cJSON_CreateObject();
        cJSON_AddNumberToObject(jobj, "id", jc->servo_id);
        cJSON_AddStringToObject(jobj, "name", jc->name ? jc->name : "Joint");
        cJSON_AddNumberToObject(jobj, "min", round_2dec(jc->min_angle_deg));
        cJSON_AddNumberToObject(jobj, "max", round_2dec(jc->max_angle_deg));
        cJSON_AddItemToArray(joints_arr, jobj);
    }

    cJSON *park_arr = cJSON_AddArrayToObject(root, "park_pose");
    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        cJSON_AddItemToArray(park_arr, cJSON_CreateNumber(round_2dec(arm->park_pose_deg[i])));
    }

    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return str;
}

/**
 * @brief 构建六轴实时遥测快照 JSON 字符串 (`{"type":"state", ...}`)
 *
 * 同时兼容精简协议 (`"angles": [...]`) 与增强数字孪生仪表盘字段 (`targets`, `currents_ma`, `loads_pct`, `temps_c`, `voltage_v`, `estop`, `torque`)。
 */
static char *build_state_json(const arm_state_snapshot_t *snap, uint16_t speed_scale)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }

    cJSON_AddStringToObject(root, "type", "state");
    cJSON_AddBoolToObject(root, "torque", snap->torque_enabled);
    cJSON_AddBoolToObject(root, "estop", snap->estop_latched);
    cJSON_AddNumberToObject(root, "online", snap->online_servo_count);
    cJSON_AddNumberToObject(root, "voltage_v", round_2dec(snap->avg_bus_voltage_mv / 1000.0f));
    cJSON_AddNumberToObject(root, "peak_temp_c", snap->peak_temperature_c);
    cJSON_AddNumberToObject(root, "stall_count", snap->stall_event_count);
    cJSON_AddNumberToObject(root, "speed_scale", speed_scale);

    cJSON *angles_arr   = cJSON_AddArrayToObject(root, "angles");
    cJSON *targets_arr  = cJSON_AddArrayToObject(root, "targets");
    cJSON *currents_arr = cJSON_AddArrayToObject(root, "currents_ma");
    cJSON *loads_arr    = cJSON_AddArrayToObject(root, "loads_pct");
    cJSON *temps_arr    = cJSON_AddArrayToObject(root, "temps_c");

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        const arm_joint_state_t *jst = &snap->joints[i];
        cJSON_AddItemToArray(angles_arr,   cJSON_CreateNumber(round_2dec(jst->current_angle_deg)));
        cJSON_AddItemToArray(targets_arr,  cJSON_CreateNumber(round_2dec(jst->target_angle_deg)));
        cJSON_AddItemToArray(currents_arr, cJSON_CreateNumber(jst->telemetry.current_ma));
        cJSON_AddItemToArray(loads_arr,    cJSON_CreateNumber(round_2dec(jst->telemetry.load_permille / 10.0f)));
        cJSON_AddItemToArray(temps_arr,    cJSON_CreateNumber(jst->telemetry.temperature_c));
    }

    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return str;
}

/* ============================================================================
 * 3. 异步安全停靠工作线程（避免 `park` 等待落座阻塞 HTTP/WebSocket 主循环）
 * ============================================================================ */

static void park_worker_task(void *arg)
{
    (void)arg;
    const uint32_t dur = s_web.park_job_duration_ms ? s_web.park_job_duration_ms : 1200U;
    arm_6dof_park_and_relax(s_web.arm, dur, true);
    s_web.park_job_busy = false;
    vTaskDelete(NULL);
}

static void trigger_async_park(uint32_t duration_ms)
{
    if (s_web.park_job_busy) {
        return;
    }
    s_web.park_job_busy        = true;
    s_web.park_job_duration_ms = duration_ms;
    if (xTaskCreate(park_worker_task, "arm_park_job", 4096U, NULL, 5U, NULL) != pdPASS) {
        s_web.park_job_busy = false;
    }
}

/* ============================================================================
 * 4. 前端上行 WebSocket JSON 控制指令分发器
 * ============================================================================ */

/**
 * @brief 解析并执行来自浏览器 3D 数字孪生前端的一条 JSON 控制消息
 */
static void handle_ws_command_json(int client_fd, const char *payload_str)
{
    cJSON *root = cJSON_Parse(payload_str);
    if (root == NULL) {
        return;
    }

    const cJSON *cmd_item = cJSON_GetObjectItemCaseSensitive(root, "cmd");
    if (!cJSON_IsString(cmd_item) || cmd_item->valuestring == NULL) {
        cJSON_Delete(root);
        return;
    }
    const char *cmd = cmd_item->valuestring;

    /* 1. 六轴同步角度控制: {"cmd":"set_joints", "angles":[j1..j6], "duration_ms":120, "speed":1000} */
    if (strcmp(cmd, "set_joints") == 0) {
        const cJSON *arr = cJSON_GetObjectItemCaseSensitive(root, "angles");
        if (cJSON_IsArray(arr) && cJSON_GetArraySize(arr) >= ARM_JOINT_COUNT) {
            float targets[ARM_JOINT_COUNT];
            for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
                const cJSON *v = cJSON_GetArrayItem(arr, (int)i);
                targets[i] = cJSON_IsNumber(v) ? (float)v->valuedouble : 0.0f;
            }

            uint32_t duration_ms = 120U; /* 默认 120ms，适合前端 40ms 节流滑块连续丝滑跟随 */
            const cJSON *dur_item = cJSON_GetObjectItemCaseSensitive(root, "duration_ms");
            const cJSON *spd_item = cJSON_GetObjectItemCaseSensitive(root, "speed");
            if (cJSON_IsNumber(dur_item) && dur_item->valuedouble >= 40.0) {
                duration_ms = (uint32_t)dur_item->valuedouble;
            } else if (cJSON_IsNumber(spd_item) && spd_item->valuedouble > 0.0) {
                /* 兼容简版协议 `"speed": 1000` (steps/s 映射到合理联动时间窗口 80~1500ms) */
                double spd = spd_item->valuedouble;
                uint32_t mapped = (uint32_t)(180000.0 / (spd < 100.0 ? 100.0 : spd));
                if (mapped < 80U)   mapped = 80U;
                if (mapped > 1500U) mapped = 1500U;
                duration_ms = mapped;
            }

            arm_6dof_move_joints_sync(s_web.arm, targets, duration_ms);
        }
    }
    /* 2. 单轴精细点动: {"cmd":"set_joint", "joint":1..6, "angle":30.0, "duration_ms":300} */
    else if (strcmp(cmd, "set_joint") == 0) {
        const cJSON *j_item = cJSON_GetObjectItemCaseSensitive(root, "joint");
        const cJSON *a_item = cJSON_GetObjectItemCaseSensitive(root, "angle");
        const cJSON *d_item = cJSON_GetObjectItemCaseSensitive(root, "duration_ms");
        if (cJSON_IsNumber(j_item) && cJSON_IsNumber(a_item)) {
            int j_num = j_item->valueint;
            uint32_t dur = (cJSON_IsNumber(d_item) && d_item->valuedouble >= 40.0)
                               ? (uint32_t)d_item->valuedouble
                               : 300U;
            if (j_num >= 1 && j_num <= (int)ARM_JOINT_COUNT) {
                arm_6dof_move_single_joint(s_web.arm,
                                           (arm_joint_index_t)(j_num - 1),
                                           (float)a_item->valuedouble,
                                           dur);
            }
        }
    }
    /* 3. 末端夹爪开度百分比与柔性力控: {"cmd":"grip", "percent":50, "torque":500, "duration_ms":280} */
    else if (strcmp(cmd, "grip") == 0) {
        const cJSON *p_item = cJSON_GetObjectItemCaseSensitive(root, "percent");
        const cJSON *t_item = cJSON_GetObjectItemCaseSensitive(root, "torque");
        const cJSON *d_item = cJSON_GetObjectItemCaseSensitive(root, "duration_ms");
        if (cJSON_IsNumber(p_item)) {
            uint16_t tq  = cJSON_IsNumber(t_item) ? (uint16_t)t_item->valueint : 0U;
            uint32_t dur = cJSON_IsNumber(d_item) ? (uint32_t)d_item->valueint : 280U;
            arm_6dof_set_gripper(s_web.arm, (float)p_item->valuedouble, tq, dur);
        }
    }
    /* 4. 全臂或单轴扭矩开关: {"cmd":"torque", "enable":true, "joint":1..6(可选)} */
    else if (strcmp(cmd, "torque") == 0) {
        const cJSON *en_item = cJSON_GetObjectItemCaseSensitive(root, "enable");
        const cJSON *j_item  = cJSON_GetObjectItemCaseSensitive(root, "joint");
        if (cJSON_IsBool(en_item)) {
            bool en = cJSON_IsTrue(en_item);
            if (cJSON_IsNumber(j_item) && j_item->valueint >= 1 && j_item->valueint <= 6) {
                arm_6dof_set_joint_torque(s_web.arm, (arm_joint_index_t)(j_item->valueint - 1), en);
            } else {
                arm_6dof_set_torque_all(s_web.arm, en);
            }
        }
    }
    /* 5. 全局速度倍率调整: {"cmd":"set_speed", "scale":100} */
    else if (strcmp(cmd, "set_speed") == 0) {
        const cJSON *sc_item = cJSON_GetObjectItemCaseSensitive(root, "scale");
        if (cJSON_IsNumber(sc_item)) {
            arm_6dof_set_speed_scale(s_web.arm, (uint16_t)sc_item->valueint);
        }
    }
    /* 6. 安全与快捷动作: {"cmd":"action", "name":"home"|"park"|"estop"|"freeze"|"clear_estop", "duration_ms":800} */
    else if (strcmp(cmd, "action") == 0) {
        const cJSON *name_item = cJSON_GetObjectItemCaseSensitive(root, "name");
        const cJSON *dur_item  = cJSON_GetObjectItemCaseSensitive(root, "duration_ms");
        uint32_t dur = (cJSON_IsNumber(dur_item) && dur_item->valuedouble >= 100.0)
                           ? (uint32_t)dur_item->valuedouble
                           : 0U;
        if (cJSON_IsString(name_item) && name_item->valuestring != NULL) {
            const char *act = name_item->valuestring;
            if (strcmp(act, "home") == 0) {
                arm_6dof_move_home(s_web.arm, dur ? dur : 700U);
            } else if (strcmp(act, "park") == 0) {
                trigger_async_park(dur ? dur : 1200U);
            } else if (strcmp(act, "estop") == 0) {
                arm_6dof_emergency_stop(s_web.arm);
            } else if (strcmp(act, "freeze") == 0) {
                arm_6dof_freeze_hold(s_web.arm, false);
            } else if (strcmp(act, "clear_estop") == 0) {
                arm_6dof_clear_estop(s_web.arm);
            }
        }
    }
    /* 7. 请求重新同步配置限位: {"cmd":"get_config"} */
    else if (strcmp(cmd, "get_config") == 0) {
        char *cfg_json = build_config_json(s_web.arm);
        if (cfg_json != NULL) {
            ws_send_text_async(client_fd, cfg_json);
            free(cfg_json);
        }
    }
    /* 8. RTT 网络延迟心跳测量: {"cmd":"ping", "ts":1733550000123} */
    else if (strcmp(cmd, "ping") == 0) {
        const cJSON *ts_item = cJSON_GetObjectItemCaseSensitive(root, "ts");
        double ts_val = cJSON_IsNumber(ts_item) ? ts_item->valuedouble : 0.0;
        char pong_buf[96];
        snprintf(pong_buf, sizeof(pong_buf), "{\"type\":\"pong\",\"ts\":%.0f}", ts_val);
        ws_send_text_async(client_fd, pong_buf);
    }

    cJSON_Delete(root);
}

/* ============================================================================
 * 5. HTTP 与 WebSocket 路由回调 + 10Hz 状态广播任务
 * ============================================================================ */

/**
 * @brief `/ws` WebSocket 端点处理函数：完成握手注册、首次 `config` 推送与双向帧收发
 */
static esp_err_t ws_uri_handler(httpd_req_t *req)
{
    int sockfd = httpd_req_to_sockfd(req);

    /* HTTP GET 阶段为 WebSocket 握手请求：登记客户端并立即下发一次安全限位配置帧 */
    if (req->method == HTTP_GET) {
        ws_client_add(sockfd);
        char *cfg_json = build_config_json(s_web.arm);
        if (cfg_json != NULL) {
            ws_send_text_async(sockfd, cfg_json);
            free(cfg_json);
        }
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt;
    memset(&ws_pkt, 0, sizeof(ws_pkt));
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;

    /* 先探测本帧负载字节长度 */
    esp_err_t err = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (err != ESP_OK) {
        return err;
    }

    if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
        ws_client_remove(sockfd);
        return ESP_OK;
    }

    if (ws_pkt.len == 0 || ws_pkt.len >= ARM_WS_MAX_RX_LEN) {
        return ESP_OK;
    }

    uint8_t *buf = (uint8_t *)malloc(ws_pkt.len + 1U);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ws_pkt.payload = buf;
    err = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
    if (err == ESP_OK && ws_pkt.type == HTTPD_WS_TYPE_TEXT) {
        buf[ws_pkt.len] = '\0';
        ws_client_add(sockfd);
        handle_ws_command_json(sockfd, (const char *)buf);
    }

    free(buf);
    return err;
}

/**
 * @brief `GET /status` 跨域 HTTP JSON 健康检查接口（方便浏览器输入 IP 直接确认连通性）
 */
static esp_err_t http_status_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    arm_state_snapshot_t snap;
    arm_6dof_get_cached_state(s_web.arm, &snap);

    char *json = build_state_json(&snap, s_web.arm->speed_scale_percent);
    if (json == NULL) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    httpd_resp_sendstr(req, json);
    free(json);
    return ESP_OK;
}

/**
 * @brief Socket 断开清理钩子：确保客户端关闭标签页时立即释放广播槽位
 */
static void httpd_close_fd_hook(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    ws_client_remove(sockfd);
    close(sockfd);
}

/**
 * @brief 启动 HTTP + WebSocket 服务器实例
 */
static esp_err_t start_httpd_instance(void)
{
    if (s_web.httpd != NULL) {
        return ESP_OK;
    }

    httpd_config_t config   = HTTPD_DEFAULT_CONFIG();
    config.server_port      = s_web.cfg.http_port ? s_web.cfg.http_port : 80U;
    config.max_open_sockets = 7;
    config.lru_purge_enable = true;
    config.close_fn         = httpd_close_fd_hook;
    config.stack_size       = 6144U;

    esp_err_t err = httpd_start(&s_web.httpd, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "启动 HTTP/WebSocket 服务器失败: %s", esp_err_to_name(err));
        return err;
    }

    const httpd_uri_t ws_uri = {
        .uri          = "/ws",
        .method       = HTTP_GET,
        .handler      = ws_uri_handler,
        .user_ctx     = NULL,
        .is_websocket = true,
    };
    const httpd_uri_t status_uri = {
        .uri      = "/status",
        .method   = HTTP_GET,
        .handler  = http_status_handler,
        .user_ctx = NULL,
    };

    httpd_register_uri_handler(s_web.httpd, &ws_uri);
    httpd_register_uri_handler(s_web.httpd, &status_uri);
    return ESP_OK;
}

/**
 * @brief 10Hz 后台状态广播 FreeRTOS 任务（仅在有客户端在线时序列化并发送，空闲时零 CPU 消耗）
 */
static void ws_broadcast_task_entry(void *arg)
{
    (void)arg;
    const uint32_t period_ms = (s_web.cfg.ws_broadcast_period_ms >= 30U)
                                   ? s_web.cfg.ws_broadcast_period_ms
                                   : 100U;

    while (1) {
        int active_fds[ARM_WS_MAX_CLIENTS];
        size_t client_cnt = ws_client_snapshot(active_fds);

        if (client_cnt > 0 && s_web.arm != NULL) {
            arm_state_snapshot_t snap;
            if (arm_6dof_get_cached_state(s_web.arm, &snap) == ESP_OK) {
                char *json = build_state_json(&snap, s_web.arm->speed_scale_percent);
                if (json != NULL) {
                    for (size_t i = 0; i < client_cnt; ++i) {
                        ws_send_text_async(active_fds[i], json);
                    }
                    free(json);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(period_ms));
    }
}

/* ============================================================================
 * 6. Wi-Fi NVS 动态凭证加载与 STA / SoftAP 自动回退状态机
 * ============================================================================ */

static void load_wifi_credentials_from_nvs(void)
{
    nvs_handle_t h = 0;
    if (nvs_open(ARM_WIFI_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }

    char ssid[33] = {0};
    char pass[65] = {0};
    size_t ssid_len = sizeof(ssid);
    size_t pass_len = sizeof(pass);

    if (nvs_get_str(h, ARM_WIFI_KEY_SSID, ssid, &ssid_len) == ESP_OK && strlen(ssid) > 0) {
        strncpy(s_web.sta_ssid, ssid, sizeof(s_web.sta_ssid) - 1U);
        if (nvs_get_str(h, ARM_WIFI_KEY_PASS, pass, &pass_len) == ESP_OK) {
            strncpy(s_web.sta_pass, pass, sizeof(s_web.sta_pass) - 1U);
        } else {
            s_web.sta_pass[0] = '\0';
        }
        ESP_LOGI(TAG, "已从 NVS 加载保存的路由器 Wi-Fi 配置: SSID=\"%s\"", s_web.sta_ssid);
    }
    nvs_close(h);
}

static void print_ws_ready_banner(const char *mode_label, const char *ssid)
{
    const uint16_t port = s_web.cfg.http_port ? s_web.cfg.http_port : 80U;
    if (port == 80U) {
        ESP_LOGI(TAG, "===============================================================");
        ESP_LOGI(TAG, " [3D 数字孪生已就绪] 模式: %s | Wi-Fi: %s", mode_label, ssid);
        ESP_LOGI(TAG, " 网页端连接地址 -> ws://%s/ws", s_web.ip_str);
        ESP_LOGI(TAG, "===============================================================");
    } else {
        ESP_LOGI(TAG, "===============================================================");
        ESP_LOGI(TAG, " [3D 数字孪生已就绪] 模式: %s | Wi-Fi: %s", mode_label, ssid);
        ESP_LOGI(TAG, " 网页端连接地址 -> ws://%s:%u/ws", s_web.ip_str, port);
        ESP_LOGI(TAG, "===============================================================");
    }
}

/**
 * @brief 启动 SoftAP 自建热点兜底模式 (`192.168.4.1`)
 */
static esp_err_t start_softap_fallback(void)
{
    wifi_config_t ap_cfg;
    memset(&ap_cfg, 0, sizeof(ap_cfg));

    strncpy((char *)ap_cfg.ap.ssid, s_web.ap_ssid, sizeof(ap_cfg.ap.ssid) - 1U);
    ap_cfg.ap.ssid_len       = (uint8_t)strlen(s_web.ap_ssid);
    ap_cfg.ap.channel        = s_web.cfg.ap_channel ? s_web.cfg.ap_channel : 1U;
    ap_cfg.ap.max_connection = s_web.cfg.ap_max_conn ? s_web.cfg.ap_max_conn : 4U;

    if (strlen(s_web.ap_pass) >= 8U) {
        strncpy((char *)ap_cfg.ap.password, s_web.ap_pass, sizeof(ap_cfg.ap.password) - 1U);
        ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    } else {
        ap_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }

    esp_wifi_stop();
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    esp_err_t err = esp_wifi_start();
    if (err == ESP_OK) {
        /* 关闭 Wi-Fi 省电休眠，确保 WebSocket 实时控制毫秒级低延迟不丢包 */
        esp_wifi_set_ps(WIFI_PS_NONE);

        esp_netif_ip_info_t ip_info;
        if (s_web.ap_netif != NULL && esp_netif_get_ip_info(s_web.ap_netif, &ip_info) == ESP_OK) {
            snprintf(s_web.ip_str, sizeof(s_web.ip_str), IPSTR, IP2STR(&ip_info.ip));
        } else {
            strncpy(s_web.ip_str, "192.168.4.1", sizeof(s_web.ip_str) - 1U);
        }
        s_web.sta_connected = false;
        s_web.ap_active     = true;
        print_ws_ready_banner("SoftAP 热点直连", s_web.ap_ssid);
    }
    return err;
}

/**
 * @brief 发起路由器 STA 异步连接
 */
static esp_err_t start_sta_connection(void)
{
    wifi_config_t sta_cfg;
    memset(&sta_cfg, 0, sizeof(sta_cfg));
    strncpy((char *)sta_cfg.sta.ssid, s_web.sta_ssid, sizeof(sta_cfg.sta.ssid) - 1U);
    strncpy((char *)sta_cfg.sta.password, s_web.sta_pass, sizeof(sta_cfg.sta.password) - 1U);
    sta_cfg.sta.threshold.authmode = (strlen(s_web.sta_pass) > 0) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

    s_web.manual_ap_only = false;
    s_web.sta_retry_cnt  = 0;
    s_web.ap_active      = false;
    s_web.sta_connected  = false;

    esp_wifi_stop();
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    esp_err_t err = esp_wifi_start();
    if (err == ESP_OK) {
        esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "正在异步连接路由器 Wi-Fi \"%s\" (不影响串口终端立即使用)...", s_web.sta_ssid);
    }
    return err;
}

/**
 * @brief ESP-IDF Wi-Fi 与 IP 事件异步回调（自动重连 & 超时回退 SoftAP）
 */
static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        if (!s_web.manual_ap_only) {
            esp_wifi_connect();
        }
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        s_web.sta_connected = false;
        if (s_web.manual_ap_only) {
            return;
        }
        const uint8_t max_retry = s_web.cfg.sta_max_retry ? s_web.cfg.sta_max_retry : 6U;
        if (s_web.sta_retry_cnt < max_retry) {
            s_web.sta_retry_cnt++;
            ESP_LOGW(TAG, "Wi-Fi STA 连接未就绪，正在重试 (%u/%u)...", s_web.sta_retry_cnt, max_retry);
            esp_wifi_connect();
        } else {
            ESP_LOGW(TAG, "无法连接路由器 \"%s\"，自动回退开启 SoftAP 热点 \"%s\"!",
                     s_web.sta_ssid, s_web.ap_ssid);
            start_softap_fallback();
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event = (const ip_event_got_ip_t *)event_data;
        snprintf(s_web.ip_str, sizeof(s_web.ip_str), IPSTR, IP2STR(&event->ip_info.ip));
        s_web.sta_retry_cnt = 0;
        s_web.sta_connected = true;
        s_web.ap_active     = false;
        print_ws_ready_banner("路由器 STA 局域网", s_web.sta_ssid);
    }
}

/* ============================================================================
 * 7. 公开生命周期与动态配网 API 实现
 * ============================================================================ */

esp_err_t arm_web_server_start(arm_6dof_t *arm, const arm_web_server_config_t *cfg)
{
    if (arm == NULL || cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_web.initialized) {
        return ESP_OK;
    }

    memset(&s_web, 0, sizeof(s_web));
    s_web.arm  = arm;
    s_web.cfg  = *cfg;
    s_web.lock = xSemaphoreCreateMutex();
    if (s_web.lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    for (size_t i = 0; i < ARM_WS_MAX_CLIENTS; ++i) {
        s_web.ws_fds[i] = -1;
    }

    if (cfg->default_sta_ssid != NULL) {
        strncpy(s_web.sta_ssid, cfg->default_sta_ssid, sizeof(s_web.sta_ssid) - 1U);
    }
    if (cfg->default_sta_pass != NULL) {
        strncpy(s_web.sta_pass, cfg->default_sta_pass, sizeof(s_web.sta_pass) - 1U);
    }
    strncpy(s_web.ap_ssid,
            (cfg->ap_ssid && strlen(cfg->ap_ssid) > 0) ? cfg->ap_ssid : "SO101-Arm-AP",
            sizeof(s_web.ap_ssid) - 1U);
    strncpy(s_web.ap_pass,
            (cfg->ap_pass) ? cfg->ap_pass : "12345678",
            sizeof(s_web.ap_pass) - 1U);
    strncpy(s_web.ip_str, "0.0.0.0", sizeof(s_web.ip_str) - 1U);

    /* 优先读取 NVS 中通过 `wifi set` 动态保存的路由器配置 */
    load_wifi_credentials_from_nvs();

    /* 初始化底层 TCP/IP 协议栈与事件循环 (允许已被其他模块初始化过) */
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    s_web.sta_netif = esp_netif_create_default_wifi_sta();
    s_web.ap_netif  = esp_netif_create_default_wifi_ap();

    wifi_init_config_t wifi_init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_init_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        NULL));

    /* 若已配置路由器 SSID 则异步连路由器，否则直接秒开 SoftAP 热点 */
    if (strlen(s_web.sta_ssid) > 0) {
        start_sta_connection();
    } else {
        ESP_LOGI(TAG, "未配置外部路由器 SSID，直接启用 SoftAP 热点 \"%s\" (可在串口用 `wifi set <SSID> <密码>` 配网)",
                 s_web.ap_ssid);
        start_softap_fallback();
    }

    /* 启动 HTTP + WebSocket 服务及 10Hz 遥测推送任务 */
    err = start_httpd_instance();
    if (err != ESP_OK) {
        return err;
    }

    xTaskCreate(ws_broadcast_task_entry, "arm_ws_bcast", 4096U, NULL, 4U, NULL);
    s_web.initialized = true;
    return ESP_OK;
}

esp_err_t arm_web_server_get_status(arm_web_server_status_t *out_status)
{
    if (out_status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(out_status, 0, sizeof(*out_status));
    out_status->is_running      = s_web.initialized;
    out_status->sta_connected   = s_web.sta_connected;
    out_status->ap_active       = s_web.ap_active;
    out_status->http_port       = s_web.cfg.http_port ? s_web.cfg.http_port : 80U;
    out_status->ws_client_count = (uint32_t)ws_client_snapshot(NULL);

    strncpy(out_status->ip_addr, s_web.ip_str, sizeof(out_status->ip_addr) - 1U);
    if (s_web.sta_connected) {
        strncpy(out_status->active_ssid, s_web.sta_ssid, sizeof(out_status->active_ssid) - 1U);
    } else if (s_web.ap_active) {
        strncpy(out_status->active_ssid, s_web.ap_ssid, sizeof(out_status->active_ssid) - 1U);
    } else {
        strncpy(out_status->active_ssid, s_web.sta_ssid, sizeof(out_status->active_ssid) - 1U);
    }
    return ESP_OK;
}

esp_err_t arm_web_server_set_sta_credentials(const char *ssid, const char *password)
{
    if (!s_web.initialized || ssid == NULL || strlen(ssid) == 0 || strlen(ssid) > 32U) {
        return ESP_ERR_INVALID_ARG;
    }
    const char *pass_safe = (password != NULL) ? password : "";
    if (strlen(pass_safe) > 64U) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t h = 0;
    esp_err_t err = nvs_open(ARM_WIFI_NVS_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        nvs_set_str(h, ARM_WIFI_KEY_SSID, ssid);
        nvs_set_str(h, ARM_WIFI_KEY_PASS, pass_safe);
        nvs_commit(h);
        nvs_close(h);
    }

    memset(s_web.sta_ssid, 0, sizeof(s_web.sta_ssid));
    memset(s_web.sta_pass, 0, sizeof(s_web.sta_pass));
    strncpy(s_web.sta_ssid, ssid, sizeof(s_web.sta_ssid) - 1U);
    strncpy(s_web.sta_pass, pass_safe, sizeof(s_web.sta_pass) - 1U);

    return start_sta_connection();
}

esp_err_t arm_web_server_switch_to_ap(void)
{
    if (!s_web.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    s_web.manual_ap_only = true;
    return start_softap_fallback();
}

esp_err_t arm_web_server_clear_saved_wifi(void)
{
    nvs_handle_t h = 0;
    esp_err_t err = nvs_open(ARM_WIFI_NVS_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
    return err;
}
