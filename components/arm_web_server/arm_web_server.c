/**
 * @file arm_web_server.c
 * @brief SO-101 六轴机械臂 Wi-Fi (STA+SoftAP) 与 WebSocket 3D 数字孪生实时服务器实现 (ESP-IDF v6.1 零外部组件依赖版)
 *
 * 【ESP-IDF v6.1 兼容设计】
 * ESP-IDF v6.0/v6.1 已将旧版 `json` (cJSON) 移出内置组件库。为确保工程 100% 离线零外部依赖直接编译且杜绝高频
 * `malloc/free` 堆碎片，本模块内置了紧凑安全的纯 C11 JSON 字段解析器与固定栈缓冲区 JSON 序列化器。
 */

#include "arm_web_server.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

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

/* WebSocket 单帧接收/发送缓冲区上限 (字节) */
#define ARM_WS_MAX_RX_LEN           1024U
#define ARM_WS_TX_BUF_LEN           1024U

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
    volatile bool           scan_in_progress;
    uint8_t                 sta_retry_cnt;
    char                    ip_str[16];

    volatile bool           park_job_busy;
    uint32_t                park_job_duration_ms;
} arm_web_ctx_t;

static arm_web_ctx_t s_web = {0};

/* ============================================================================
 * 1. 纯 C11 轻量安全 JSON 字段提取器（零堆分配、兼容任意空格换行顺序）
 * ============================================================================ */

/**
 * @brief 在扁平 JSON 对象文本中定位 `"key" :` 后的值起始指针
 */
static const char *json_locate_value(const char *json, const char *key)
{
    if (json == NULL || key == NULL) {
        return NULL;
    }
    char pattern[48];
    int pat_len = snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    if (pat_len <= 0 || (size_t)pat_len >= sizeof(pattern)) {
        return NULL;
    }

    const char *p = json;
    while ((p = strstr(p, pattern)) != NULL) {
        const char *after = p + pat_len;
        while (*after != '\0' && isspace((unsigned char)*after)) {
            after++;
        }
        if (*after == ':') {
            after++;
            while (*after != '\0' && isspace((unsigned char)*after)) {
                after++;
            }
            return after;
        }
        p += pat_len;
    }
    return NULL;
}

/**
 * @brief 提取 JSON 字符串字段，如 `"cmd": "set_joints"` -> `"set_joints"`
 */
static bool json_extract_string(const char *json, const char *key, char *out_buf, size_t out_size)
{
    if (out_buf == NULL || out_size == 0) {
        return false;
    }
    const char *v = json_locate_value(json, key);
    if (v == NULL || *v != '"') {
        return false;
    }
    v++; /* 跳过左引号 */
    size_t idx = 0;
    while (*v != '\0' && *v != '"' && idx + 1U < out_size) {
        if (*v == '\\' && *(v + 1) != '\0') {
            v++;
        }
        out_buf[idx++] = *v++;
    }
    out_buf[idx] = '\0';
    return (*v == '"');
}

/**
 * @brief 提取 JSON 数值字段（支持整数、负数、小数）
 */
static bool json_extract_double(const char *json, const char *key, double *out_val)
{
    const char *v = json_locate_value(json, key);
    if (v == NULL) {
        return false;
    }
    char *endptr = NULL;
    double parsed = strtod(v, &endptr);
    if (endptr == v || !isfinite(parsed)) {
        return false;
    }
    if (out_val != NULL) {
        *out_val = parsed;
    }
    return true;
}

/**
 * @brief 提取 JSON 布尔字段（兼容 `true`/`false` 或 `1`/`0`）
 */
static bool json_extract_bool(const char *json, const char *key, bool *out_val)
{
    const char *v = json_locate_value(json, key);
    if (v == NULL || out_val == NULL) {
        return false;
    }
    if (strncmp(v, "true", 4) == 0 || *v == '1') {
        *out_val = true;
        return true;
    }
    if (strncmp(v, "false", 5) == 0 || *v == '0') {
        *out_val = false;
        return true;
    }
    return false;
}

/**
 * @brief 提取 JSON 浮点数组字段，如 `"angles": [0, 60.5, -70, -10, 0, 20]`
 */
static size_t json_extract_float_array(const char *json, const char *key, float *out_arr, size_t max_items)
{
    const char *v = json_locate_value(json, key);
    if (v == NULL || *v != '[' || out_arr == NULL || max_items == 0) {
        return 0;
    }
    v++; /* 跳过 '[' */
    size_t count = 0;
    while (*v != '\0' && *v != ']' && count < max_items) {
        while (*v != '\0' && (isspace((unsigned char)*v) || *v == ',')) {
            v++;
        }
        if (*v == ']' || *v == '\0') {
            break;
        }
        char *endptr = NULL;
        float val = strtof(v, &endptr);
        if (endptr == v) {
            break;
        }
        out_arr[count++] = isfinite(val) ? val : 0.0f;
        v = endptr;
    }
    return count;
}

/* ============================================================================
 * 2. WebSocket 客户端连接池管理辅助函数
 * ============================================================================ */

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
 * 3. 零堆分配 JSON 协议序列化（`config` 配置同步帧 & `state` 10Hz 实时遥测帧）
 * ============================================================================ */

/**
 * @brief 构建固件安全限位与关节配置 JSON 字符串 (`{"type":"config", ...}`)
 */
static int format_config_json(const arm_6dof_t *arm, char *buf, size_t buf_size)
{
    int pos = snprintf(buf, buf_size, "{\"type\":\"config\",\"speed_scale\":%u,\"joints\":[",
                       arm->speed_scale_percent);
    if (pos < 0 || (size_t)pos >= buf_size) {
        return -1;
    }

    for (size_t i = 0; i < ARM_JOINT_COUNT; ++i) {
        const arm_joint_config_t *jc = &arm->joints_cfg[i];
        int n = snprintf(buf + pos, buf_size - (size_t)pos,
                         "%s{\"id\":%u,\"name\":\"%s\",\"min\":%.1f,\"max\":%.1f}",
                         (i > 0) ? "," : "",
                         jc->servo_id,
                         (jc->name[0] != '\0') ? jc->name : "Joint",
                         jc->min_angle_deg,
                         jc->max_angle_deg);
        if (n < 0 || (size_t)(pos + n) >= buf_size) {
            return -1;
        }
        pos += n;
    }

    int tail = snprintf(buf + pos, buf_size - (size_t)pos,
                        "],\"park_pose\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}",
                        arm->park_pose_deg[0], arm->park_pose_deg[1], arm->park_pose_deg[2],
                        arm->park_pose_deg[3], arm->park_pose_deg[4], arm->park_pose_deg[5]);
    if (tail < 0 || (size_t)(pos + tail) >= buf_size) {
        return -1;
    }
    return pos + tail;
}

/**
 * @brief 构建六轴实时遥测快照 JSON 字符串 (`{"type":"state", ...}`)
 */
static int format_state_json(const arm_state_snapshot_t *s, uint16_t speed_scale, char *buf, size_t buf_size)
{
    const arm_joint_state_t *j = s->joints;
    int n = snprintf(
        buf,
        buf_size,
        "{\"type\":\"state\","
        "\"torque\":%s,"
        "\"estop\":%s,"
        "\"online\":%u,"
        "\"voltage_v\":%.2f,"
        "\"peak_temp_c\":%u,"
        "\"stall_count\":%lu,"
        "\"speed_scale\":%u,"
        "\"angles\":[%.2f,%.2f,%.2f,%.2f,%.2f,%.2f],"
        "\"targets\":[%.2f,%.2f,%.2f,%.2f,%.2f,%.2f],"
        "\"currents_ma\":[%ld,%ld,%ld,%ld,%ld,%ld],"
        "\"loads_pct\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],"
        "\"temps_c\":[%u,%u,%u,%u,%u,%u]}",
        s->torque_enabled ? "true" : "false",
        s->estop_latched ? "true" : "false",
        s->online_servo_count,
        s->avg_bus_voltage_mv / 1000.0f,
        s->peak_temperature_c,
        (unsigned long)s->stall_event_count,
        speed_scale,
        j[0].current_angle_deg, j[1].current_angle_deg, j[2].current_angle_deg,
        j[3].current_angle_deg, j[4].current_angle_deg, j[5].current_angle_deg,
        j[0].target_angle_deg,  j[1].target_angle_deg,  j[2].target_angle_deg,
        j[3].target_angle_deg,  j[4].target_angle_deg,  j[5].target_angle_deg,
        (long)j[0].telemetry.current_ma, (long)j[1].telemetry.current_ma, (long)j[2].telemetry.current_ma,
        (long)j[3].telemetry.current_ma, (long)j[4].telemetry.current_ma, (long)j[5].telemetry.current_ma,
        j[0].telemetry.load_permille / 10.0f, j[1].telemetry.load_permille / 10.0f, j[2].telemetry.load_permille / 10.0f,
        j[3].telemetry.load_permille / 10.0f, j[4].telemetry.load_permille / 10.0f, j[5].telemetry.load_permille / 10.0f,
        j[0].telemetry.temperature_c, j[1].telemetry.temperature_c, j[2].telemetry.temperature_c,
        j[3].telemetry.temperature_c, j[4].telemetry.temperature_c, j[5].telemetry.temperature_c);

    if (n < 0 || (size_t)n >= buf_size) {
        return -1;
    }
    return n;
}

/* ============================================================================
 * 4. 异步安全停靠工作线程（避免 `park` 等待落座阻塞 HTTP/WebSocket 主循环）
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
 * 5. 前端上行 WebSocket JSON 控制指令分发器
 * ============================================================================ */

static void handle_ws_command_json(int client_fd, const char *payload_str)
{
    char cmd[32] = {0};
    if (!json_extract_string(payload_str, "cmd", cmd, sizeof(cmd))) {
        return;
    }

    /* 1. 六轴同步角度控制: {"cmd":"set_joints", "angles":[j1..j6], "duration_ms":120, "speed":1000} */
    if (strcmp(cmd, "set_joints") == 0) {
        float targets[ARM_JOINT_COUNT] = {0};
        if (json_extract_float_array(payload_str, "angles", targets, ARM_JOINT_COUNT) == ARM_JOINT_COUNT) {
            uint32_t duration_ms = 120U;
            double dur_val = 0.0;
            double spd_val = 0.0;
            if (json_extract_double(payload_str, "duration_ms", &dur_val) && dur_val >= 40.0) {
                duration_ms = (uint32_t)dur_val;
            } else if (json_extract_double(payload_str, "speed", &spd_val) && spd_val > 0.0) {
                uint32_t mapped = (uint32_t)(180000.0 / (spd_val < 100.0 ? 100.0 : spd_val));
                if (mapped < 80U)   mapped = 80U;
                if (mapped > 1500U) mapped = 1500U;
                duration_ms = mapped;
            }
            arm_6dof_move_joints_sync(s_web.arm, targets, duration_ms);
        }
    }
    /* 2. 单轴精细点动: {"cmd":"set_joint", "joint":1..6, "angle":30.0, "duration_ms":300} */
    else if (strcmp(cmd, "set_joint") == 0) {
        double j_val = 0.0, a_val = 0.0, d_val = 300.0;
        if (json_extract_double(payload_str, "joint", &j_val) &&
            json_extract_double(payload_str, "angle", &a_val)) {
            int j_num = (int)j_val;
            json_extract_double(payload_str, "duration_ms", &d_val);
            uint32_t dur = (d_val >= 40.0) ? (uint32_t)d_val : 300U;
            if (j_num >= 1 && j_num <= (int)ARM_JOINT_COUNT) {
                arm_6dof_move_single_joint(s_web.arm,
                                           (arm_joint_index_t)(j_num - 1),
                                           (float)a_val,
                                           dur);
            }
        }
    }
    /* 3. 末端夹爪开度百分比与柔性力控: {"cmd":"grip", "percent":50, "torque":500, "duration_ms":280} */
    else if (strcmp(cmd, "grip") == 0) {
        double pct_val = 0.0, tq_val = 0.0, dur_val = 280.0;
        if (json_extract_double(payload_str, "percent", &pct_val)) {
            json_extract_double(payload_str, "torque", &tq_val);
            json_extract_double(payload_str, "duration_ms", &dur_val);
            arm_6dof_set_gripper(s_web.arm,
                                 (float)pct_val,
                                 (tq_val > 0.0) ? (uint16_t)tq_val : 0U,
                                 (dur_val >= 40.0) ? (uint32_t)dur_val : 280U);
        }
    }
    /* 4. 全臂或单轴扭矩开关: {"cmd":"torque", "enable":true, "joint":1..6(可选)} */
    else if (strcmp(cmd, "torque") == 0) {
        bool en = false;
        if (json_extract_bool(payload_str, "enable", &en)) {
            double j_val = 0.0;
            if (json_extract_double(payload_str, "joint", &j_val) &&
                (int)j_val >= 1 && (int)j_val <= 6) {
                arm_6dof_set_joint_torque(s_web.arm, (arm_joint_index_t)((int)j_val - 1), en);
            } else {
                arm_6dof_set_torque_all(s_web.arm, en);
            }
        }
    }
    /* 5. 全局速度倍率调整: {"cmd":"set_speed", "scale":100} */
    else if (strcmp(cmd, "set_speed") == 0) {
        double sc_val = 100.0;
        if (json_extract_double(payload_str, "scale", &sc_val)) {
            arm_6dof_set_speed_scale(s_web.arm, (uint16_t)sc_val);
        }
    }
    /* 6. 安全与快捷动作: {"cmd":"action", "name":"home"|"park"|"estop"|"freeze"|"clear_estop", "duration_ms":800} */
    else if (strcmp(cmd, "action") == 0) {
        char act[24] = {0};
        double dur_val = 0.0;
        json_extract_double(payload_str, "duration_ms", &dur_val);
        uint32_t dur = (dur_val >= 100.0) ? (uint32_t)dur_val : 0U;

        if (json_extract_string(payload_str, "name", act, sizeof(act))) {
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
        char cfg_buf[ARM_WS_TX_BUF_LEN];
        if (format_config_json(s_web.arm, cfg_buf, sizeof(cfg_buf)) > 0) {
            ws_send_text_async(client_fd, cfg_buf);
        }
    }
    /* 8. RTT 网络延迟心跳测量: {"cmd":"ping", "ts":1733550000123} */
    else if (strcmp(cmd, "ping") == 0) {
        double ts_val = 0.0;
        json_extract_double(payload_str, "ts", &ts_val);
        char pong_buf[96];
        snprintf(pong_buf, sizeof(pong_buf), "{\"type\":\"pong\",\"ts\":%.0f}", ts_val);
        ws_send_text_async(client_fd, pong_buf);
    }
}

/* ============================================================================
 * 6. HTTP 与 WebSocket 路由回调 + 10Hz 状态广播任务
 * ============================================================================ */

static esp_err_t ws_uri_handler(httpd_req_t *req)
{
    int sockfd = httpd_req_to_sockfd(req);

    /* HTTP GET 阶段为 WebSocket 握手请求：登记客户端并立即下发一次安全限位配置帧 */
    if (req->method == HTTP_GET) {
        ws_client_add(sockfd);
        char cfg_buf[ARM_WS_TX_BUF_LEN];
        if (format_config_json(s_web.arm, cfg_buf, sizeof(cfg_buf)) > 0) {
            ws_send_text_async(sockfd, cfg_buf);
        }
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt;
    memset(&ws_pkt, 0, sizeof(ws_pkt));
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;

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

static esp_err_t http_status_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    arm_state_snapshot_t snap;
    arm_6dof_get_cached_state(s_web.arm, &snap);

    char tx_buf[ARM_WS_TX_BUF_LEN];
    if (format_state_json(&snap, s_web.arm->speed_scale_percent, tx_buf, sizeof(tx_buf)) < 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    httpd_resp_sendstr(req, tx_buf);
    return ESP_OK;
}

static void httpd_close_fd_hook(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    ws_client_remove(sockfd);
    close(sockfd);
}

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

static void ws_broadcast_task_entry(void *arg)
{
    (void)arg;
    const uint32_t period_ms = (s_web.cfg.ws_broadcast_period_ms >= 30U)
                                   ? s_web.cfg.ws_broadcast_period_ms
                                   : 100U;
    char tx_buf[ARM_WS_TX_BUF_LEN];

    while (1) {
        int active_fds[ARM_WS_MAX_CLIENTS];
        size_t client_cnt = ws_client_snapshot(active_fds);

        if (client_cnt > 0 && s_web.arm != NULL) {
            arm_state_snapshot_t snap;
            if (arm_6dof_get_cached_state(s_web.arm, &snap) == ESP_OK &&
                format_state_json(&snap, s_web.arm->speed_scale_percent, tx_buf, sizeof(tx_buf)) > 0) {
                for (size_t i = 0; i < client_cnt; ++i) {
                    ws_send_text_async(active_fds[i], tx_buf);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(period_ms));
    }
}

/* ============================================================================
 * 7. Wi-Fi NVS 动态凭证加载与 STA / SoftAP 自动回退状态机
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

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        if (!s_web.manual_ap_only && !s_web.scan_in_progress && s_web.sta_ssid[0] != '\0') {
            esp_wifi_connect();
        }
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        s_web.sta_connected = false;
        if (s_web.manual_ap_only || s_web.scan_in_progress || s_web.sta_ssid[0] == '\0') {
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
 * 8. 公开生命周期与动态配网 API 实现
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

    load_wifi_credentials_from_nvs();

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

    if (strlen(s_web.sta_ssid) > 0) {
        start_sta_connection();
    } else {
        ESP_LOGI(TAG, "未配置外部路由器 SSID，直接启用 SoftAP 热点 \"%s\" (可在串口用 `wifi set <SSID> <密码>` 配网)",
                 s_web.ap_ssid);
        start_softap_fallback();
    }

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

/**
 * @brief 将 ESP-IDF 认证枚举转换为可读短标签
 */
static const char *wifi_authmode_to_str(wifi_auth_mode_t authmode)
{
    switch (authmode) {
        case WIFI_AUTH_OPEN:            return "OPEN (无密码)";
        case WIFI_AUTH_WEP:             return "WEP";
        case WIFI_AUTH_WPA_PSK:         return "WPA-PSK";
        case WIFI_AUTH_WPA2_PSK:        return "WPA2-PSK";
        case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/WPA2";
        case WIFI_AUTH_WPA3_PSK:        return "WPA3-PSK";
        case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/WPA3";
        case WIFI_AUTH_WAPI_PSK:        return "WAPI-PSK";
        default:                        return "ENCRYPTED";
    }
}

esp_err_t arm_web_server_scan_ap_list(arm_wifi_scan_item_t *out_items,
                                      size_t max_items,
                                      size_t *out_count)
{
    if (out_count != NULL) {
        *out_count = 0;
    }
    if (!s_web.initialized || out_items == NULL || max_items == 0 || out_count == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    wifi_mode_t orig_mode = WIFI_MODE_NULL;
    esp_err_t err = esp_wifi_get_mode(&orig_mode);
    if (err != ESP_OK) {
        return err;
    }

    s_web.scan_in_progress = true;

    /*
     * 若当前处于纯 SoftAP 模式 (`WIFI_MODE_AP`)，ESP-IDF 要求开启 STA 接口才能扫描周边信道：
     * 动态切到 `WIFI_MODE_APSTA` 共存模式即可在不关闭当前热点、不踢掉已连接设备的前提下完成扫描！
     */
    if (orig_mode == WIFI_MODE_AP) {
        err = esp_wifi_set_mode(WIFI_MODE_APSTA);
        if (err != ESP_OK) {
            s_web.scan_in_progress = false;
            return err;
        }
        vTaskDelay(pdMS_TO_TICKS(60));
    } else if (orig_mode == WIFI_MODE_STA && !s_web.sta_connected) {
        /* 若 STA 正在后台重连循环中，先暂停当前连接请求以释放射频给扫描器 */
        esp_wifi_disconnect();
        vTaskDelay(pdMS_TO_TICKS(40));
    }

    wifi_scan_config_t scan_cfg;
    memset(&scan_cfg, 0, sizeof(scan_cfg));
    scan_cfg.show_hidden = false;
    scan_cfg.scan_type   = WIFI_SCAN_TYPE_ACTIVE;

    /* 阻塞式全信道主动扫描 (通常耗时约 1.2 ~ 1.8 秒) */
    err = esp_wifi_scan_start(&scan_cfg, true);
    if (err != ESP_OK) {
        if (orig_mode == WIFI_MODE_AP) {
            esp_wifi_set_mode(WIFI_MODE_AP);
        }
        s_web.scan_in_progress = false;
        if (orig_mode == WIFI_MODE_STA && !s_web.sta_connected && s_web.sta_ssid[0] != '\0') {
            esp_wifi_connect();
        }
        return err;
    }

    uint16_t ap_num = 0;
    esp_wifi_scan_get_ap_num(&ap_num);
    if (ap_num > 32U) {
        ap_num = 32U;
    }

    if (ap_num > 0) {
        wifi_ap_record_t *records = (wifi_ap_record_t *)calloc(ap_num, sizeof(wifi_ap_record_t));
        if (records != NULL) {
            uint16_t fetch_cnt = ap_num;
            if (esp_wifi_scan_get_ap_records(&fetch_cnt, records) == ESP_OK) {
                /* ESP-IDF 默认按 RSSI 降序排列，过滤空 SSID 并同名去重保留最强信号 */
                size_t valid_cnt = 0;
                for (uint16_t i = 0; i < fetch_cnt && valid_cnt < max_items; ++i) {
                    const char *rec_ssid = (const char *)records[i].ssid;
                    if (rec_ssid[0] == '\0') {
                        continue;
                    }
                    bool duplicate = false;
                    for (size_t k = 0; k < valid_cnt; ++k) {
                        if (strcmp(out_items[k].ssid, rec_ssid) == 0) {
                            duplicate = true;
                            break;
                        }
                    }
                    if (duplicate) {
                        continue;
                    }

                    memset(&out_items[valid_cnt], 0, sizeof(arm_wifi_scan_item_t));
                    strncpy(out_items[valid_cnt].ssid, rec_ssid, sizeof(out_items[valid_cnt].ssid) - 1U);
                    out_items[valid_cnt].rssi    = records[i].rssi;
                    out_items[valid_cnt].channel = records[i].primary;
                    strncpy(out_items[valid_cnt].auth_str,
                            wifi_authmode_to_str(records[i].authmode),
                            sizeof(out_items[valid_cnt].auth_str) - 1U);
                    valid_cnt++;
                }
                *out_count = valid_cnt;
            }
            free(records);
        }
    }

    if (orig_mode == WIFI_MODE_AP) {
        esp_wifi_set_mode(WIFI_MODE_AP);
    }
    s_web.scan_in_progress = false;

    if (orig_mode == WIFI_MODE_STA && !s_web.sta_connected && !s_web.manual_ap_only && s_web.sta_ssid[0] != '\0') {
        esp_wifi_connect();
    }
    return ESP_OK;
}
