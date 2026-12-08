# Wi-Fi (STA + SoftAP 自动回退) 与 WebSocket 3D 数字孪生实时通信服务组件 (ESP-IDF v6.1 零外部依赖)
idf_component_register(
    SRCS "arm_web_server.c"
    INCLUDE_DIRS "include"
    REQUIRES arm_6dof esp_wifi esp_netif esp_event esp_http_server nvs_flash log esp_timer
)
