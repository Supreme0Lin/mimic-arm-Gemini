# 应用入口与串口交互终端组件 (ESP-IDF v6.1)
idf_component_register(
    SRCS "main.c" "arm_cli.c"
    INCLUDE_DIRS "."
    REQUIRES arm_6dof arm_web_server sts3215_drv sts_protocol sts_bus_hal console nvs_flash esp_driver_uart esp_driver_gpio log
)

