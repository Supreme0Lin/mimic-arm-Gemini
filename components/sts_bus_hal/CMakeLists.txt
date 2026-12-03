# 硬件抽象层组件 (ESP-IDF v6.1)
# 注意: ESP-IDF v6.0+ 拆除了旧版聚合 driver 组件的隐式依赖，必须显式声明 esp_driver_uart 与 esp_driver_gpio
idf_component_register(
    SRCS "sts_bus_hal.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_uart esp_driver_gpio esp_timer freertos log
)
