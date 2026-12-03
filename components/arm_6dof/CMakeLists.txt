# 六轴机械臂运动学映射、同步插补与安全监控组件 (ESP-IDF v6.1)
idf_component_register(
    SRCS "arm_6dof.c"
    INCLUDE_DIRS "include"
    REQUIRES sts3215_drv sts_protocol sts_bus_hal nvs_flash esp_timer freertos log
)
