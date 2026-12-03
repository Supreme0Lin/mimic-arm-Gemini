# 飞特 STS3215 设备驱动层组件 (ESP-IDF v6.1)
idf_component_register(
    SRCS "sts3215_drv.c"
    INCLUDE_DIRS "include"
    REQUIRES sts_protocol sts_bus_hal log
)
