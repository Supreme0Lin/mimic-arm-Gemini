# 飞特串行舵机协议与事务层组件 (ESP-IDF v6.1)
idf_component_register(
    SRCS "sts_protocol.c"
    INCLUDE_DIRS "include"
    REQUIRES sts_bus_hal log
)
