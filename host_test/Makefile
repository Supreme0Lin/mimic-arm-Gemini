# 宿主机 (Linux GCC) 离线编译与全栈单元测试 Makefile
# 用途: 无需连接 ESP32 硬件，直接在 Linux 下以最严格编译告警级别 (-Wall -Wextra -Werror) 验证全部核心驱动逻辑

CC      := gcc
CFLAGS  := -std=c11 -O2 -g -Wall -Wextra -Werror \
           -DSTS_HOST_UNIT_TEST=1 \
           -I./stubs \
           -I../components/sts_bus_hal/include \
           -I../components/sts_protocol/include \
           -I../components/sts3215_drv/include \
           -I../components/arm_6dof/include

LDFLAGS := -lm

SRCS    := mock_sts_bus_hal.c \
           ../components/sts_protocol/sts_protocol.c \
           ../components/sts3215_drv/sts3215_drv.c \
           ../components/arm_6dof/arm_6dof.c \
           test_all_layers.c

BUILD_DIR := build
TARGET    := $(BUILD_DIR)/run_unit_tests

.PHONY: all test clean

all: $(TARGET)

$(TARGET): $(SRCS)
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

test: $(TARGET)
	./$(TARGET)

clean:
	rm -rf $(BUILD_DIR)
