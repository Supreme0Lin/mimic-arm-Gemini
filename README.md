# SO-101 六轴机械臂底层驱动与控制系统 (ESP32-S3 / ESP-IDF v6.1)

本工程为基于 **ESP32-S3** + **微雪舵机控制板 (UART A档)** + **6 颗串联飞特 Feetech STS3215 (12V)** 机械臂量身打造的纯 C11 模块化驱动工程，原生适配 **ESP-IDF v6.1.0**。

---

## 一、 硬件连接拓扑

| 上位端 / 电源 | 微雪舵机控制板接口 | 下位端 / 说明 |
| :--- | :--- | :--- |
| **ESP32-S3 `GPIO 17`** | UART 口 `TX` | 若接反无需拆线，终端输入 `swap_pins` 或 `diagnose` 自动翻转 |
| **ESP32-S3 `GPIO 18`** | UART 口 `RX` | 已默认开启 ESP32 内部上拉抑制空闲毛刺 |
| **ESP32-S3 `GND`** | UART 口 `GND` | **必须可靠共地** |
| **跳线帽设置** | **`A` 档 (UART 模式)** | 切勿插在 `B` 档 (USB 模式) |
| **DC 12V 电源 (建议 ≥5A)** | `5.5×2.1mm` 或绿色接线端子 | 直接给 6 颗 12V STS3215 供电（仅插 ESP32 USB 无法驱动舵机） |
| **机械臂底座 1 号舵机** | 3-Pin 舵机总线接口 | 自下而上依次串联 `ID 1 (底座)` → `ID 2` → `ID 3` → `ID 4` → `ID 5` → `ID 6 (夹爪)` |
| **电脑 Linux (VMware)** | ESP32-S3 标有 **`UART / COM`** 的口 | 运行 `idf.py flash monitor` (115200 bps) 烧录与交互调试 |

---

## 二、 软件五层组件架构

```text
so101_esp32s3_driver/
├── CMakeLists.txt                  # ESP-IDF v6.1 顶层构建脚本
├── sdkconfig.defaults              # ESP32-S3 240MHz / UART0 115200 / FreeRTOS 1000Hz 默认配置
├── components/
│   ├── sts_bus_hal/                # [第1层 - 硬件抽象层] UART1 驱动、GPIO 矩阵动态换线、递归互斥锁、微秒级截止时间读取
│   ├── sts_protocol/               # [第2层 - 协议事务层] 0xFF 0xFF 帧组装、Checksum、小端/符号幅值编解码、半双工回显剥离、SyncWrite/SyncRead
│   ├── sts3215_drv/                # [第3层 - 设备驱动层] STS3215 完整内存表、15字节遥测物理量换算、单播自动降级、中位校准、全自动链路诊断
│   └── arm_6dof/                   # [第4层 - 机械臂控制层] 角度↔步数映射、软限位、六轴等时梯形插补联动、夹爪柔性限扭、NVS零点持久化、10Hz安全看门狗
├── main/                           # [第5层 - 应用与交互层]
│   ├── board_config.h              # 引脚 (GPIO 17/18)、波特率 (115200)、任务栈与超时集中配置
│   ├── arm_cli.h / arm_cli.c       # 基于 esp_console 的 14 条交互调试命令 (支持 Tab 补全与上下键历史)
│   └── main.c                      # 系统初始化装配流水线（默认安全卸力态启动，绝不暴冲）
└── host_test/                      # [离线仿真单元测试] 虚拟 6 轴 STS3215 总线仿真器 + Linux GCC 严格模式回归测试
```

---

## 三、 在你的 VMware Linux (ESP-IDF v6.1) 中编译与烧录

```bash
# 1. 激活你的 ESP-IDF v6.1 环境
source /home/lin/.espressif/tools/activate_idf_v6.1.sh

# 2. 进入工程目录并设置目标芯片为 esp32s3 (会自动加载 sdkconfig.defaults)
cd so101_esp32s3_driver
idf.py set-target esp32s3

# 3. 编译工程
idf.py build

# 4. 连接 ESP32-S3 的 UART 口到虚拟机（通常是 /dev/ttyUSB0 或 /dev/ttyACM0），烧录并打开交互终端
idf.py -p /dev/ttyUSB0 flash monitor
```

> 退出 `idf.py monitor` 快捷键：`Ctrl + ]`

如果你想在不接开发板时用本机 GCC 跑一遍离线单元测试：
```bash
make -C host_test test
```

---

## 四、 首次上机安全联调标准流程（强烈建议按序操作）

系统每次上电默认处于 **`Torque OFF`（全臂卸力安全态）**，不会主动猛甩机械臂。打开 `idf.py monitor` 看到 `so101> ` 提示符后：

1. **扫描与链路自检**
   ```text
   so101> scan
   ```
   - 正常会列出 `ID = 1 ~ 6` 及型号 `777 (STS3215)`。
   - 若提示未发现舵机，直接输入：
     ```text
     so101> diagnose
     ```
     系统会自动测试 `115200 / 1000000 / 500000` 等波特率并自动翻转 `GPIO 17 / 18` 线序，找到正确组合后自动生效！

2. **查看六轴实时传感器遥测与掰动方向核对**
   ```text
   so101> status
   ```
   用手轻轻掰动各个关节再输入 `status`，确认 12V 母线电压正常（约 `12.0V`）、各轴编码器步数与角度随手掰变化。若某轴正负方向与你的习惯相反，可执行：
   ```text
   so101> calib dir <关节号1~6> -1
   ```

3. **手掰示教标定机械臂零位（写入 ESP32 NVS Flash，掉电不丢）**
   保持卸力状态（`torque off`），手动将机械臂摆放到中立零位姿态（夹爪闭合），输入：
   ```text
   so101> calib zero
   ```

4. **单轴小角度低速微动测试 → 六轴平滑同步联动测试**
   ```text
   so101> joint 1 20 1200                  # J1 底座在 1.2 秒内平滑转到 +20°
   so101> grip 80 500 600                  # J6 夹爪张开到 80%（限制最大扭矩 50%）
   so101> move 30 -20 35 -15 0 50 1800     # 六轴在 1.8 秒内等时同步插补运动到目标角度
   so101> home 1800                        # 平滑归零位
   so101> estop                            # 任何异常瞬间敲 estop 立即广播卸力急停
   ```
