# SO-101 六轴机械臂 3D 数字孪生与安全控制系统 (ESP32-S3 / ESP-IDF v6.1 + Three.js Web)

本工程为 **SO-101 六轴开源机械臂**（**ESP32-S3** + **微雪舵机控制板 UART A档** + **6 颗串联飞特 Feetech STS3215 12V 总线舵机**）打造的双端完整工程，包含：
1. **ESP-IDF v6.1 纯 C11 固件端**（五层硬件驱动架构、四大硬件防损机制、`UART0` 交互式 CLI 终端、非阻塞 Wi-Fi STA/SoftAP 与 10Hz WebSocket 实时服务）；
2. **`/web` 网页版 3D 数字孪生与实时控制台**（Vite + Three.js + `urdf-loader` + TailwindCSS，支持 URDF/STL 加载与零依赖高精度程序化 6 轴模型无缝兜底、40ms 节流控制、手掰真机实时数字孪生跟随与示教轨迹录制回放）。

---

## 一、 硬件连接拓扑

| 上位端 / 电源 | 微雪舵机控制板接口 | 下位端 / 说明 |
| :--- | :--- | :--- |
| **ESP32-S3 `GPIO 17`** | UART 口 `TX` | 若接反无需拆线，终端输入 `swap_pins` 或 `diagnose` 自动翻转 |
| **ESP32-S3 `GPIO 18`** | UART 口 `RX` | 已默认开启 ESP32 内部上拉抑制空闲毛刺 |
| **ESP32-S3 `GND`** | UART 口 `GND` | **必须可靠共地** |
| **跳线帽设置** | **`A` 档 (UART 模式)** | 切勿插在 `B` 档 (USB 模式) |
| **DC 12V 电源 (建议 ≥5A)** | `5.5×2.1mm` 或绿色接线端子 | 直接给 6 颗 12V STS3215 供电，UART1 默认直通 `1,000,000` bps (1Mbps) |
| **机械臂底座 1 号舵机** | 3-Pin 舵机总线接口 | 自下而上依次串联 `ID 1 (底座)` → `ID 2` → `ID 3` → `ID 4` → `ID 5` → `ID 6 (夹爪)` |
| **电脑 Linux / PC** | ESP32-S3 标有 **`UART / COM`** 的口 | 运行 `idf.py flash monitor` (115200 bps) 烧录、串口控制与一键 Wi-Fi 配网 |

---

## 二、 双端工程目录结构

```text
so101_esp32s3_driver/
├── CMakeLists.txt                  # ESP-IDF v6.1 顶层构建脚本
├── sdkconfig.defaults              # ESP32-S3 240MHz / UART0 115200 / FreeRTOS 1000Hz / HTTPD WebSocket 配置
├── components/
│   ├── sts_bus_hal/                # [第1层 - 硬件抽象层] UART1 1Mbps 驱动、GPIO 矩阵动态换线、递归互斥锁
│   ├── sts_protocol/               # [第2层 - 协议事务层] 帧组装、Checksum、半双工回显剥离、SyncWrite/SyncRead
│   ├── sts3215_drv/                # [第3层 - 设备驱动层] STS3215 内存表、15字节遥测换算、单播自动降级、2048中位校准
│   ├── arm_6dof/                   # [第4层 - 运动学与安全层] 六轴等时梯形插补、防砸机悬停、干扰错包滤波、250ms防堵转回退、一键折叠卸力
│   └── arm_web_server/             # [第5层 - 网络数字孪生层] Wi-Fi (STA+SoftAP兜底)、NVS 动态配网、10Hz WebSocket 双向 JSON 服务
├── main/
│   ├── board_config.h              # 引脚 (GPIO 17/18)、1Mbps 波特率、硬编码安全限位宏、默认停靠位与 Wi-Fi 配置宏
│   ├── arm_cli.h / arm_cli.c       # 串口交互调试终端 (含 `wifi` 免重烧配网、`status`、`measure`、`park` 等 18 条指令)
│   └── main.c                      # 系统装配流水线（上电安全卸力态启动 + 异步启动 WebSocket 服务）
├── web/                            # [前端 3D 数字孪生应用] Vite + Three.js + urdf-loader + TailwindCSS
│   ├── public/models/              # 预留放入 SO-101 官方 `so101.urdf` 与 `.stl` 网格文件 (缺省自动启用程序化 6 轴几何体)
│   ├── src/
│   │   ├── armScene3D.js           # Three.js 场景、URDF/本地文件夹导入器、与真机折叠零位 1:1 对齐的程序化 SO-101 模型
│   │   ├── armSocket.js            # WebSocket 自动重连/规范化、RTT 延迟探测、40ms Leading+Trailing 双保底节流器
│   │   └── main.js                 # 双模式同步状态机 (网页控真机 / 手掰真机跟随)、遥测仪表盘与示教关键帧录制回放
│   └── package.json
└── host_test/                      # [离线仿真单元测试] 虚拟 6 轴 STS3215 总线仿真器 + C11 严格模式全栈回归测试
```

---

## 三、 快速上手联调步骤（固件烧录 + 网页 3D 数字孪生）

### 第一步：编译并烧录 ESP32-S3 固件

> **重要提示**：因为本次新增开启了 `CONFIG_HTTPD_WS_SUPPORT=y`（WebSocket 支持），如果你本地已有旧的 `sdkconfig` 文件，首次编译前请先执行一次 `rm -f sdkconfig` 或 `idf.py fullclean`，让 `sdkconfig.defaults` 重新生效！

```bash
# 1. 拉取最新代码并激活 ESP-IDF v6.1 环境
git pull
source /home/lin/.espressif/v6.1/esp-idf/export.sh

# 2. 清理旧 sdkconfig 缓存以加载 WebSocket 配置，编译并烧录
rm -f sdkconfig
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

### 第二步：连接 Wi-Fi 获取 WebSocket 地址（两种方式任选）

1. **方式 A（推荐：串口扫描 + 免重烧动态配网，让 ESP32 与电脑连入同一路由器局域网）**：
   在 `so101> ` 串口终端先扫描当前环境可用的 2.4GHz Wi-Fi，再直接输入配网指令：
   ```text
   wifi scan
   wifi set 你的WiFi名称 你的WiFi密码
   ```
   密码会自动持久化存入 ESP32-S3 的 NVS Flash，几秒后串口会打印：
   ```text
   I (xxx) arm_web: [3D 数字孪生已就绪] 模式: 路由器 STA 局域网 | Wi-Fi: xxx
   I (xxx) arm_web: 网页端连接地址 -> ws://192.168.x.x/ws
   ```
   *(随时输入 `wifi` 可再次查看当前 IP 地址与在线浏览器数量。)*

2. **方式 B（无路由器环境：SoftAP 热点直连兜底）**：
   若未配置路由器或路由器连接超时，ESP32-S3 会自动开启热点：
   - **热点名称 (SSID)**：`SO101-Arm-AP`
   - **热点密码**：`12345678`
   - 电脑或手机连上该热点后，WebSocket 地址固定为：**`ws://192.168.4.1/ws`**

### 第三步：启动前端 3D 数字孪生控制台

新开一个终端窗口进入 `web/` 目录：

```bash
cd web
npm install
npm run dev
```

浏览器打开终端提示的地址（默认 `http://localhost:5173`）：
1. 在右上角输入框填入刚才串口打印的 IP 或地址（例如 `192.168.x.x` 或 `ws://192.168.4.1/ws`），点击 **「连接真机」**；
2. 连接成功瞬间，固件会自动将硬编码安全限位同步给网页滑块，并将 3D 机械臂姿态平滑对齐到真机当前姿态；
3. **两种核心工作模式**：
   - **虚拟控真机 (`Control`)**：拖动右侧 6 轴滑块（带 `40ms` 节流防拥塞），3D 模型与真机实时同步联动，滑块轨道上的**青色游标**实时反映真机编码器回传位置；
   - **跟随真机示教 (`Sync Real`)**：点击左上角切换后真机自动释放力矩，此时直接**用手掰动桌上真机**，网页里的 3D 机械臂即刻同步跟随运动！点击 **「+ 记录当前姿态帧」** 即可完成示教采样并一键自动回放轨迹！

---

## 四、 如何放入 SO-101 官方 URDF 与 STL 网格文件

前端内置双引擎模型加载器：
1. **默认零依赖运行**：未放入外部模型时，自动渲染高辨识度程序化 6 轴 SO-101 几何机械臂（折叠零位已与真机 1:1 校准）。
2. **静态放入目录自动加载**：将官方 URDF 命名为 `web/public/models/so101.urdf`，并将配套 `.stl` 放入 `web/public/models/` 对应子目录，刷新网页即可自动切换为 STL 网格渲染。
3. **网页一键选择本地文件夹**：直接点击 3D 视口右上角的 **「导入 URDF/STL」** 按钮，选择电脑上任意包含 `.urdf` 和 `.stl` 的文件夹即可即时加载；若不同版本 URDF 关节方向相反，点击右上角 **「模型校准」** 即可一键翻转正负号或调整视觉偏置角（自动记忆到 `localStorage`）。

---

## 五、 统一 WebSocket JSON 双向协议规范 (`/ws`)

- **前端 → ESP32-S3（控制指令）**：
  - 六轴联动：`{"cmd": "set_joints", "angles": [0, 65, -75, -15, 0, 30], "duration_ms": 120, "speed": 1400}`
  - 单轴控制：`{"cmd": "set_joint", "joint": 1, "angle": 30.0, "duration_ms": 300}`
  - 夹爪力控：`{"cmd": "grip", "percent": 50.0, "torque": 500, "duration_ms": 280}`
  - 力矩开关：`{"cmd": "torque", "enable": true}`
  - 快捷安全动作：`{"cmd": "action", "name": "home" | "park" | "estop" | "freeze" | "clear_estop", "duration_ms": 700}`
  - 全局速度倍率：`{"cmd": "set_speed", "scale": 100}`
- **ESP32-S3 → 前端（10Hz 状态与配置推送）**：
  - 握手配置同步：`{"type": "config", "joints": [{"id": 1, "name": "J1_Base", "min": -111.5, "max": 117.5}, ...], "speed_scale": 100}`
  - 实时全量遥测：`{"type": "state", "angles": [...], "targets": [...], "currents_ma": [...], "loads_pct": [...], "temps_c": [...], "torque": true, "estop": false, "voltage_v": 12.05, "peak_temp_c": 38, "stall_count": 0}`

---

## 六、 四重硬件安全与防损保护 + 串口 CLI 命令速查 (`so101> `)

1. **方案 1 原地柔顺刹停悬停 (`Freeze Hold`)**：手动急停或常规过流/过载告警时锁住当前姿态并收敛至 70% 维持扭矩，瞬间清零堵转电流且**绝不掉臂砸桌面**。
2. **方案 2 源码硬编码安全移动范围 (`BOARD_J1..J6_MIN/MAX_DEG`)**：编译期最高优先级，不被 NVS 旧数据覆盖，并自动通过 WebSocket 下发对齐前端滑块。
3. **方案 3 `20Hz` 遥测滤波 + `250ms` 防堵转自动微退泄力**：内置物理边界与热惯性突变滤波（彻底免疫总线瞬态错包误判），任意关节卡死达 `250ms` 自动微退 `8` 步泄除挤压应力。
4. **方案 4 安全折叠停靠位自动落座卸力 (`park`)**：平滑折叠归位，确认落座停稳后自动关闭全部扭矩，零待机发热。

| 串口命令 | 功能说明 |
| :--- | :--- |
| `wifi` / `wifi set <ssid> <pwd>` | 查看 3D 数字孪生 WebSocket 地址 / 免重烧配置路由器 Wi-Fi 存入 NVS / `wifi ap` 切换热点 |
| `status` | 打印 6 轴角度、安全限位、原始步、零点步、负载、电压、温度、电流与防堵转统计表 |
| `home [ms]` | 一键平滑返回标定零位姿态 (`J1~J6 = 0°`，含夹爪闭合归位) |
| `park [ms] [hold]` | 平滑折叠回安全停靠位，确认落座停稳后自动卸力 |
| `move <j1>..<j6> [ms]` / `joint` / `grip` | 六轴同步插补 / 单轴控制 / 夹爪百分比柔性力控 |
| `estop` / `freeze` / `clear_estop` | 原地锁位急停 / 柔顺悬停 / 解除急停锁存 |
| `torque <on\|off> [1..6]` | 开启或释放全臂/单轴扭矩 |
| `calib <zero\|set_park\|hw_mid\|dir\|reset>` | 软件零点标定 / 停靠位示教 / 舵机 2048 编码器居中校准 |
| `measure [sec] [margin]` | 纯只读 50Hz 行程极值扫描生成 `board_config.h` 限位宏 |
