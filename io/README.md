这份 `README.md` 是你交付给团队（算法组、电控组）的标准接口文档。你可以直接将以下内容复制并保存到你项目根目录 `D:\robotmaster\rm_comm\README.md` 中。

---

```markdown
# RoboMaster 视觉与电控通信模块 (rm_comm)

本项目是用于 RoboMaster 比赛视觉系统的底层通信框架。主要功能为：驱动迈德威视（MindVision）工业相机，接收算法组的识别结果，通过 **UART 串口**将控制指令下发至主控板（C板/电控），并解析主控板回传的云台姿态与弹速数据。

*   **开发语言**：C++17
*   **跨平台支持**：Windows (开发调试) / Linux (比赛机)
*   **依赖库**：OpenCV, MindVision SDK

---

## 一、 数据流与模块架构

```text
[相机] ──(BGR图像)──▶ [相机封装层: MindVisionCamera]
                              │
                              ▼ (填入 RawFrame)
[算法组] ──(计算装甲板)──▶ [数据结构: DetectionFrame]
                              │
                              ▼
[主程序] ──(组包+CRC)──▶ [协议层: VisionToGimbalPacket] ──(UART)──▶ [主控板]
                              ▲
                              │
[主控板] ──(回传姿态/弹速)──▶ [协议层: GimbalToVisionPacket] ◀──(UART)──┘
```

---

## 二、 核心 API 与数据结构

### 1. 算法组对接接口（只关心数据，不关心通信）

算法组无需了解串口和 CRC，只需将识别结果填入 `include/types.hpp` 中的 `DetectionFrame` 结构体：

```cpp
struct ArmorDetection {
    ArmorColor color;       // 颜色：RED=0, BLUE=1
    ArmorSize  size;        // 大小：SMALL=0, LARGE=1
    uint8_t    number;      // 数字：0-9, 未识别填 255
    float      confidence;  // 置信度 0.0~1.0
    std::array<float, 4> points; // 四点像素坐标 (x0,y0, x1,y1...)，左上起逆时针
};

struct DetectionFrame {
    uint64_t timestamp_ns;  // 【重要】取图时刻的 steady_clock 纳秒时间戳
    std::vector<ArmorDetection> armors;
};
```

### 2. 电控组对接接口（二进制通信协议）

通讯协议定义在 `include/protocol.hpp`。**务必注意：字节序为小端（Little-Endian），所有结构体均使用 `#pragma pack(1)` 紧凑对齐。**

#### 下行包（视觉 → 主控） `VisionToGimbalPacket` (固定 24 字节)
| 偏移 | 字段 | 类型 | 说明 |
| :-- | :-- | :-- | :-- |
| 0 | `sof` | uint8 | 帧头，固定 `0xA5` |
| 1~2 | `data_length` | uint16 | 载荷长度，固定 `17` |
| 3 | `seq` | uint8 | 序号，0~255 循环 |
| 4 | `crc8` | uint8 | 头部校验（对 `data_length` 和 `seq` 做 CRC8） |
| 5 | `mode` | uint8 | 模式：0空闲, 1自瞄, 2打符, 3小陀螺 |
| 6 | `target_valid` | uint8 | 目标有效位：0无目标，1有目标 |
| 7 | `armor_number` | uint8 | 装甲板数字，无效填 255 |
| 8 | `armor_size` | uint8 | 大小：0小，1大 |
| 9~12 | `target_yaw` | float | 目标偏航角（弧度，云台系，右正） |
| 13~16 | `target_pitch` | float | 目标俯仰角（弧度，云台系，上正） |
| 17~20 | `target_distance`| float | 目标直线距离（米） |
| 21 | `fire_advice` | uint8 | 建议开火：0否，1是 |
| 22~23 | `crc16` | uint16 | 全帧校验（对 0~21 字节做 CRC16） |

*注意：`target_valid = 0` 时，角度字段置 0 或保持上帧值均可。电控必须依据 `target_valid` 判断是否采纳角度，不能依靠“角度是否为 0”来判断。*

#### 上行包（主控 → 视觉） `GimbalToVisionPacket` (固定 32 字节)
| 偏移 | 字段 | 类型 | 说明 |
| :-- | :-- | :-- | :-- |
| 0~4 | `帧头` | - | 同下行包（`0xA5`, `25`, `seq`, `crc8`） |
| 5~20 | `q_w,q_x,q_y,q_z` | float | 云台 IMU 四元数（w, x, y, z） |
| 21~24 | `bullet_speed` | float | 弹速（m/s） |
| 25 | `gimbal_mode` | uint8 | 云台当前模式 |
| 26~29 | `mcu_timestamp_ms`| uint32| 下位机毫秒时间戳 |
| 30~31 | `crc16` | uint16 | 全帧校验 |

### 3. 硬件与通信封装 API（主程序调用）

*   **相机调用 (`include/camera_base.hpp`)**：
    ```cpp
    auto camera = std::make_unique<MindVisionCamera>();
    camera->open();
    RawFrame frame;
    camera->read(frame); // 阻塞式读取一帧图像
    ```
*   **串口调用 (`include/serial_port.hpp`)**：
    ```cpp
    SerialPort serial;
    serial.open("COM5", 115200); // Linux 下改为 "/dev/ttyUSB0"
    serial.write((uint8_t*)&pkt, sizeof(pkt)); // 发送
    int n = serial.read(buffer, max_len);      // 接收
    ```
*   **CRC 校验 (`include/crc.hpp`)**：使用官方标准查表法。包含 `Append_CRC8_Check_Sum` 和 `Append_CRC16_Check_Sum`。

---

## 三、 快速使用与联调指南

### 1. 硬件连线（必须严格遵守）
*   **TX** (视觉端)  ──▶  **RX** (主控端)
*   **RX** (视觉端)  ─◀─  **TX** (主控端)
*   **GND** (视觉端) ───  **GND** (主控端) **【严禁不共地，否则乱码】**
*   *绝对不要连接 VCC 引脚，以免供电冲突烧毁板子。*

### 2. 串口配置修改
打开 `src/main.cpp`，根据你的系统修改端口和波特率：
```cpp
#ifdef _WIN32
    std::string portName = "COM5"; // Windows 下设备管理器查看
#else
    std::string portName = "/dev/ttyUSB0"; // Linux 下常用端口
#endif
// 波特率固定为 115200
```

### 3. 编译与运行
**在 Windows 下 (Visual Studio)：**
1. 用 VS 打开本文件夹，等待 CMake 配置完成。
2. 修改 `CMakeLists.txt` 中的 OpenCV 和 MindVision SDK 路径。
3. 按 `Ctrl + F5` 运行。

**在 Linux (Ubuntu) 下：**
```bash
mkdir build && cd build
cmake ..
make -j
./rm_comm
```

### 4. 联调排错步骤

1.  **回环测试（无硬件联调）**：
    *   拔下 USB 转 TTL 模块，用线将模块的 **TX 和 RX 短接**。
    *   运行程序，如果控制台打印出 `[Loopback Success]`，说明串口驱动与收发代码完全正常。
2.  **电控联调（确认协议）**：
    *   视觉端打印 `TX Hex:`，电控端使用串口助手或单片机 Debug，核对接收到的十六进制字节流是否与视觉端发出的完全一致。
    *   电控解析出 `target_yaw` 后，与视觉端程序里写死的测试浮点数对比，确认浮点数解析无乱码。
3.  **相机联调**：
    *   如果相机初始化失败，检查迈德威视 SDK 的 DLL 文件（Windows下）或 `.so` 库（Linux下）是否已放到可执行文件同目录。
    *   曝光参数在 `mindvision_camera.cpp` 的 `open()` 函数中配置，比赛时需手动锁定。

---

## ⚠️ 重要开发约定
1. **时间戳**：算法组的 `DetectionFrame` 必须填入 `steady_clock` 时间戳（取图瞬间打点），用于电控或视觉内部的延迟补偿，**绝对不能使用系统墙钟（Wall Clock）**。
2. **多线程并发**：在复杂的实车环境中，若算法识别过慢，建议参考 `src/main.cpp` 中的双线程架构（取图线程/决策线程），防止因串口阻塞导致帧率暴跌。
```



“本机 OpenCV 路径为 D:/opencv，迈德威视路径为 D:/mindvision，拉取代码后请根据自己电脑环境修改 CMakeLists.txt