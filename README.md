# 基于 ESP32-S3 的微型四轴飞控系统（在研）

从零自研的微型四轴飞行器飞控软件：**硬件基于 ESP32-S3 SuperMini 自绘板（E1 Nano v1.5Y_K）**，
软件实现 500Hz 姿态自稳闭环，通过 **WebSocket 网页虚拟摇杆**遥控，带多重飞行安全保护。

> 项目状态：**在研**。电机驱动、IMU 采样、姿态解算、PID 自稳与网页遥控均已实现，
> 当前处于室内试飞与 PID 参数整定阶段。

## 系统架构

```
                 WiFi (SoftAP + HTTP 服务)
                        │
                 手机浏览器 index.html
                 （双虚拟摇杆，WebSocket JSON 指令）
                        │
        ┌───────────────▼────────────────┐
        │       ESP32-S3 @ 240MHz        │
        │                                │
        │  web_control  ←→ flight_control│
        │  (指令解析)      (500Hz 自稳循环) │
        │                     │          │
        │   attitude(互补滤波) ← pid       │
        │        ↑                │       │
        │  mpu6500(SPI 500Hz)   X 构型混控 │
        └────────┬───────────────┬───────┘
             MPU-6500        4× 空心杯电机
             (SPI 四线)     (AO3416 低边 MOSFET, 20kHz PWM)
```

## 功能特性

- **500Hz 姿态自稳闭环**：MPU-6500 以 500Hz 经 SPI 采样 → 互补滤波姿态解算 → 姿态 PID → X 构型混控输出四路电机占空比
- **网页遥控**：ESP32-S3 开 SoftAP，手机连接后打开内置网页（`index.html`），双虚拟摇杆以角度设定值（roll/pitch 目标角 + yaw 速率 + 油门）经 WebSocket 下发
- **分层算法设计**：姿态解算与 PID 为纯算法模块，不依赖任何硬件驱动，可独立单元测试
- **多重飞行安全保护**：
  - 解锁时要求机身基本水平（陀螺零偏校准）
  - 姿态角超过 **±60°** 立即停桨，需重新解锁
  - 网页指令**断流超时自动停桨**（deadman 机制）
  - 解锁后油门从 0 按设定速率爬升，防止起飞瞬间过冲
- **ELRS/CRSF 接收机接口预留**（GPIO4，待接硬件验证）
- **电池电压 ADC 分压监测**（10K/33K 分压网络）
- **引导式硬件自检**：引脚总表 → 电机逐个低速测试 → 4 步 IMU 数据采集（平放/倾斜/俯仰/旋转）→ 纯姿态显示，逐步验证每一层硬件

## 关键技术点

- **有刷电机 PWM 细节**：20kHz 频率避开人耳可听频段；LEDC 低速模式 80MHz 时钟下 20kHz 最高仅支持 11 位分辨率（80M/20k≈4000 级），配 13 位会初始化失败——文档中已记录该约束及推导
- **IMU 轴向实测标定**：机体系轴向由实测数据确定（+X 右 / +Y 机头 / +Z 顶），姿态角定义与漂移特性（无磁力计，yaw 缓慢漂移）均有注释说明
- **原理图逐网络核对**：GPIO 分配依据嘉立创 EDA 原理图逐网络核对，含 strapping 脚（GPIO3）上电安全分析与板上 10K 下拉确认
- **分阶段开发方法论**：每层硬件/算法先以独立调试开关验证（`BOARD_*_TEST_ENABLE`），通过后再叠加下一层——电机 ✅ → IMU ✅ → 姿态 ✅ → 自稳（当前）

## 硬件平台

| 部件 | 型号 / 参数 |
|------|------------|
| 主控 | ESP32-S3 SuperMini（E1 Nano v1.5Y_K 自绘板，240MHz） |
| IMU | MPU-6500（SPI 四线，500Hz 采样） |
| 电机 | 4× 空心杯有刷电机，AO3416 低边 N-MOSFET 开关 |
| 电机 PWM | 20kHz / 11bit（LEDC），47Ω 栅极电阻 + 10K 下拉 + B5819W 续流 |
| 电源 | ME6118A33 3.3V LDO，VBAT 直接供电机，ADC 分压监测 |
| 遥控 | WebSocket 网页虚拟摇杆（SoftAP）；预留 ELRS/CRSF/SBUS |

## 目录结构

```
MiniDrone/
├── main/
│   ├── main.c                  # 入口：分阶段调试调度
│   ├── board_config.h          # 板级配置（引脚/调试开关，含原理图核对注释）
│   ├── index.html              # 网页遥控端（虚拟摇杆 + WebSocket）
│   ├── drivers/                # 硬件驱动
│   │   ├── motor.c/.h          # 4 路电机 PWM（LEDC）
│   │   ├── mpu6500.c/.h        # IMU SPI 驱动（500Hz）
│   │   ├── vbat.c/.h           # 电池电压 ADC
│   │   └── led.c/.h            # 指示灯
│   ├── algorithm/              # 纯算法（不依赖硬件，可独立测试）
│   │   ├── attitude.c/.h       # 互补滤波姿态解算
│   │   └── pid.c/.h            # PID 控制器
│   ├── flight/
│   │   └── flight_control.c/.h # 500Hz 自稳循环 + 混控 + 安全保护
│   └── net/
│       └── web_control.c/.h    # SoftAP + WebSocket 指令解析
├── partitions.csv
└── sdkconfig.defaults
```

## 编译与烧录

```bash
idf.py set-target esp32s3
idf.py build
idf.py flash monitor
```

开发路径：`E:/ study / 粤嵌 / 项目 / 基于 ESP32-S3 的微型四轴飞控系统`。

## 开发进度

| 里程碑 | 状态 |
|--------|------|
| 原理图逐网络核对 + 板级配置 | ✅ 完成 |
| 4 路电机 PWM 驱动 + 逐个验证 | ✅ 完成 |
| MPU-6500 SPI 驱动 + 500Hz 采样 | ✅ 完成 |
| 互补滤波姿态解算 | ✅ 完成 |
| PID + X 构型混控 + 500Hz 自稳闭环 | ✅ 完成 |
| WebSocket 网页遥控（摇杆 + 解锁 + 安全保护） | ✅ 完成 |
| 室内试飞与 PID 参数整定 | 🔧 进行中 |
| ELRS/CRSF 接收机接入 | ⏳ 待开始 |

## 致谢

- 硬件原理图：嘉立创 EDA（SCH_E1 Nano v1.5Y_K）
- 开发框架：乐鑫 [ESP-IDF](https://github.com/espressif/esp-idf)
