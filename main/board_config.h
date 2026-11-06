#pragma once

/*
 * 板级硬件配置：ESP32-S3（E1 Nano v1.5Y_K）
 *
 * 依据原理图 SCH_E1 Nano v1.5Y_K 逐网络核对（嘉立创 EDA，共 1 页）：
 *   主控 U3：ESP32S3-SuperMini
 *   IMU  U2：MPU-6500（SPI 四线）
 *   电机    ：4 路空心杯有刷电机，AO3416 低边 N-MOSFET 开关
 *   电源    ：ME6118A33 3.3V LDO，VBAT 直接供电机
 *
 * 网络 -> GPIO 对照（U3 引脚号）
 *   PWM1 -> GPIO6  (pin 6)  -> FR 前右
 *   PWM2 -> GPIO3  (pin 3)  -> RR 后右
 *   PWM3 -> GPIO2  (pin 2)  -> RL 后左
 *   PWM4 -> GPIO8  (pin 8)  -> FL 前左
 *   MISO -> GPIO13 (pin 13) <- MPU SDO/AD0
 *   SCK  -> GPIO12 (pin 12) -> MPU SCL/SCLK
 *   MOSI -> GPIO11 (pin 11) -> MPU SDA/SDI
 *   NCS  -> GPIO10 (pin 10) -> MPU nCS
 *   ADC_1-> GPIO1  (pin 1)  <- 电池分压 R11 10K / R10 33K
 *   IO4  -> GPIO4  (pin 4)  -> ELRS/CRSF/SBUS 接口 H10 信号脚
 *   IO9  -> GPIO9  (pin 9)  -> 预留接口 H9
 *   TX/RX                -> 模块 UART0（板载 USB 串口，勿占用）
 *
 * 板上 LED1 是 3.3V 电源指示，LED2~LED5 并在四个电机两端（1K 限流），
 * 均硬接、不占 GPIO。SuperMini 模块自带的红色 LED / WS2812 接 GPIO48，
 * 可用于指示 USB 是否连接。GPIO5 / GPIO7 原理图未连接。
 */

/* ---------------- 电机（X 构型，低边 N-MOSFET 开关） ---------------- */
/* 原理图：PWMx -> Rx 47Ω -> AO3416 栅极，10K 下拉，B5819W 续流 */
#define BOARD_MOTOR_FL_GPIO     8    // PWM4
#define BOARD_MOTOR_FR_GPIO     6    // PWM1
#define BOARD_MOTOR_RL_GPIO     2    // PWM3
#define BOARD_MOTOR_RR_GPIO     3    // PWM2（GPIO3 是 strapping 脚，板上有 10K 下拉，上电安全）

// 有刷电机 PWM：20kHz 避开人耳可听频段，11 位分辨率（占空比 0~2047）
// 注意：LEDC 低速模式时钟 80MHz，20kHz 时最高只能到 11 位（80M/20k≈4000 级）；
//       13 位需要 163MHz 时钟，ESP32-S3 上做不到，写 13 会初始化失败。
#define BOARD_MOTOR_PWM_FREQ_HZ 20000
#define BOARD_MOTOR_PWM_RES_BITS 11

/* ---------------- 调试开关 ----------------
 * BOARD_PIN_SELFTEST_ENABLE ：打印引脚总表 + 读电池 ADC
 * BOARD_MOTOR_TEST_ENABLE   ：4 路电机逐个低速转动（已通过验证，默认关闭；必须取桨）
 * BOARD_IMU_TEST_ENABLE     ：4 步引导式 IMU 数据采集（平放/倾斜/俯仰/旋转）
 * BOARD_ATTITUDE_TEST_ENABLE：500Hz 互补滤波姿态输出（仅姿态显示）
 * BOARD_FLIGHT_TEST_ENABLE  ：500Hz 自稳（PID + X 构型混控），当前阶段
 */
#define BOARD_PIN_SELFTEST_ENABLE        1
#define BOARD_MOTOR_TEST_ENABLE          0
#define BOARD_MOTOR_TEST_TARGET_PERCENT  5.0f    // 最低转速；若 5% 不转，再逐步加到 8%~10%
#define BOARD_MOTOR_TEST_CYCLES          1
#define BOARD_IMU_TEST_ENABLE            0
#define BOARD_ATTITUDE_TEST_ENABLE       0
#define BOARD_FLIGHT_TEST_ENABLE         1

/* ---------------- MPU-6500（SPI） ---------------- */
#define BOARD_IMU_SPI_HOST      SPI2_HOST
#define BOARD_IMU_SPI_SCK       12
#define BOARD_IMU_SPI_MISO      13
#define BOARD_IMU_SPI_MOSI      11
#define BOARD_IMU_SPI_CS        10
#define BOARD_IMU_SPI_CLOCK_HZ  (10 * 1000 * 1000)   // 读数据时钟 10MHz（MPU-6500 上限 20MHz）
#define BOARD_IMU_INT_GPIO      (-1)                 // 原理图 INT 未连接
// WHO_AM_I(0x75)：MPU-6500=0x70 / MPU-9250=0x71 / MPU-6000、MPU-6050=0x68
#define BOARD_IMU_WHO_AM_I_MPU6500  0x70
#define BOARD_IMU_WHO_AM_I_MPU6000  0x68

/* ---------------- 状态 LED ---------------- */
// 主板 LED1 硬接 +3V3，电池和 USB 供电都会亮，软件无法关闭。
// 这里驱动的是 SuperMini 模块自带 LED（红色 LED 与 WS2812 共用 GPIO48）：
//   USB 连接 PC 时 1Hz 慢闪，仅电池供电时熄灭。
#define BOARD_LED_PIN           48
#define BOARD_LED_INVERTED      0      // 保留定义，实际由 RMT 控制 WS2812

/* ---------------- 电池电压采样（ADC_1 = GPIO1 = ADC1_CH0） ---------------- */
// 原理图：VBAT -> R11 10K -> ADC_1 -> R10 33K -> GND
// VBAT = ADC_1 * (10 + 33) / 33 ≈ ADC_1 * 1.303
#define BOARD_VBAT_ADC_PIN         1
#define BOARD_VBAT_DIV_R_TOP_KOHM    10
#define BOARD_VBAT_DIV_R_BOTTOM_KOHM 33
#define BOARD_VBAT_ADC_SAMPLES      16

/* ---------------- 遥控接收机（ELRS/CRSF/SBUS，H10 接口） ---------------- */
// H10 三针：pin1 = IO4(GPIO4) 信号，pin2 = VBAT，pin3 = GND
// 接收机 TX -> ESP32 RX，因此 GPIO4 作为 UART RX；ESP32 无需 TX
#define BOARD_RC_UART_PORT      1    // UART1
#define BOARD_RC_RX_GPIO        4
#define BOARD_RC_TX_GPIO        (-1)   // 单线只收不发
#define BOARD_RC_BAUD           420000   // CRSF/ELRS

/* ---------------- 预留接口 H9（IO9 = GPIO9） ---------------- */
#define BOARD_AUX_IO9_GPIO      9

/* ---------------- 飞行控制参数（第 5 步） ---------------- */
#define BOARD_IMU_CALIB_SAMPLES         250      // 上电静止零偏采样数（约 0.5 秒）
#define BOARD_ARM_LEVEL_ANGLE_DEG       8.0f     // 解锁允许的最大初始倾角（原 20° 太松，倾斜解锁会直接翻）
#define BOARD_SAFETY_MAX_ANGLE_DEG      60.0f    // 超过即锁电机

/* ---------------- 网页遥控（WiFi AP + HTTP） ---------------- */
// 手机连热点后浏览器打开 http://192.168.4.1
#define BOARD_WIFI_SSID                 "MiniDrone"
#define BOARD_WIFI_PASS                 "12345678"
#define BOARD_WIFI_CHANNEL              6
#define BOARD_WEB_MAX_THROTTLE_PERCENT  100.0f   // 网页油门上限（%）
#define BOARD_WEB_DEADMAN_MS            1200     // 超过这么久收不到指令就停桨（留出 WiFi 抖动余量）
#define BOARD_WEB_ARM_RAMP_PERCENT_PER_S 40.0f   // 解锁后油门爬升速率（%/s），慢一点更好微调
#define BOARD_WEB_MAX_TILT_DEG          15.0f    // 摇杆满偏对应的目标倾角（°）
#define BOARD_FLIGHT_LOG_INTERVAL_MS    1000     // 解锁时状态日志间隔（1Hz，够看趋势又不占串口）
#define BOARD_FLIGHT_IDLE_LOG_MS        5000     // 上锁时只做心跳，5 秒一行

/* 串级控制：外环角度 → 内环角速度
 * 外环把姿态误差换算成目标角速度，内环用 500Hz 的陀螺角速度做 PI，
 * 输出直接是四路电机的差速百分比。内环跑得快、抗振动，外环只负责回正。
 */
#define BOARD_ANGLE_KP                  12.0f    // 每 1° 姿态误差 → 目标角速度 °/s
#define BOARD_RATE_KP                   0.12f    // 每 1°/s 角速度误差 → 差速 %
#define BOARD_RATE_KI                   0.02f
#define BOARD_RATE_MAX_DPS              300.0f   // 外环输出的角速度目标上限
#define BOARD_PID_OUTPUT_LIMIT          20.0f    // 横滚/俯仰差速限幅

/* 偏航角速度环：目标 0，用 gyro z 抑制自旋 */
#define BOARD_YAW_RATE_KP               0.04f    // 每 1°/s 偏航角速度 → 差速 %
#define BOARD_YAW_RATE_KI               0.01f
#define BOARD_YAW_OUT_LIMIT             10.0f
#define BOARD_YAW_SIGN_DEFAULT          1        // 差速方向，错了改成 -1
