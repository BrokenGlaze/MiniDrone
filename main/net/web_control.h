#pragma once

#include <stdbool.h>

/* 网页遥控（WiFi AP + HTTP）
 *
 * 手机连上 BOARD_WIFI_SSID 热点，浏览器打开 http://192.168.4.1
 *   POST /cmd    {"thr":0~65,"arm":0|1}   10Hz 发送，超过 600ms 未收到即停桨
 *   GET  /state  返回姿态、四路电机输出、电压、解锁状态
 */

typedef struct {
    float throttle;   /* 0~100 %，已按上限裁剪 */
    bool  armed;      /* 网页请求解锁 */
    bool  link_ok;    /* 指令是否新鲜（未超时） */
    float kp;         /* 外环角度增益（°/s per °） */
    float kd;         /* 内环角速度增益（% per °/s） */
    float out_limit;  /* 差速限幅（%） */
    int   yaw_sign;   /* 偏航差速方向：+1 / -1 */
    float sp_roll;    /* 目标横滚角（°），摇杆左右 */
    float sp_pitch;   /* 目标俯仰角（°），摇杆前后 */
    bool  auto_tune;  /* 自动增益守护开关 */
} rc_cmd_t;

/* 启动 WiFi AP 与 HTTP 服务（失败时仅打印日志，不阻塞飞控） */
void web_control_start(void);

/* 飞控周期调用：取最新指令；返回 false 表示没有任何有效指令 */
bool web_control_get(rc_cmd_t *out);

/* 飞控周期调用：把当前状态推给网页 */
void web_control_telemetry(float roll, float pitch, float yaw,
                           float fl, float fr, float rl, float rr,
                           float vbat, float thr, bool armed,
                           const float accel_g[3], const float gyro_dps[3]);
