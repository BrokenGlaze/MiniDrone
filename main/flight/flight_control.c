#include "flight_control.h"

#include "board_config.h"
#include "attitude.h"
#include "mpu6500.h"
#include "motor.h"
#include "pid.h"
#include "vbat.h"
#include "web_control.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

static const char *TAG = "FLIGHT";

static pid_t s_rate_roll_pid;    /* 内环：角速度 PI */
static pid_t s_rate_pitch_pid;
static pid_t s_yaw_pid;          /* 偏航角速度 PI，目标 0 */
static float s_angle_kp = BOARD_ANGLE_KP;   /* 外环：角度误差 → 目标角速度 */

/* 角速度测量低通（500Hz 下约 60Hz），只做轻微去噪，不做重滤波以免相位滞后 */
static float s_rate_roll_lpf;
static float s_rate_pitch_lpf;
static float s_rate_yaw_lpf;
#define RATE_LPF_ALPHA  0.6f

static float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/* 静止采样求陀螺零偏 */
static bool calibrate_gyro_bias(float bias[3])
{
    float sum[3] = { 0 };
    uint32_t n = 0;
    mpu6500_data_t d = { 0 };

    for (int i = 0; i < BOARD_IMU_CALIB_SAMPLES; i++) {
        if (mpu6500_read(&d)) {
            for (int k = 0; k < 3; k++) {
                sum[k] += d.gyro_dps[k];
            }
            n++;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (n == 0) {
        return false;
    }
    for (int k = 0; k < 3; k++) {
        bias[k] = sum[k] / (float)n;
    }
    return true;
}

/* X 构型混控
 *   roll > 0（右侧下沉）：右侧 FR/RR 加速
 *   pitch > 0（机头抬起）：尾部 RL/RR 加速
 *   yaw：对角两组反向差速，ysign 决定哪一组加速
 */
static void mixer_apply(float throttle, float roll_corr, float pitch_corr,
                        float yaw_corr, int ysign,
                        float *out_fl, float *out_fr, float *out_rl, float *out_rr)
{
    float y = yaw_corr * (float)ysign;

    *out_fl = clampf(throttle + roll_corr + pitch_corr + y, 0.0f, 100.0f);
    *out_fr = clampf(throttle - roll_corr + pitch_corr - y, 0.0f, 100.0f);
    *out_rl = clampf(throttle + roll_corr - pitch_corr - y, 0.0f, 100.0f);
    *out_rr = clampf(throttle - roll_corr - pitch_corr + y, 0.0f, 100.0f);

    motor_set_percent(MOTOR_FL, *out_fl);
    motor_set_percent(MOTOR_FR, *out_fr);
    motor_set_percent(MOTOR_RL, *out_rl);
    motor_set_percent(MOTOR_RR, *out_rr);
}

/* 追加提示文本，返回新的写指针位置（自动防越界） */
static size_t tip_append(char *buf, size_t size, size_t off, const char *fmt, ...)
{
    if (off >= size) {
        return size;
    }
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + off, size - off, fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return off;
    }
    off += (size_t)n;
    return off > size ? size : off;
}

void flight_control_run(void)
{
    if (!mpu6500_init()) {
        ESP_LOGE(TAG, "MPU-6500 初始化失败，飞行控制无法启动");
        return;
    }
    vbat_init();

    ESP_LOGW(TAG, "零偏校准：请保持机身静止平放，2 秒后采样");
    vTaskDelay(pdMS_TO_TICKS(2000));

    float bias[3];
    if (!calibrate_gyro_bias(bias)) {
        ESP_LOGE(TAG, "零偏校准失败：IMU 无数据");
        return;
    }
    ESP_LOGI(TAG, "零偏 %+.2f / %+.2f / %+.2f °/s", bias[0], bias[1], bias[2]);

    attitude_t att;
    attitude_init(&att);
    attitude_set_bias(&att, bias);

    motor_init();
    motor_stop_all();

    pid_init(&s_rate_roll_pid, BOARD_RATE_KP, BOARD_RATE_KI,
             0.0f, BOARD_PID_OUTPUT_LIMIT);
    pid_init(&s_rate_pitch_pid, BOARD_RATE_KP, BOARD_RATE_KI,
             0.0f, BOARD_PID_OUTPUT_LIMIT);
    pid_init(&s_yaw_pid, BOARD_YAW_RATE_KP, BOARD_YAW_RATE_KI,
             0.0f, BOARD_YAW_OUT_LIMIT);

    int64_t last_us = esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_print = last_wake;
    TickType_t last_telemetry = last_wake;

    mpu6500_data_t d = { 0 };
    uint32_t read_fails = 0;

    bool armed = false;
    bool need_release = false;   /* 失联或大角度保护后，必须网页先上锁才能再解锁 */
    float applied = 0.0f;        /* 实际输出油门，带爬升斜坡 */
    float out_fl = 0, out_fr = 0, out_rl = 0, out_rr = 0;
    float last_roll_corr = 0.0f, last_pitch_corr = 0.0f, last_yaw_corr = 0.0f;
    uint32_t last_tips_mask = 0;
    TickType_t last_tips_log = 0;

    ESP_LOGW(TAG, "等待网页解锁：|roll|、|pitch| < %.0f°", BOARD_ARM_LEVEL_ANGLE_DEG);

    while (1) {
        rc_cmd_t cmd;
        bool have_cmd = web_control_get(&cmd);
        bool want_arm = have_cmd && cmd.armed;

        /* 网页实时调参：kp=外环角度增益，kd=内环角速度增益，立即生效 */
        if (have_cmd) {
            s_angle_kp = cmd.kp;
            s_rate_roll_pid.kp  = s_rate_pitch_pid.kp  = cmd.kd;
            s_rate_roll_pid.out_limit = s_rate_pitch_pid.out_limit = cmd.out_limit;
        }

        if (mpu6500_read(&d)) {
            read_fails = 0;

            int64_t now_us = esp_timer_get_time();
            float dt_s = (float)(now_us - last_us) * 1e-6f;
            last_us = now_us;
            attitude_update(&att, d.accel_g, d.gyro_dps, dt_s);

            bool safety_trip = fabsf(att.roll_deg) > BOARD_SAFETY_MAX_ANGLE_DEG ||
                               fabsf(att.pitch_deg) > BOARD_SAFETY_MAX_ANGLE_DEG;

            if (safety_trip) {
                if (armed) {
                    ESP_LOGE(TAG, "大角度保护：roll %.1f° pitch %.1f° 超限，已停桨（需先上锁再解锁）",
                             att.roll_deg, att.pitch_deg);
                }
                armed = false;
                need_release = true;
                applied = 0.0f;
                motor_stop_all();
            } else if (!want_arm) {
                if (armed) {
                    ESP_LOGW(TAG, "已上锁：%s", have_cmd ? "网页上锁" : "指令失联");
                    motor_stop_all();
                }
                armed = false;
                applied = 0.0f;
                out_fl = out_fr = out_rl = out_rr = 0.0f;
                /* 失联导致的停桨必须重新上锁再解锁，避免链路恢复后突然起转 */
                need_release = !have_cmd;
            } else if (!armed && !need_release &&
                       fabsf(att.roll_deg) < BOARD_ARM_LEVEL_ANGLE_DEG &&
                       fabsf(att.pitch_deg) < BOARD_ARM_LEVEL_ANGLE_DEG) {
                armed = true;
                applied = 0.0f;
                s_rate_roll_lpf = 0.0f;
                s_rate_pitch_lpf = 0.0f;
                s_rate_yaw_lpf = 0.0f;
                pid_reset(&s_rate_roll_pid);
                pid_reset(&s_rate_pitch_pid);
                pid_reset(&s_yaw_pid);
                ESP_LOGW(TAG, "解锁成功：等待油门（限 %.0f%%）", BOARD_WEB_MAX_THROTTLE_PERCENT);
            }

            if (armed) {
                /* 油门爬升：低速到目标，下降则立即跟随，避免突然起转 */
                float target = cmd.throttle;
                if (target > applied) {
                    applied += BOARD_WEB_ARM_RAMP_PERCENT_PER_S * dt_s;
                    if (applied > target) {
                        applied = target;
                    }
                } else {
                    applied = target;
                }

                if (applied < 0.5f) {
                    /* 油门为 0 时彻底停桨：否则 PID 差速会把某一路单独推到几 % 空转 */
                    if (out_fl != 0.0f || out_fr != 0.0f || out_rl != 0.0f || out_rr != 0.0f) {
                        out_fl = out_fr = out_rl = out_rr = 0.0f;
                        motor_stop_all();
                    }
                } else {
                    /* 串级控制：外环角度 → 目标角速度，内环用陀螺角速度做 PI */
                    float rate_roll  = d.gyro_dps[1] - bias[1];
                    float rate_pitch = d.gyro_dps[0] - bias[0];
                    float rate_yaw   = d.gyro_dps[2] - bias[2];

                    s_rate_roll_lpf  += RATE_LPF_ALPHA * (rate_roll  - s_rate_roll_lpf);
                    s_rate_pitch_lpf += RATE_LPF_ALPHA * (rate_pitch - s_rate_pitch_lpf);
                    s_rate_yaw_lpf   += RATE_LPF_ALPHA * (rate_yaw   - s_rate_yaw_lpf);

                    float sp_roll  = clampf(s_angle_kp * (0.0f - att.roll_deg),
                                            -BOARD_RATE_MAX_DPS, BOARD_RATE_MAX_DPS);
                    float sp_pitch = clampf(s_angle_kp * (0.0f - att.pitch_deg),
                                            -BOARD_RATE_MAX_DPS, BOARD_RATE_MAX_DPS);

                    /* 内环做 PI：第三个参数传 0，pid_update 的 D 项不参与 */
                    float roll_corr  = pid_update(&s_rate_roll_pid,  sp_roll  - s_rate_roll_lpf,
                                                  0.0f, dt_s);
                    float pitch_corr = pid_update(&s_rate_pitch_pid, sp_pitch - s_rate_pitch_lpf,
                                                  0.0f, dt_s);
                    float yaw_corr   = pid_update(&s_yaw_pid, 0.0f - s_rate_yaw_lpf,
                                                  0.0f, dt_s);

                    last_roll_corr = roll_corr;
                    last_pitch_corr = pitch_corr;
                    last_yaw_corr = yaw_corr;

                    int ysign = have_cmd ? cmd.yaw_sign : BOARD_YAW_SIGN_DEFAULT;
                    mixer_apply(applied, roll_corr, pitch_corr, yaw_corr, ysign,
                                &out_fl, &out_fr, &out_rl, &out_rr);
                }
            } else {
                out_fl = out_fr = out_rl = out_rr = 0.0f;
            }
        } else if (++read_fails > 5) {
            motor_stop_all();
            armed = false;
            applied = 0.0f;
            out_fl = out_fr = out_rl = out_rr = 0.0f;
            need_release = true;
        }

        TickType_t now = xTaskGetTickCount();
        if ((now - last_telemetry) >= pdMS_TO_TICKS(250)) {
            web_control_telemetry(att.roll_deg, att.pitch_deg, att.yaw_deg,
                                  out_fl, out_fr, out_rl, out_rr,
                                  vbat_read_voltage(), applied, armed,
                                  d.accel_g, d.gyro_dps);
            last_telemetry = now;
        }
        if ((now - last_print) >=
            pdMS_TO_TICKS(armed ? BOARD_FLIGHT_LOG_INTERVAL_MS : BOARD_FLIGHT_IDLE_LOG_MS)) {
            ESP_LOGI(TAG, "%s | 油门 %.1f%% | roll %+6.1f° pitch %+6.1f° | "
                          "acc %+.2f/%+.2f/%+.2f g gyro %+4.0f/%+4.0f/%+4.0f | "
                          "FL %.0f FR %.0f RL %.0f RR %.0f | Y %+.0f | "
                          "Kp %.1f Rkp %.3f Lim %.0f",
                     armed ? "解锁" : "上锁", applied,
                     att.roll_deg, att.pitch_deg,
                     d.accel_g[0], d.accel_g[1], d.accel_g[2],
                     d.gyro_dps[0], d.gyro_dps[1], d.gyro_dps[2],
                     out_fl, out_fr, out_rl, out_rr, last_yaw_corr,
                     s_angle_kp, s_rate_roll_pid.kp, s_rate_roll_pid.out_limit);
            last_print = now;

            /* 规则提示：只在状态变化时打印，持续存在则每 5 秒重复一次 */
            uint32_t mask = 0;
            char tips[200];
            size_t off = 0;
            tips[0] = '\0';

            float acc_norm = sqrtf(d.accel_g[0] * d.accel_g[0] +
                                   d.accel_g[1] * d.accel_g[1] +
                                   d.accel_g[2] * d.accel_g[2]);
            float vbat = vbat_read_voltage();

            if (armed && fabsf(d.gyro_dps[2]) > 40.0f) {
                mask |= 1u << 0;
                off = tip_append(tips, sizeof(tips), off,
                                 "偏航自旋 %.0f°/s，先在网页切换偏航方向(ysign)；",
                                 fabsf(d.gyro_dps[2]));
            }
            if (fabsf(acc_norm - 1.0f) > 0.12f) {
                mask |= 1u << 1;
                off = tip_append(tips, sizeof(tips), off,
                                 "振动偏大 |acc|=%.2f g，查桨叶平衡/螺丝；", acc_norm);
            }
            if (vbat > 0.5f && vbat < 3.5f) {
                mask |= 1u << 2;
                off = tip_append(tips, sizeof(tips), off,
                                 "电池 %.2fV 偏低，推力裕度不足；", vbat);
            }
            if (armed && fmaxf(fabsf(att.roll_deg), fabsf(att.pitch_deg)) > 8.0f) {
                mask |= 1u << 3;
                off = tip_append(tips, sizeof(tips), off,
                                 "持续倾斜 roll %.0f pitch %.0f，查重心/推力；",
                                 att.roll_deg, att.pitch_deg);
            }
            if (armed && applied > 20.0f &&
                (fabsf(last_roll_corr) >= s_rate_roll_pid.out_limit * 0.95f ||
                 fabsf(last_pitch_corr) >= s_rate_pitch_pid.out_limit * 0.95f)) {
                mask |= 1u << 4;
                off = tip_append(tips, sizeof(tips), off,
                                 "修正已饱和，可能在振荡：降 Kp 或降限幅；");
            }

            if (mask && (mask != last_tips_mask ||
                         (now - last_tips_log) >= pdMS_TO_TICKS(5000))) {
                ESP_LOGW(TAG, "提示：%s", tips);
                last_tips_log = now;
            }
            last_tips_mask = mask;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
    }
}
