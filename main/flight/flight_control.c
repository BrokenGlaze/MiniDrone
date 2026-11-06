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

/* 静止采样求陀螺零偏：带静止性校验，避免开机时被碰动导致零偏差几十 °/s */
static bool calibrate_gyro_bias(float bias[3])
{
    for (int attempt = 0; attempt < 4; attempt++) {
        float sum[3] = { 0 };
        float mn[3] = { 0 }, mx[3] = { 0 };
        uint32_t n = 0;
        mpu6500_data_t d = { 0 };

        for (int i = 0; i < BOARD_IMU_CALIB_SAMPLES; i++) {
            if (mpu6500_read(&d)) {
                for (int k = 0; k < 3; k++) {
                    if (n == 0) {
                        mn[k] = mx[k] = d.gyro_dps[k];
                    }
                    sum[k] += d.gyro_dps[k];
                    if (d.gyro_dps[k] < mn[k]) {
                        mn[k] = d.gyro_dps[k];
                    }
                    if (d.gyro_dps[k] > mx[k]) {
                        mx[k] = d.gyro_dps[k];
                    }
                }
                n++;
            }
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        if (n == 0) {
            return false;
        }

        float spread = 0.0f, max_abs = 0.0f;
        for (int k = 0; k < 3; k++) {
            bias[k] = sum[k] / (float)n;
            if (mx[k] - mn[k] > spread) {
                spread = mx[k] - mn[k];
            }
            if (fabsf(bias[k]) > max_abs) {
                max_abs = fabsf(bias[k]);
            }
        }

        if (spread < 2.0f && max_abs < 20.0f) {
            return true;
        }
        ESP_LOGW(TAG, "机体未静止（抖动 %.1f°/s，零偏 %.1f°/s），重新校准",
                 spread, max_abs);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    return true;   /* 多次仍不理想时用最后一次结果，后续静止重估会继续修正 */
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

    /* 自动增益守护 */
    bool auto_tune = false;
    float last_user_kp = -1.0f, last_user_kd = -1.0f;
    float base_angle_kp = BOARD_ANGLE_KP;
    float base_rate_kp = BOARD_RATE_KP;
    float win_min_roll = 0, win_max_roll = 0, win_min_pitch = 0, win_max_pitch = 0;
    double win_rate_sq = 0;
    uint32_t win_n = 0;
    TickType_t last_gain_tick = 0;
    TickType_t last_gain_adj = 0;
    uint32_t stable_wins = 0;

    /* 静止时自动重估陀螺零偏：开机校准时若机体被碰过，零偏会错到几十 °/s，
     * 互补滤波里只有一个很弱的加速度修正，会形成几度甚至十几度的固定偏差。
     * 解锁前只要检测到机体确实静止，就用实测均值覆盖零偏。 */
    double g_sum[3] = { 0 };
    float g_min[3] = { 0 }, g_max[3] = { 0 };
    uint32_t g_n = 0;
    bool g_init = false;

    ESP_LOGW(TAG, "等待网页解锁：|roll|、|pitch| < %.0f°", BOARD_ARM_LEVEL_ANGLE_DEG);

    while (1) {
        rc_cmd_t cmd;
        bool have_cmd = web_control_get(&cmd);
        bool want_arm = have_cmd && cmd.armed;

        /* 网页调参：只有用户真的拖动滑块才覆盖；否则保留自动守护的结果 */
        if (have_cmd) {
            if (cmd.kp != last_user_kp) {
                last_user_kp = cmd.kp;
                base_angle_kp = cmd.kp;
                s_angle_kp = cmd.kp;
                stable_wins = 0;
            }
            if (cmd.kd != last_user_kd) {
                last_user_kd = cmd.kd;
                base_rate_kp = cmd.kd;
                s_rate_roll_pid.kp = s_rate_pitch_pid.kp = cmd.kd;
                stable_wins = 0;
            }
            s_rate_roll_pid.out_limit = s_rate_pitch_pid.out_limit = cmd.out_limit;

            if (cmd.auto_tune != auto_tune) {
                auto_tune = cmd.auto_tune;
                ESP_LOGW(TAG, "自动增益守护：%s", auto_tune ? "开启" : "关闭");
            }
        }

        if (mpu6500_read(&d)) {
            read_fails = 0;

            int64_t now_us = esp_timer_get_time();
            float dt_s = (float)(now_us - last_us) * 1e-6f;
            last_us = now_us;
            attitude_update(&att, d.accel_g, d.gyro_dps, dt_s);

            /* 上锁状态下统计原始陀螺数据，用于静止时重估零偏 */
            if (!armed) {
                if (!g_init) {
                    for (int k = 0; k < 3; k++) {
                        g_min[k] = g_max[k] = d.gyro_dps[k];
                        g_sum[k] = 0.0;
                    }
                    g_init = true;
                    g_n = 0;
                }
                for (int k = 0; k < 3; k++) {
                    g_sum[k] += d.gyro_dps[k];
                    if (d.gyro_dps[k] < g_min[k]) {
                        g_min[k] = d.gyro_dps[k];
                    }
                    if (d.gyro_dps[k] > g_max[k]) {
                        g_max[k] = d.gyro_dps[k];
                    }
                }
                g_n++;
            }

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

                    /* 自动增益窗口：只统计真正在飞（油门 >15%）时的姿态波动 */
                    if (applied > 15.0f) {
                        if (win_n == 0) {
                            win_min_roll = win_max_roll = att.roll_deg;
                            win_min_pitch = win_max_pitch = att.pitch_deg;
                        } else {
                            win_min_roll = fminf(win_min_roll, att.roll_deg);
                            win_max_roll = fmaxf(win_max_roll, att.roll_deg);
                            win_min_pitch = fminf(win_min_pitch, att.pitch_deg);
                            win_max_pitch = fmaxf(win_max_pitch, att.pitch_deg);
                        }
                        win_rate_sq += (double)rate_roll * rate_roll + (double)rate_pitch * rate_pitch;
                        win_n++;
                    }

                    /* 外环：目标倾角来自网页摇杆（前后/左右），换算成目标角速度 */
                    float tgt_roll  = have_cmd ? cmd.sp_roll  : 0.0f;
                    float tgt_pitch = have_cmd ? cmd.sp_pitch : 0.0f;

                    float rate_sp_roll  = clampf(s_angle_kp * (tgt_roll  - att.roll_deg),
                                                  -BOARD_RATE_MAX_DPS, BOARD_RATE_MAX_DPS);
                    float rate_sp_pitch = clampf(s_angle_kp * (tgt_pitch - att.pitch_deg),
                                                  -BOARD_RATE_MAX_DPS, BOARD_RATE_MAX_DPS);

                    /* 内环做 PI：第三个参数传 0，pid_update 的 D 项不参与 */
                    float roll_corr  = pid_update(&s_rate_roll_pid,  rate_sp_roll  - s_rate_roll_lpf,
                                                  0.0f, dt_s);
                    float pitch_corr = pid_update(&s_rate_pitch_pid, rate_sp_pitch - s_rate_pitch_lpf,
                                                  0.0f, dt_s);
                    float yaw_corr   = pid_update(&s_yaw_pid, 0.0f - s_rate_yaw_lpf,
                                                  0.0f, dt_s);

                    /* 低油门时限幅跟着缩小：避免在地面把一侧电机顶满、直接翻倒 */
                    float corr_cap = fminf(s_rate_roll_pid.out_limit, applied * 0.6f + 2.0f);
                    roll_corr  = clampf(roll_corr,  -corr_cap, corr_cap);
                    pitch_corr = clampf(pitch_corr, -corr_cap, corr_cap);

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

        /* 自动增益守护：每秒评估一次 1 秒窗口内的姿态摆动 */
        if ((now - last_gain_tick) >= pdMS_TO_TICKS(1000)) {
            /* 上锁且确实静止时重估陀螺零偏 */
            if (!armed && g_n > 100) {
                float spread = 0.0f;
                float mean[3];
                for (int k = 0; k < 3; k++) {
                    mean[k] = (float)(g_sum[k] / (double)g_n);
                    float s = g_max[k] - g_min[k];
                    if (s > spread) {
                        spread = s;
                    }
                }
                if (spread < 2.0f) {
                    bool changed = false;
                    for (int k = 0; k < 3; k++) {
                        if (fabsf(mean[k] - bias[k]) > 5.0f) {
                            changed = true;
                        }
                    }
                    if (changed) {
                        for (int k = 0; k < 3; k++) {
                            bias[k] = mean[k];
                        }
                        attitude_set_bias(&att, bias);
                        ESP_LOGW(TAG, "静止重估零偏：%+.1f / %+.1f / %+.1f °/s",
                                 bias[0], bias[1], bias[2]);
                    }
                }
            }
            g_n = 0;
            g_init = false;

            if (auto_tune && armed && win_n > 100) {
                float pp = fmaxf(win_max_roll - win_min_roll,
                                 win_max_pitch - win_min_pitch);
                float rms = sqrtf((float)(win_rate_sq / (double)win_n));
                bool bad  = (pp > 8.0f || rms > 120.0f);
                bool good = (pp < 2.5f && rms < 40.0f);

                if (bad && (now - last_gain_adj) >= pdMS_TO_TICKS(1500)) {
                    float nk = fmaxf(4.0f, s_angle_kp * 0.94f);
                    float nr = fmaxf(0.04f, s_rate_roll_pid.kp * 0.94f);
                    if (nk < s_angle_kp || nr < s_rate_roll_pid.kp) {
                        ESP_LOGW(TAG, "自动降增益：角度Kp %.1f→%.1f，速率Kp %.3f→%.3f"
                                      "（峰峰 %.1f° RMS %.0f°/s）",
                                 s_angle_kp, nk, s_rate_roll_pid.kp, nr, pp, rms);
                        s_angle_kp = nk;
                        s_rate_roll_pid.kp = s_rate_pitch_pid.kp = nr;
                        last_gain_adj = now;
                    }
                    stable_wins = 0;
                } else if (good) {
                    if (++stable_wins >= 8 && (now - last_gain_adj) >= pdMS_TO_TICKS(1500)) {
                        float nk = fminf(base_angle_kp, s_angle_kp * 1.02f);
                        float nr = fminf(base_rate_kp, s_rate_roll_pid.kp * 1.02f);
                        if (nk > s_angle_kp || nr > s_rate_roll_pid.kp) {
                            ESP_LOGI(TAG, "自动升增益：角度Kp %.1f→%.1f，速率Kp %.3f→%.3f",
                                     s_angle_kp, nk, s_rate_roll_pid.kp, nr);
                            s_angle_kp = nk;
                            s_rate_roll_pid.kp = s_rate_pitch_pid.kp = nr;
                        }
                        stable_wins = 0;
                        last_gain_adj = now;
                    }
                } else {
                    stable_wins = 0;
                }
            }
            win_n = 0;
            win_rate_sq = 0.0;
            last_gain_tick = now;
        }

        if ((now - last_telemetry) >= pdMS_TO_TICKS(250)) {
            web_control_telemetry(att.roll_deg, att.pitch_deg, att.yaw_deg,
                                  out_fl, out_fr, out_rl, out_rr,
                                  vbat_read_voltage(), applied, armed,
                                  d.accel_g, d.gyro_dps);
            last_telemetry = now;
        }
        if ((now - last_print) >=
            pdMS_TO_TICKS(armed ? BOARD_FLIGHT_LOG_INTERVAL_MS : BOARD_FLIGHT_IDLE_LOG_MS)) {
            float vbat = vbat_read_voltage();

            ESP_LOGI(TAG, "%s | 油门 %.1f%% | roll %+6.1f° pitch %+6.1f° | "
                          "acc %+.2f/%+.2f/%+.2f g gyro %+4.0f/%+4.0f/%+4.0f | "
                          "FL %.0f FR %.0f RL %.0f RR %.0f | Y %+.0f | "
                          "Kp %.1f Rkp %.3f Lim %.0f | VBAT %.2fV",
                     armed ? "解锁" : "上锁", applied,
                     att.roll_deg, att.pitch_deg,
                     d.accel_g[0], d.accel_g[1], d.accel_g[2],
                     d.gyro_dps[0], d.gyro_dps[1], d.gyro_dps[2],
                     out_fl, out_fr, out_rl, out_rr, last_yaw_corr,
                     s_angle_kp, s_rate_roll_pid.kp, s_rate_roll_pid.out_limit, vbat);
            last_print = now;

            /* 规则提示：只在状态变化时打印，持续存在则每 5 秒重复一次 */
            uint32_t mask = 0;
            char tips[200];
            size_t off = 0;
            tips[0] = '\0';

            float acc_norm = sqrtf(d.accel_g[0] * d.accel_g[0] +
                                   d.accel_g[1] * d.accel_g[1] +
                                   d.accel_g[2] * d.accel_g[2]);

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
