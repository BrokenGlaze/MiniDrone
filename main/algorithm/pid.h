#pragma once

/* 通用 PID 控制器（纯算法，不依赖硬件） */

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;      /* 积分累计量 */
    float out_limit;     /* 输出限幅（对称） */
} pid_t;

void pid_init(pid_t *pid, float kp, float ki, float kd, float out_limit);

/* 清空积分历史（重新解锁/切换目标时调用） */
void pid_reset(pid_t *pid);

/* 单步计算：error = 目标 - 反馈，rate_dps 为被控量的变化速率（陀螺角速度），
 * dt_s 为步长（秒）。微分作用在测量值上（D = -kd * rate），
 * 避免对含噪的角度做差分导致输出被噪声打满。 */
float pid_update(pid_t *pid, float error, float rate_dps, float dt_s);
