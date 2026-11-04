#include "pid.h"

void pid_init(pid_t *pid, float kp, float ki, float kd, float out_limit)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->out_limit = out_limit;
}

void pid_reset(pid_t *pid)
{
    pid->integral = 0.0f;
}

float pid_update(pid_t *pid, float error, float rate_dps, float dt_s)
{
    if (dt_s <= 0.0f) {
        return 0.0f;
    }

    /* 积分项 + 抗饱和：积分贡献不得超过输出限幅 */
    pid->integral += error * dt_s;
    float i_term = 0.0f;
    if (pid->ki != 0.0f) {
        i_term = pid->ki * pid->integral;
        if (i_term > pid->out_limit) {
            i_term = pid->out_limit;
            pid->integral = pid->out_limit / pid->ki;
        } else if (i_term < -pid->out_limit) {
            i_term = -pid->out_limit;
            pid->integral = -pid->out_limit / pid->ki;
        }
    }

    /* 微分作用在测量值上：误差 e = 目标 - 角度，target 恒为 0 时
     * de/dt = -d(角度)/dt，而 d(角度)/dt 正是陀螺角速度 rate_dps */
    float d_term = -pid->kd * rate_dps;

    float out = pid->kp * error + i_term + d_term;
    if (out > pid->out_limit) {
        out = pid->out_limit;
    } else if (out < -pid->out_limit) {
        out = -pid->out_limit;
    }
    return out;
}
