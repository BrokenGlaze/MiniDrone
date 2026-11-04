#include "attitude.h"

#include <math.h>

#define RAD_TO_DEG   57.29578f
/* 互补滤波系数：0.98 在 500Hz 下对应约 100ms 的加速度修正时间常数 */
#define COMP_ALPHA   0.98f
/* dt 保护：异常步长直接夹紧，避免一次积分跳变 */
#define DT_MIN_S     0.0005f
#define DT_MAX_S     0.020f

void attitude_init(attitude_t *att)
{
    att->roll_deg   = 0.0f;
    att->pitch_deg  = 0.0f;
    att->yaw_deg    = 0.0f;
    att->bias_dps[0] = 0.0f;
    att->bias_dps[1] = 0.0f;
    att->bias_dps[2] = 0.0f;
    att->bias_valid  = false;
}

void attitude_set_bias(attitude_t *att, const float bias_dps[3])
{
    att->bias_dps[0] = bias_dps[0];
    att->bias_dps[1] = bias_dps[1];
    att->bias_dps[2] = bias_dps[2];
    att->bias_valid  = true;
}

void attitude_update(attitude_t *att, const float accel_g[3],
                     const float gyro_dps[3], float dt_s)
{
    if (dt_s < DT_MIN_S) {
        dt_s = DT_MIN_S;
    } else if (dt_s > DT_MAX_S) {
        dt_s = DT_MAX_S;
    }

    /* 减零偏 */
    float gx = gyro_dps[0] - att->bias_dps[0];   /* 绕右轴  -> pitch */
    float gy = gyro_dps[1] - att->bias_dps[1];   /* 绕机头轴 -> roll */
    float gz = gyro_dps[2] - att->bias_dps[2];   /* 绕垂直轴 -> yaw */

    /* 加速度计直接算出的绝对角度（低频可靠、有延迟）
     * roll ：实测“右侧下沉”时 atan2(ax, az) 为负，而滚转正方向定义为右侧下沉，故取反；
     * pitch：改用 asin(ay)，避免 roll 接近 ±90° 时 az 变号导致 pitch 跳到 180°；
     *        实测“机头抬起为正”，与 asin(ay) 一致。 */
    float acc_roll = -atan2f(accel_g[0], accel_g[2]) * RAD_TO_DEG;

    float ay = accel_g[1];
    if (ay > 1.0f) {
        ay = 1.0f;
    } else if (ay < -1.0f) {
        ay = -1.0f;
    }
    float acc_pitch = asinf(ay) * RAD_TO_DEG;

    /* 陀螺积分（高频、无延迟但会漂移）与加速度角融合 */
    att->roll_deg  = COMP_ALPHA * (att->roll_deg  + gy * dt_s)
                   + (1.0f - COMP_ALPHA) * acc_roll;
    att->pitch_deg = COMP_ALPHA * (att->pitch_deg + gx * dt_s)
                   + (1.0f - COMP_ALPHA) * acc_pitch;

    /* 偏航没有磁力计，只能纯积分，会缓慢漂移 */
    att->yaw_deg += gz * dt_s;
    if (att->yaw_deg > 180.0f) {
        att->yaw_deg -= 360.0f;
    } else if (att->yaw_deg < -180.0f) {
        att->yaw_deg += 360.0f;
    }
}
