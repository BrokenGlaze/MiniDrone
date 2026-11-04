#pragma once

#include <stdbool.h>

/* 姿态解算（互补滤波，纯算法，不依赖任何硬件驱动）
 *
 * 机体系轴向（由实测数据确定，E1 Nano v1.5Y_K）：
 *   +X = 右侧，+Y = 机头前方，+Z = 机顶上方
 *
 * 角度定义：
 *   roll  ：绕机头轴（Y）旋转，正值 = 右侧下沉
 *   pitch ：绕右轴（X）旋转，正值 = 机头抬起
 *   yaw   ：绕垂直轴（Z）旋转，正值 = 从上往下看逆时针（无磁力计，会缓慢漂移）
 */

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float bias_dps[3];   /* 陀螺静态零偏（° /s） */
    bool  bias_valid;
} attitude_t;

/* 角度清零，零偏置 0 */
void attitude_init(attitude_t *att);

/* 写入陀螺零偏（° /s），上电静止时测得 */
void attitude_set_bias(attitude_t *att, const float bias_dps[3]);

/* 单步更新
 *   accel_g  : 三轴加速度（g）
 *   gyro_dps : 三轴角速度（° /s，未减零偏，内部会减）
 *   dt_s     : 距上次更新的时间（秒）
 */
void attitude_update(attitude_t *att, const float accel_g[3],
                     const float gyro_dps[3], float dt_s);
