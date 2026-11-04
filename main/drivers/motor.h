#pragma once

/* 有刷电机 PWM 驱动（LEDC + 低边 N-MOSFET 开关）
 *
 * 原理图已确认的电机（PWMx -> GPIOx）：
 *   MOTOR_FL = PWM4 = GPIO8（前左）
 *   MOTOR_FR = PWM1 = GPIO6（前右）
 *   MOTOR_RL = PWM3 = GPIO2（后左）
 *   MOTOR_RR = PWM2 = GPIO3（后右）
 * 任一通道在 board_config.h 中为 -1 时，本驱动自动跳过该通道。
 */

typedef enum {
    MOTOR_RL = 0,   /* 后左：PWM3 / GPIO2 */
    MOTOR_RR,       /* 后右：PWM2 / GPIO3 */
    MOTOR_FR,       /* 前右：PWM1 / GPIO6 */
    MOTOR_FL,       /* 前左：PWM4 / GPIO8 */
    MOTOR_COUNT
} motor_id_t;

/* 初始化已配置的电机通道，上电占空比固定为 0（电机不转） */
void motor_init(void);

/* 设置占空比百分比 0.0 ~ 100.0，未配置的通道直接忽略 */
void motor_set_percent(motor_id_t id, float percent);

/* 所有已配置通道立即输出 0 */
void motor_stop_all(void);

/* 返回通道对应的 GPIO，-1 表示未配置 */
int motor_get_gpio(motor_id_t id);

/* 返回通道名称，如 "FL 前左" */
const char *motor_name(motor_id_t id);
