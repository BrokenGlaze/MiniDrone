#pragma once

/* 飞行控制（第 5 步）：500Hz 自稳循环 + 网页遥控
 *
 * 流程：陀螺零偏校准 -> 由网页解锁（要求机身基本水平）-> 姿态 PID -> X 构型混控
 * 安全：|roll| 或 |pitch| 超过 60° 立即停桨且需重新上锁；
 *       网页指令断流超过 BOARD_WEB_DEADMAN_MS 自动停桨；
 *       解锁后油门从 0 按 BOARD_WEB_ARM_RAMP_PERCENT_PER_S 爬升。
 */
void flight_control_run(void);
