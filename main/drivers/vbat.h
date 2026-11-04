#pragma once

#include <stdbool.h>

/* 电池电压采样（ADC_1 = GPIO1，R11 10K / R10 33K 分压） */

bool  vbat_init(void);

/* 返回 VBAT 电压（V），失败返回 -1 */
float vbat_read_voltage(void);

/* 返回最近一次采样的 ADC 原始值，便于调试 */
int   vbat_last_raw(void);
