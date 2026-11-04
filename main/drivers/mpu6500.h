#pragma once

#include <stdbool.h>
#include <stdint.h>

/* MPU-6500 SPI 驱动（E1 Nano v1.5Y_K 板载）
 *   SCK=GPIO12 / MISO=GPIO13 / MOSI=GPIO11 / CS=GPIO10
 * 配置：陀螺 ±2000°/s、加速度 ±8g、DLPF 41Hz、输出 500Hz
 */

typedef struct {
    int16_t accel_raw[3];   /* 原始值：±8g 量程下 4096 LSB/g */
    int16_t gyro_raw[3];    /* 原始值：±2000°/s 量程下 16.4 LSB/(°/s) */
    float   accel_g[3];     /* 换算后加速度，单位 g */
    float   gyro_dps[3];    /* 换算后角速度，单位 °/s */
} mpu6500_data_t;

/* 初始化 SPI 总线、校验 WHO_AM_I、写入量程/滤波/采样率配置 */
bool mpu6500_init(void);

/* 突发读取 accel(6B) + temp(2B) + gyro(6B)，一次 SPI 事务 */
bool mpu6500_read(mpu6500_data_t *out);
