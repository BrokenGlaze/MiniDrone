#include "mpu6500.h"

#include "board_config.h"

#include "driver/spi_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MPU6500";

/* 寄存器（MPU-6500，与 MPU-6050 的基础寄存器地址一致） */
#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_USER_CTRL       0x6A
#define REG_WHO_AM_I        0x75

#define SPI_READ_FLAG       0x80

/* 配置值 */
#define CFG_GYRO_FS_2000DPS 0x18   /* GYRO_CONFIG: FS_SEL=3 -> ±2000°/s */
#define CFG_ACCEL_FS_8G     0x10   /* ACCEL_CONFIG: AFS_SEL=2 -> ±8g */
#define CFG_DLPF_41HZ       0x03   /* CONFIG / ACCEL_CONFIG2：DLPF 41Hz */
#define CFG_SMPLRT_DIV_500  0x01   /* DLPF 使能时陀螺输出 1kHz，(1+1) 分频 -> 500Hz */
#define CFG_PWR_PLL_XGYRO   0x01   /* 时钟源选 X 轴陀螺 PLL */

/* 灵敏度 */
#define GYRO_LSB_PER_DPS    16.4f
#define ACCEL_LSB_PER_G     4096.0f

#define SPI_CONFIG_CLOCK_HZ (1 * 1000 * 1000)   /* 配置阶段 1MHz */
#define SPI_READ_CLOCK_HZ   BOARD_IMU_SPI_CLOCK_HZ

static spi_device_handle_t s_dev = NULL;
static bool s_ready = false;

static bool spi_add_device(uint32_t clock_hz)
{
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = (int)clock_hz,
        .mode           = 0,
        .spics_io_num   = BOARD_IMU_SPI_CS,
        .queue_size     = 1,
    };
    return spi_bus_add_device(BOARD_IMU_SPI_HOST, &dev_cfg, &s_dev) == ESP_OK;
}

static bool write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { reg, value };
    spi_transaction_t trans = {
        .length    = 16,
        .tx_buffer = tx,
    };
    return spi_device_polling_transmit(s_dev, &trans) == ESP_OK;
}

static bool read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    uint8_t tx[1 + 16] = { (uint8_t)(SPI_READ_FLAG | reg) };
    uint8_t rx[1 + 16] = { 0 };
    if (len > 16) {
        return false;
    }

    spi_transaction_t trans = {
        .length    = (uint32_t)(8 * (len + 1)),
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    if (spi_device_polling_transmit(s_dev, &trans) != ESP_OK) {
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        buf[i] = rx[i + 1];
    }
    return true;
}

bool mpu6500_init(void)
{
    if (s_ready) {
        return true;
    }
    if (BOARD_IMU_SPI_SCK < 0 || BOARD_IMU_SPI_MISO < 0 ||
        BOARD_IMU_SPI_MOSI < 0 || BOARD_IMU_SPI_CS < 0) {
        ESP_LOGE(TAG, "SPI 引脚未配置");
        return false;
    }

    spi_bus_config_t bus_cfg = {
        .mosi_io_num     = BOARD_IMU_SPI_MOSI,
        .miso_io_num     = BOARD_IMU_SPI_MISO,
        .sclk_io_num     = BOARD_IMU_SPI_SCK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 16,
    };
    esp_err_t err = spi_bus_initialize(BOARD_IMU_SPI_HOST, &bus_cfg, SPI_DMA_DISABLED);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI 总线初始化失败: %s", esp_err_to_name(err));
        return false;
    }

    /* 配置阶段用 1MHz，先确认芯片在位 */
    if (!spi_add_device(SPI_CONFIG_CLOCK_HZ)) {
        ESP_LOGE(TAG, "SPI 设备添加失败");
        spi_bus_free(BOARD_IMU_SPI_HOST);
        return false;
    }

    uint8_t who = 0;
    if (!read_regs(REG_WHO_AM_I, &who, 1)) {
        ESP_LOGE(TAG, "读取 WHO_AM_I 失败");
        goto fail;
    }
    if (who != BOARD_IMU_WHO_AM_I_MPU6500) {
        ESP_LOGE(TAG, "WHO_AM_I=0x%02X，不是 MPU-6500（应为 0x%02X）",
                 who, BOARD_IMU_WHO_AM_I_MPU6500);
        goto fail;
    }
    ESP_LOGI(TAG, "WHO_AM_I=0x%02X，MPU-6500 在位", who);

    /* 软复位 -> 等待内部寄存器恢复 */
    if (!write_reg(REG_PWR_MGMT_1, 0x80)) {
        goto fail;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    if (!write_reg(REG_PWR_MGMT_1, CFG_PWR_PLL_XGYRO)) {
        goto fail;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    /* 该板只用 SPI，关闭 I2C 接口避免干扰 */
    write_reg(REG_USER_CTRL, 0x10);

    /* 采样率、滤波、量程 */
    if (!write_reg(REG_SMPLRT_DIV, CFG_SMPLRT_DIV_500) ||
        !write_reg(REG_CONFIG, CFG_DLPF_41HZ) ||
        !write_reg(REG_ACCEL_CONFIG2, CFG_DLPF_41HZ) ||
        !write_reg(REG_GYRO_CONFIG, CFG_GYRO_FS_2000DPS) ||
        !write_reg(REG_ACCEL_CONFIG, CFG_ACCEL_FS_8G)) {
        ESP_LOGE(TAG, "寄存器配置写入失败");
        goto fail;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    /* 读取阶段切到高速时钟 */
    spi_bus_remove_device(s_dev);
    s_dev = NULL;
    if (!spi_add_device(SPI_READ_CLOCK_HZ)) {
        ESP_LOGE(TAG, "SPI 设备（高速）添加失败");
        spi_bus_free(BOARD_IMU_SPI_HOST);
        return false;
    }

    s_ready = true;
    ESP_LOGI(TAG, "初始化完成：±2000°/s，±8g，DLPF 41Hz，采样 500Hz，SPI %d MHz",
             SPI_READ_CLOCK_HZ / 1000000);
    return true;

fail:
    spi_bus_remove_device(s_dev);
    s_dev = NULL;
    spi_bus_free(BOARD_IMU_SPI_HOST);
    return false;
}

bool mpu6500_read(mpu6500_data_t *out)
{
    if (!s_ready || out == NULL) {
        return false;
    }

    /* 0x3B..0x48：accel x/y/z(6) + temp(2) + gyro x/y/z(6)，共 14 字节 */
    uint8_t buf[14] = { 0 };
    if (!read_regs(REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
        return false;
    }

    for (int i = 0; i < 3; i++) {
        out->accel_raw[i] = (int16_t)((buf[i * 2] << 8) | buf[i * 2 + 1]);
        out->gyro_raw[i]  = (int16_t)((buf[8 + i * 2] << 8) | buf[8 + i * 2 + 1]);
        out->accel_g[i]   = (float)out->accel_raw[i] / ACCEL_LSB_PER_G;
        out->gyro_dps[i]  = (float)out->gyro_raw[i] / GYRO_LSB_PER_DPS;
    }
    return true;
}
