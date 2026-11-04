/*
 * MiniDrone 主程序入口
 *
 * 当前阶段：第 3 步 MPU-6500 驱动（引脚已全部验证通过）
 *   1) 打印完整引脚总表
 *   2) 读电池 ADC（确认 ADC_1 / GPIO1 分压通路）
 *   3) MPU-6500 初始化 + 500Hz 采样，1Hz 打印 accel / gyro
 *   4) 4 路电机逐个低速转动（默认关闭，需重新验证时打开）
 *
 * 后续步骤将在此处依次加入：姿态解算、PID 与混控
 */

#include "board_config.h"
#include "led.h"
#include "vbat.h"

#if BOARD_MOTOR_TEST_ENABLE
#include "motor.h"
#endif
#if BOARD_IMU_TEST_ENABLE
#include "mpu6500.h"
#endif
#if BOARD_ATTITUDE_TEST_ENABLE
#include "attitude.h"
#include "mpu6500.h"
#endif
#if BOARD_FLIGHT_TEST_ENABLE
#include "flight_control.h"
#include "web_control.h"
#endif

#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>

static const char *TAG = "MINIDRONE";

/* 复位原因：区分上电 / 掉电复位(brownout) / 看门狗 / 软件复位 */
static const char *reset_reason_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:  return "上电复位";
    case ESP_RST_BROWNOUT: return "欠压复位（电源被拉塌，通常是电池电量不足）";
    case ESP_RST_SW:       return "软件复位";
    case ESP_RST_PANIC:    return "异常复位（panic）";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "看门狗复位";
    case ESP_RST_EXT:      return "外部复位";
    default:               return "其他";
    }
}


#if BOARD_PIN_SELFTEST_ENABLE
static void pin_table_log(void)
{
    ESP_LOGI(TAG, "引脚总表（依据原理图 E1 Nano v1.5Y_K）");
    ESP_LOGI(TAG, "  电机 FL : PWM4 -> GPIO%d", BOARD_MOTOR_FL_GPIO);
    ESP_LOGI(TAG, "  电机 FR : PWM1 -> GPIO%d", BOARD_MOTOR_FR_GPIO);
    ESP_LOGI(TAG, "  电机 RL : PWM3 -> GPIO%d", BOARD_MOTOR_RL_GPIO);
    ESP_LOGI(TAG, "  电机 RR : PWM2 -> GPIO%d", BOARD_MOTOR_RR_GPIO);
    ESP_LOGI(TAG, "  IMU SCK : GPIO%d", BOARD_IMU_SPI_SCK);
    ESP_LOGI(TAG, "  IMU MISO: GPIO%d", BOARD_IMU_SPI_MISO);
    ESP_LOGI(TAG, "  IMU MOSI: GPIO%d", BOARD_IMU_SPI_MOSI);
    ESP_LOGI(TAG, "  IMU CS  : GPIO%d", BOARD_IMU_SPI_CS);
    ESP_LOGI(TAG, "  电池 ADC: GPIO%d（R%d/R%d 分压）", BOARD_VBAT_ADC_PIN,
             BOARD_VBAT_DIV_R_TOP_KOHM, BOARD_VBAT_DIV_R_BOTTOM_KOHM);
    ESP_LOGI(TAG, "  遥控 RX : GPIO%d（ELRS/CRSF，待接接收机后验证）", BOARD_RC_RX_GPIO);
    ESP_LOGI(TAG, "  预留 IO9: GPIO%d", BOARD_AUX_IO9_GPIO);
}

/* ADC_1 验证：读电池电压（未接电池时为 0） */
static void vbat_pin_check(void)
{
    if (!vbat_init()) {
        ESP_LOGE(TAG, "ADC 单元初始化失败");
        return;
    }
    ESP_LOGI(TAG, "电池 ADC 验证：raw=%d，VBAT≈%.2fV（未接电池则为 0）",
             vbat_last_raw(), vbat_read_voltage());
}
#endif

#if BOARD_MOTOR_TEST_ENABLE
/* 4 路电机逐个低速转动：确认 PWMx 与实物电机位置的对应关系 */
static void motor_pin_test(void)
{
    static const motor_id_t order[] = { MOTOR_FL, MOTOR_FR, MOTOR_RL, MOTOR_RR };

    motor_init();
    motor_stop_all();

    ESP_LOGW(TAG, "引脚验证：4 路电机逐个转动（必须取下桨叶，电机可自由空转）");
    ESP_LOGW(TAG, "顺序 FL(GPIO%d) -> FR(GPIO%d) -> RL(GPIO%d) -> RR(GPIO%d)",
             BOARD_MOTOR_FL_GPIO, BOARD_MOTOR_FR_GPIO, BOARD_MOTOR_RL_GPIO, BOARD_MOTOR_RR_GPIO);
    ESP_LOGW(TAG, "3 秒后开始，拔电即可中止");

    for (int sec = 3; sec > 0; sec--) {
        ESP_LOGI(TAG, "倒计时 %d ...", sec);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    for (unsigned i = 0; i < sizeof(order) / sizeof(order[0]); i++) {
        motor_id_t id = order[i];
        int gpio = motor_get_gpio(id);
        if (gpio < 0) {
            ESP_LOGW(TAG, "%s 未配置引脚，跳过", motor_name(id));
            continue;
        }

        ESP_LOGI(TAG, "转动 %s（GPIO%d）：缓慢升速到 %.0f%%",
                 motor_name(id), gpio, BOARD_MOTOR_TEST_TARGET_PERCENT);

        /* 每 100ms 加 0.2%（约 2%/秒），5% 约 2.5 秒升到，便于看清起转点 */
        for (float pct = 0.0f; pct < BOARD_MOTOR_TEST_TARGET_PERCENT; pct += 0.2f) {
            motor_set_percent(id, pct);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        motor_set_percent(id, BOARD_MOTOR_TEST_TARGET_PERCENT);

        ESP_LOGI(TAG, "保持 1 秒");
        vTaskDelay(pdMS_TO_TICKS(1000));

        motor_set_percent(id, 0.0f);
        ESP_LOGI(TAG, "已停止，等待 2 秒");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    motor_stop_all();
    ESP_LOGI(TAG, "四路电机测试结束，已全部停止");
}
#endif

#if BOARD_IMU_TEST_ENABLE
/* 第 3 步：分步引导式姿态验证
 * 每步：提示动作 -> 准备 3 秒 -> 记录 3 秒 -> 输出该步均值
 * 结束后打印一段可直接复制的汇总
 */
typedef struct {
    const char *name;
    const char *hint;
    float accel_mean[3];   /* g */
    float gyro_mean[3];    /* °/s */
    float gyro_peak[3];    /* °/s，绝对值峰值 */
    float roll_deg;
    float pitch_deg;
    uint32_t samples;
} imu_stage_result_t;

#define IMU_STAGE_COUNT 4
#define IMU_STAGE_SECONDS 3

static bool imu_capture_stage(int step, imu_stage_result_t *r)
{
    ESP_LOGW(TAG, "---- 第 %d/%d 步：%s ----", step, IMU_STAGE_COUNT, r->name);
    ESP_LOGI(TAG, "动作要求：%s", r->hint);

    for (int s = IMU_STAGE_SECONDS; s > 0; s--) {
        ESP_LOGI(TAG, "准备 %d ...", s);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "开始记录 %d 秒", IMU_STAGE_SECONDS);

    float acc_sum[3] = { 0 };
    float gyro_sum[3] = { 0 };
    float gyro_peak[3] = { 0 };
    uint32_t n = 0;

    TickType_t t0 = xTaskGetTickCount();
    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(IMU_STAGE_SECONDS * 1000)) {
        mpu6500_data_t d;
        if (mpu6500_read(&d)) {
            for (int i = 0; i < 3; i++) {
                acc_sum[i] += d.accel_g[i];
                gyro_sum[i] += d.gyro_dps[i];
                float a = fabsf(d.gyro_dps[i]);
                if (a > gyro_peak[i]) {
                    gyro_peak[i] = a;
                }
            }
            n++;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    if (n == 0) {
        ESP_LOGE(TAG, "本步没有采样成功");
        return false;
    }

    for (int i = 0; i < 3; i++) {
        r->accel_mean[i] = acc_sum[i] / (float)n;
        r->gyro_mean[i]  = gyro_sum[i] / (float)n;
        r->gyro_peak[i]  = gyro_peak[i];
    }
    r->samples = n;

    r->roll_deg  = atan2f(r->accel_mean[1], r->accel_mean[2]) * 57.2958f;
    r->pitch_deg = atan2f(-r->accel_mean[0],
                          sqrtf(r->accel_mean[1] * r->accel_mean[1] +
                                r->accel_mean[2] * r->accel_mean[2])) * 57.2958f;

    ESP_LOGI(TAG, "记录完成（%lu 个样本）", (unsigned long)n);
    ESP_LOGI(TAG, "accel %.3f / %.3f / %.3f g，roll %+.1f° pitch %+.1f°",
             r->accel_mean[0], r->accel_mean[1], r->accel_mean[2],
             r->roll_deg, r->pitch_deg);
    ESP_LOGI(TAG, "gyro  %.1f / %.1f / %.1f °/s，峰值 %.0f / %.0f / %.0f °/s",
             r->gyro_mean[0], r->gyro_mean[1], r->gyro_mean[2],
             r->gyro_peak[0], r->gyro_peak[1], r->gyro_peak[2]);
    return true;
}

static void imu_guided_test(void)
{
    if (!mpu6500_init()) {
        ESP_LOGE(TAG, "MPU-6500 初始化失败，无法进行姿态验证");
        return;
    }

    static const struct {
        const char *name;
        const char *hint;
    } steps[IMU_STAGE_COUNT] = {
        { "平放静止", "机身水平放稳在桌面，手离开，不要碰" },
        { "向左倾斜", "左侧机身抬起 30~45°，保持不动" },
        { "向前低头", "机头朝下倾斜 30~45°，保持不动" },
        { "绕垂直轴旋转", "在水平面内快速转 2~3 圈（像打转）" },
    };

    ESP_LOGW(TAG, "姿态验证开始：共 %d 步，每步准备 %d 秒 + 记录 %d 秒",
             IMU_STAGE_COUNT, IMU_STAGE_SECONDS, IMU_STAGE_SECONDS);

    imu_stage_result_t result[IMU_STAGE_COUNT];
    for (int i = 0; i < IMU_STAGE_COUNT; i++) {
        result[i].name = steps[i].name;
        result[i].hint = steps[i].hint;
        if (!imu_capture_stage(i + 1, &result[i])) {
            ESP_LOGE(TAG, "第 %d 步失败，验证中止", i + 1);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_LOGW(TAG, "========== 验证结果（把下面 4 行发我） ==========");
    for (int i = 0; i < IMU_STAGE_COUNT; i++) {
        ESP_LOGW(TAG, "S%d %s | accel=%+.3f,%+.3f,%+.3f g | roll=%+.1f pitch=%+.1f | "
                      "gyro=%+.1f,%+.1f,%+.1f | peak=%.0f,%.0f,%.0f | n=%lu",
                 i + 1, result[i].name,
                 result[i].accel_mean[0], result[i].accel_mean[1], result[i].accel_mean[2],
                 result[i].roll_deg, result[i].pitch_deg,
                 result[i].gyro_mean[0], result[i].gyro_mean[1], result[i].gyro_mean[2],
                 result[i].gyro_peak[0], result[i].gyro_peak[1], result[i].gyro_peak[2],
                 (unsigned long)result[i].samples);
    }
    ESP_LOGW(TAG, "==================================================");
    ESP_LOGI(TAG, "S1 的 gyro 均值就是静态零偏，第 4 步姿态解算会先减掉它");
}
#endif

#if BOARD_ATTITUDE_TEST_ENABLE
/* 第 4 步：互补滤波姿态解算
 * 上电先静止校准陀螺零偏，然后 500Hz 更新，1Hz 打印 roll / pitch / yaw
 */
static void attitude_test(void)
{
    if (!mpu6500_init()) {
        ESP_LOGE(TAG, "MPU-6500 初始化失败，姿态解算无法启动");
        return;
    }

    ESP_LOGW(TAG, "零偏校准：请保持机体静止平放，2 秒后采样 0.5 秒");
    vTaskDelay(pdMS_TO_TICKS(2000));

    float bias_sum[3] = { 0 };
    uint32_t n = 0;
    mpu6500_data_t d = { 0 };

    for (int i = 0; i < 250; i++) {
        if (mpu6500_read(&d)) {
            for (int k = 0; k < 3; k++) {
                bias_sum[k] += d.gyro_dps[k];
            }
            n++;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (n == 0) {
        ESP_LOGE(TAG, "零偏校准失败：没有采样成功");
        return;
    }

    float bias[3];
    for (int k = 0; k < 3; k++) {
        bias[k] = bias_sum[k] / (float)n;
    }
    ESP_LOGI(TAG, "零偏 %+.2f / %+.2f / %+.2f °/s（%lu 个样本）",
             bias[0], bias[1], bias[2], (unsigned long)n);

    attitude_t att;
    attitude_init(&att);
    attitude_set_bias(&att, bias);

    ESP_LOGI(TAG, "开始姿态输出（500Hz）：左右倾斜看 roll，前后俯仰看 pitch，水平转动看 yaw");

    int64_t last_us = esp_timer_get_time();
    TickType_t last_wake  = xTaskGetTickCount();
    TickType_t last_print = last_wake;
    uint32_t loops = 0;
    uint32_t printed = 0;

    while (1) {
        if (mpu6500_read(&d)) {
            int64_t now_us = esp_timer_get_time();
            float dt_s = (float)(now_us - last_us) * 1e-6f;
            last_us = now_us;
            attitude_update(&att, d.accel_g, d.gyro_dps, dt_s);
            loops++;
        }

        TickType_t now = xTaskGetTickCount();
        if ((now - last_print) >= pdMS_TO_TICKS(1000)) {
            ESP_LOGI(TAG, "roll %+6.1f°  pitch %+6.1f°  yaw %+6.1f°  | "
                          "accel %.2f/%.2f/%.2f g | %lu Hz",
                     att.roll_deg, att.pitch_deg, att.yaw_deg,
                     d.accel_g[0], d.accel_g[1], d.accel_g[2],
                     (unsigned long)(loops - printed));
            printed = loops;
            last_print = now;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
    }
}
#endif

#if BOARD_FLIGHT_TEST_ENABLE
/* 飞控任务：独占一个核心，避免 WiFi/HTTP 任务造成 500Hz 抖动 */
static void flight_task(void *arg)
{
    (void)arg;
    flight_control_run();
    vTaskDelete(NULL);
}
#endif

void app_main(void)
{
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "MiniDrone 启动");
    ESP_LOGI(TAG, "固件版本 : %s", esp_app_get_description()->version);
    ESP_LOGI(TAG, "编译时间 : %s %s", __DATE__, __TIME__);
    ESP_LOGI(TAG, "芯片型号 : ESP32-S3");
    ESP_LOGI(TAG, "复位原因 : %s", reset_reason_name(esp_reset_reason()));
#if BOARD_LED_PIN >= 0
    ESP_LOGI(TAG, "状态灯   : 模块 LED GPIO%d（USB 连接时慢闪，电池供电熄灭）", BOARD_LED_PIN);
#else
    ESP_LOGI(TAG, "状态灯   : 本板无 GPIO 状态灯（LED1 为电源指示）");
#endif
    ESP_LOGI(TAG, "========================================");

    led_init();
    led_off();

#if BOARD_PIN_SELFTEST_ENABLE
    pin_table_log();
    vbat_pin_check();
#endif

#if BOARD_MOTOR_TEST_ENABLE
    motor_pin_test();
#endif

#if BOARD_IMU_TEST_ENABLE
    imu_guided_test();   /* 4 步引导式验证，结束后返回 */
#endif

#if BOARD_ATTITUDE_TEST_ENABLE
    attitude_test();     /* 不返回：持续 500Hz 姿态解算输出 */
#endif

#if BOARD_FLIGHT_TEST_ENABLE
    web_control_start();   /* WiFi AP + 网页遥控 */
    xTaskCreatePinnedToCore(flight_task, "flight", 8192, NULL, 12, NULL, 1);
#endif

    ESP_LOGI(TAG, "进入空闲循环，所有电机保持停止");
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
