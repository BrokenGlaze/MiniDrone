#include "motor.h"

#include "board_config.h"

#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "MOTOR";

/* 已配置的电机引脚；-1 = 本板未验证，跳过 */
static const int s_motor_gpio[MOTOR_COUNT] = {
    BOARD_MOTOR_RL_GPIO,
    BOARD_MOTOR_RR_GPIO,
    BOARD_MOTOR_FR_GPIO,
    BOARD_MOTOR_FL_GPIO,
};

static bool s_inited[MOTOR_COUNT];

#define MOTOR_MAX_DUTY  ((1u << BOARD_MOTOR_PWM_RES_BITS) - 1u)

void motor_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = (ledc_timer_bit_t)BOARD_MOTOR_PWM_RES_BITS,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = BOARD_MOTOR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (s_motor_gpio[i] < 0) {
            ESP_LOGW(TAG, "通道 %d 未配置引脚，跳过", i);
            continue;
        }

        ledc_channel_config_t ch_cfg = {
            .gpio_num   = s_motor_gpio[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = (ledc_channel_t)i,
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = LEDC_TIMER_0,
            .duty       = 0,
            .hpoint     = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));

        /* 明确再写一次 0 占空比，确保引脚输出低电平、MOSFET 关断 */
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);

        s_inited[i] = true;
        ESP_LOGI(TAG, "通道 %d 已初始化：GPIO%d，%d Hz，%d bit",
                 i, s_motor_gpio[i], BOARD_MOTOR_PWM_FREQ_HZ, BOARD_MOTOR_PWM_RES_BITS);
    }
}

void motor_set_percent(motor_id_t id, float percent)
{
    if (id < 0 || id >= MOTOR_COUNT || !s_inited[id]) {
        return;
    }
    if (percent < 0.0f) {
        percent = 0.0f;
    } else if (percent > 100.0f) {
        percent = 100.0f;
    }

    uint32_t duty = (uint32_t)(percent * (float)MOTOR_MAX_DUTY / 100.0f);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)id, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)id);
}

int motor_get_gpio(motor_id_t id)
{
    if (id < 0 || id >= MOTOR_COUNT) {
        return -1;
    }
    return s_motor_gpio[id];
}

const char *motor_name(motor_id_t id)
{
    switch (id) {
    case MOTOR_FL: return "FL 前左";
    case MOTOR_FR: return "FR 前右";
    case MOTOR_RL: return "RL 后左";
    case MOTOR_RR: return "RR 后右";
    default:       return "?";
    }
}

void motor_stop_all(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (s_inited[i]) {
            ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
        }
    }
}
