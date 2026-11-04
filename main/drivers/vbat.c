#include "vbat.h"

#include "board_config.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

static const char *TAG = "VBAT";

static adc_oneshot_unit_handle_t s_unit;
static int s_last_raw;

bool vbat_init(void)
{
    if (s_unit) {
        return true;
    }

    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = ADC_UNIT_1 };
    if (adc_oneshot_new_unit(&unit_cfg, &s_unit) != ESP_OK) {
        ESP_LOGE(TAG, "ADC 单元初始化失败");
        s_unit = NULL;
        return false;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    adc_oneshot_config_channel(s_unit, ADC_CHANNEL_0, &chan_cfg);
    return true;
}

float vbat_read_voltage(void)
{
    if (!s_unit && !vbat_init()) {
        return -1.0f;
    }

    int sum = 0;
    int n = 0;
    for (int i = 0; i < BOARD_VBAT_ADC_SAMPLES; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_unit, ADC_CHANNEL_0, &raw) == ESP_OK) {
            sum += raw;
            n++;
        }
    }
    if (n == 0) {
        return -1.0f;
    }

    s_last_raw = sum / n;

    /* 12dB 衰减满量程约 3.1V，按 3300mV/4095 粗略换算，仅供监测 */
    float mv_adc = (float)s_last_raw * 3300.0f / 4095.0f;
    float mv_vbat = mv_adc * (float)(BOARD_VBAT_DIV_R_TOP_KOHM + BOARD_VBAT_DIV_R_BOTTOM_KOHM)
                    / (float)BOARD_VBAT_DIV_R_BOTTOM_KOHM;
    return mv_vbat / 1000.0f;
}

int vbat_last_raw(void)
{
    return s_last_raw;
}
