#include "led.h"

#include "board_config.h"

#if BOARD_LED_PIN >= 0

#include <stdbool.h>

#include "driver/rmt_tx.h"
#include "driver/usb_serial_jtag.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* SuperMini 模块的红色 LED 与 WS2812 共用 GPIO48，这里统一按 WS2812
 * 时序发帧：既保证 WS2812 状态确定，也避免数据线悬空导致随机点亮。 */
static const uint8_t COLOR_ON[3]  = { 0, 64, 0 };   /* GRB 顺序，暗红色 */
static const uint8_t COLOR_OFF[3] = { 0,  0, 0 };

static rmt_channel_handle_t s_chan;
static rmt_encoder_handle_t s_enc;

static bool led_strip_write(const uint8_t grb[3])
{
    if (s_chan == NULL || s_enc == NULL) {
        return false;
    }
    rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
    if (rmt_transmit(s_chan, s_enc, grb, 3, &tx_cfg) != ESP_OK) {
        return false;
    }
    return rmt_tx_wait_all_done(s_chan, 20) == ESP_OK;
}

static void usb_led_task(void *arg)
{
    (void)arg;

    /* usb_serial_jtag_is_connected() 上电初期默认返回 true，先等状态稳定 */
    vTaskDelay(pdMS_TO_TICKS(1000));

    bool lit = false;
    bool last_usb = false;
    while (1) {
        bool usb = usb_serial_jtag_is_connected();
        if (usb) {
            lit = !lit;
            led_strip_write(lit ? COLOR_ON : COLOR_OFF);
        } else if (last_usb) {
            lit = false;
            led_strip_write(COLOR_OFF);
        }
        last_usb = usb;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

#endif /* BOARD_LED_PIN >= 0 */

void led_init(void)
{
#if BOARD_LED_PIN >= 0
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .gpio_num          = BOARD_LED_PIN,
        .resolution_hz     = 10 * 1000 * 1000,   /* 0.1us/tick */
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
    };
    if (rmt_new_tx_channel(&tx_cfg, &s_chan) != ESP_OK) {
        return;
    }

    rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },  /* 0.3us / 0.9us */
        .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },  /* 0.9us / 0.3us */
        .flags.msb_first = 1,
    };
    if (rmt_new_bytes_encoder(&enc_cfg, &s_enc) != ESP_OK) {
        rmt_del_channel(s_chan);
        s_chan = NULL;
        return;
    }

    rmt_enable(s_chan);
    led_strip_write(COLOR_OFF);

    xTaskCreate(usb_led_task, "usb_led", 2048, NULL, 2, NULL);
#endif
}

void led_on(void)
{
#if BOARD_LED_PIN >= 0
    led_strip_write(COLOR_ON);
#endif
}

void led_off(void)
{
#if BOARD_LED_PIN >= 0
    led_strip_write(COLOR_OFF);
#endif
}
