#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "driver/rmt_tx.h"
#include "app_config.h"
#include "app_led.h"

static const char *TAG = "WEB";
static rmt_channel_handle_t s_led_chan = NULL;
static rmt_encoder_handle_t s_led_enc = NULL;
static rmt_symbol_word_t s_led_sym[24];
static SemaphoreHandle_t s_led_mtx = NULL;
static volatile bool s_led_on = false;
static volatile uint8_t s_led_r = 255;
static volatile uint8_t s_led_g = 255;
static volatile uint8_t s_led_b = 255;
static volatile char s_led_col = 'w';

void app_led_init(void)
{
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = LED_GPIO,
        .mem_block_symbols = LED_MEM_BLOCK_SYMBOLS,
        .resolution_hz = LED_RES_HZ,
        .trans_queue_depth = LED_TRANS_QUEUE_DEPTH,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_cfg, &s_led_chan));
    rmt_copy_encoder_config_t copy_cfg = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_cfg, &s_led_enc));
    ESP_ERROR_CHECK(rmt_enable(s_led_chan));
    s_led_mtx = xSemaphoreCreateMutex();
    configASSERT(s_led_mtx != NULL);
    ESP_LOGI(TAG, "WS2812 on GPIO%d ready", LED_GPIO);
}

void app_led_flush(void)
{
    if (s_led_chan == NULL || s_led_mtx == NULL) return;
    if (xSemaphoreTake(s_led_mtx, pdMS_TO_TICKS(200)) != pdTRUE) {
        ESP_LOGW(TAG, "led busy, frame dropped");
        return;
    }
    uint32_t grb = 0;
    if (s_led_on) {
        grb = ((uint32_t)s_led_g << 16) | ((uint32_t)s_led_r << 8) | (uint32_t)s_led_b;
    }
    for (int i = 0; i < 24; i++) {
        int bit = (grb >> (23 - i)) & 0x01;
        s_led_sym[i].level0 = 1;
        s_led_sym[i].duration0 = bit ? LED_T1H_TICKS : LED_T0H_TICKS;
        s_led_sym[i].level1 = 0;
        s_led_sym[i].duration1 = bit ? LED_T1L_TICKS : LED_T0L_TICKS;
    }
    rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
    esp_err_t err = rmt_transmit(s_led_chan, s_led_enc, s_led_sym, sizeof(s_led_sym), &tx_cfg);
    if (err == ESP_OK) err = rmt_tx_wait_all_done(s_led_chan, 100);
    if (err != ESP_OK) ESP_LOGW(TAG, "led flush: %s", esp_err_to_name(err));
    xSemaphoreGive(s_led_mtx);
}

void app_led_set_color(char c)
{
    switch (c) {
        case 'r': s_led_r = 255; s_led_g = 0;   s_led_b = 0;   break;
        case 'g': s_led_r = 0;   s_led_g = 255; s_led_b = 0;   break;
        case 'b': s_led_r = 0;   s_led_g = 0;   s_led_b = 255; break;
        default:  s_led_r = 255; s_led_g = 255; s_led_b = 255; c = 'w'; break;
    }
    s_led_col = c;
}

void app_led_set_on(bool on) { s_led_on = on; }
bool app_led_is_on(void) { return s_led_on; }
char app_led_get_color(void) { return s_led_col; }

void app_led_selftest(void)
{
    ESP_LOGI(TAG, "LED selftest: R -> G -> B -> off");
    s_led_on = true;
    app_led_set_color('r'); app_led_flush(); vTaskDelay(pdMS_TO_TICKS(350));
    app_led_set_color('g'); app_led_flush(); vTaskDelay(pdMS_TO_TICKS(350));
    app_led_set_color('b'); app_led_flush(); vTaskDelay(pdMS_TO_TICKS(350));
    s_led_on = false;
    app_led_flush();
    app_led_set_color('w');
}
