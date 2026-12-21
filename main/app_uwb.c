#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "app_config.h"
#include "app_uwb.h"

static const char *TAG = "WEB";
static volatile int s_uwb_dist_raw = -1;
static volatile int s_uwb_dist_cm = -1;
static int s_med_buf[UWB_MEDIAN_WIN];
static int s_med_idx = 0;
static int s_med_cnt = 0;
static volatile int s_uwb_snr_db = 0;
static volatile uint32_t s_uwb_frames = 0;
static volatile int64_t s_uwb_last_us = 0;
static int64_t s_last_print_us = 0;

static int median_int(int *v, int n)
{
    int t[UWB_MEDIAN_WIN];
    memcpy(t, v, n * sizeof(int));
    for (int i = 1; i < n; i++) {
        int key = t[i];
        int j = i - 1;
        while (j >= 0 && t[j] > key) {
            t[j + 1] = t[j];
            j--;
        }
        t[j + 1] = key;
    }
    return t[n / 2];
}

static void uwb_parse_line(const char *s)
{
    if (s[0] != 'P' && s[0] != 'L') return;
    const char *p = strchr(s, ',');
    if (p == NULL) return;
    p = strchr(p + 1, ',');
    if (p == NULL) return;
    p++;
    int d = atoi(p);
    if (d <= 0) return;
    int snr = 0;
    const char *q = strchr(p, ',');
    if (q != NULL) snr = atoi(q + 1);
    s_uwb_dist_raw = d;
    s_med_buf[s_med_idx] = d;
    s_med_idx = (s_med_idx + 1) % UWB_MEDIAN_WIN;
    if (s_med_cnt < UWB_MEDIAN_WIN) s_med_cnt++;
    s_uwb_dist_cm = (s_med_cnt >= UWB_MEDIAN_WIN)
                    ? median_int(s_med_buf, UWB_MEDIAN_WIN) : d;
    s_uwb_snr_db = snr;
    s_uwb_frames++;
    s_uwb_last_us = esp_timer_get_time();
    if (UWB_PRINT_MS == 0 ||
        (s_uwb_last_us - s_last_print_us) >= (int64_t)UWB_PRINT_MS * 1000) {
        s_last_print_us = s_uwb_last_us;
        ESP_LOGI("UWB", "raw %3d cm -> %3d cm  |  SNR %d dB  |  #%u",
                 d, s_uwb_dist_cm, snr, (unsigned)s_uwb_frames);
    }
}

static void uwb_task(void *arg)
{
    uint8_t buf[UWB_READ_BUFFER_SIZE];
    char line[UWB_LINE_MAX];
    size_t len = 0;
    for (;;) {
        int n = uart_read_bytes(UWB_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(30));
        if (n <= 0) continue;
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\n') {
                if (len > 0) {
                    line[len] = '\0';
                    uwb_parse_line(line);
                    len = 0;
                }
            } else if (c != '\r') {
                if (len < UWB_LINE_MAX - 1) line[len++] = c;
                else len = 0;
            }
        }
    }
}

void app_uwb_init(void)
{
    uart_config_t cfg = {
        .baud_rate = UWB_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UWB_UART_PORT, UWB_RX_BUFFER_SIZE, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UWB_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UWB_UART_PORT, UWB_TX_GPIO, UWB_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UWB UART%d  baud=%d  RX=GPIO%d  TX=GPIO%d",
             UWB_UART_PORT, UWB_BAUD, UWB_RX_GPIO, UWB_TX_GPIO);
    xTaskCreatePinnedToCore(uwb_task, "uwb", 4096, NULL, 8, NULL, 1);
}

int app_uwb_dist_raw(void) { return s_uwb_dist_raw; }
int app_uwb_dist_cm(void) { return s_uwb_dist_cm; }
int app_uwb_snr_db(void) { return s_uwb_snr_db; }
uint32_t app_uwb_frames(void) { return s_uwb_frames; }
int64_t app_uwb_last_us(void) { return s_uwb_last_us; }
