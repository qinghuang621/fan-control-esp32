#include "app_can.h"

#include "app_config.h"
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/twai.h"

static const char *TAG = "CAN";

static uint32_t s_rx_count;
static bool     s_loopback;
static bool     s_installed;

/*
 * 按波特率和采样点选 timing。
 * 87.5% 用 16 个时间量子、80% 直接取 IDF 的默认宏。
 * 不支持的就明确拒绝，不静默降级。
 */
static bool pick_timing(uint32_t baud, can_sample_point_t sp, twai_timing_config_t *out)
{
    if (sp == CAN_SP_875) {
        /*
         * 80MHz / brp = 位时钟，再除以每位的 tq 数。
         * 采样点 = (1 + tseg_1) / (1 + tseg_1 + tseg_2) = 87.5%
         * 1M 用 8 个 tq（20 个 tq 时 brp=5 会被 HAL 判为非法，实测 ESP_ERR_INVALID_ARG）
         */
        twai_timing_config_t t = {
            .brp             = 0,
            .tseg_1          = 0,
            .tseg_2          = 0,
            .sjw             = 1,
            .triple_sampling = false,
        };
        switch (baud) {
            case 1000000: t.brp = 10; t.tseg_1 = 6;  t.tseg_2 = 1; break;  /* 8MHz / 8tq  */
            case 500000:  t.brp = 10; t.tseg_1 = 13; t.tseg_2 = 2; break;  /* 8MHz / 16tq */
            case 250000:  t.brp = 20; t.tseg_1 = 13; t.tseg_2 = 2; break;  /* 4MHz / 16tq */
            case 125000:  t.brp = 40; t.tseg_1 = 13; t.tseg_2 = 2; break;  /* 2MHz / 16tq */
            default:      return false;
        }
        *out = t;
        return true;
    }

    switch (baud) {
        case 1000000: *out = (twai_timing_config_t)TWAI_TIMING_CONFIG_1MBITS();   return true;
        case 500000:  *out = (twai_timing_config_t)TWAI_TIMING_CONFIG_500KBITS(); return true;
        case 250000:  *out = (twai_timing_config_t)TWAI_TIMING_CONFIG_250KBITS(); return true;
        case 125000:  *out = (twai_timing_config_t)TWAI_TIMING_CONFIG_125KBITS(); return true;
        default:      return false;
    }
}

esp_err_t app_can_init_sp(uint32_t baud, bool loopback, can_sample_point_t sp)
{
    if (s_installed) {
        ESP_LOGW(TAG, "already installed, uninstall first");
        return ESP_ERR_INVALID_STATE;
    }

    twai_timing_config_t timing;
    if (!pick_timing(baud, sp, &timing)) {
        ESP_LOGE(TAG, "unsupported baud %u (125k/250k/500k/1M)", baud);
        return ESP_ERR_INVALID_ARG;
    }

    /*
     * loopback 时 RX 必须映射到 TX 同一个 GPIO（TX=RX=GPIO8）。
     * ESP32 的 TWAI 没有独立的"内部回环"开关——官方 test_twai_loop_back.c
     * 的做法就是 TX/RX 传同一个 gpio_num，由 GPIO 矩阵把输出回喂输入。
     * 接上收发器切 NORMAL 时，RX 才用 PIN_CAN_RX。
     */
    const int rx_gpio = loopback ? PIN_CAN_TX : PIN_CAN_RX;
    twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(
        PIN_CAN_TX, rx_gpio,
        loopback ? TWAI_MODE_NO_ACK : TWAI_MODE_NORMAL);
    twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    s_loopback  = loopback;
    s_rx_count  = 0;

    esp_err_t err = twai_driver_install(&general, &timing, &filter);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "driver install failed: %s", esp_err_to_name(err));
        return err;
    }

    err = twai_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "start failed: %s", esp_err_to_name(err));
        twai_driver_uninstall();
        return err;
    }

    s_installed = true;
    ESP_LOGI(TAG, "TWAI %u bps  mode=%s  sp=%s  TX=GPIO%d RX=GPIO%d",
             baud, loopback ? "LOOPBACK(NO_ACK)" : "NORMAL",
             sp == CAN_SP_875 ? "87.5%" : "80%",
             PIN_CAN_TX, rx_gpio);
    return ESP_OK;
}

esp_err_t app_can_init(uint32_t baud, bool loopback)
{
#if CAN_SAMPLE_POINT_875
    return app_can_init_sp(baud, loopback, CAN_SP_875);
#else
    return app_can_init_sp(baud, loopback, CAN_SP_80);
#endif
}

esp_err_t app_can_uninstall(void)
{
    if (!s_installed) {
        return ESP_OK;
    }

    twai_stop();
    twai_driver_uninstall();
    s_installed = false;
    ESP_LOGI(TAG, "uninstalled");
    return ESP_OK;
}

esp_err_t app_can_send(const can_frame_t *frame)
{
    if (frame == NULL || frame->dlc > 8) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_installed) {
        return ESP_ERR_INVALID_STATE;
    }

    twai_message_t message = {
        .identifier       = frame->id,
        .data_length_code = frame->dlc,
        .extd             = 0,
        .rtr              = 0,
        .self             = s_loopback ? 1 : 0,   /* self-test 模式下必须置 1，帧才会进 RX FIFO */
    };
    for (uint8_t i = 0; i < frame->dlc; i++) {
        message.data[i] = frame->data[i];
    }

    return twai_transmit(&message, pdMS_TO_TICKS(100));
}

bool app_can_receive(can_frame_t *out, uint32_t timeout_ms)
{
    if (out == NULL || !s_installed) {
        return false;
    }

    twai_message_t message;
    if (twai_receive(&message, pdMS_TO_TICKS(timeout_ms)) != ESP_OK) {
        return false;
    }

    out->id     = message.identifier;
    out->dlc    = message.data_length_code;
    out->ts_us  = esp_timer_get_time();
    for (uint8_t i = 0; i < message.data_length_code && i < 8; i++) {
        out->data[i] = message.data[i];
    }
    s_rx_count++;
    return true;
}

uint32_t app_can_error_count(void)
{
    twai_status_info_t status;
    if (!s_installed || twai_get_status_info(&status) != ESP_OK) {
        return UINT32_MAX;
    }
    return status.bus_error_count;
}

uint32_t app_can_rx_count(void)
{
    return s_rx_count;
}

/* 一次 loopback 自测：发 n 帧、逐帧校验回环内容，返回成功帧数 */
uint32_t app_can_selftest(uint32_t n)
{
    uint32_t matched = 0;

    for (uint32_t i = 0; i < n; i++) {
        can_frame_t tx = {
            .id   = 0x180 + CAN_NODE_ID,
            .dlc  = 8,
        };
        for (uint8_t j = 0; j < tx.dlc; j++) {
            tx.data[j] = (uint8_t)(i + j);
        }

        if (app_can_send(&tx) != ESP_OK) {
            continue;
        }

        can_frame_t rx = {0};
        if (!app_can_receive(&rx, 20)) {   /* 20ms 足够，失败不要死等 */
            continue;
        }
        if (rx.id != tx.id || rx.dlc != tx.dlc) {
            continue;
        }

        bool payload_ok = true;
        for (uint8_t j = 0; j < tx.dlc; j++) {
            if (rx.data[j] != tx.data[j]) {
                payload_ok = false;
                break;
            }
        }
        if (payload_ok) {
            matched++;
        }
    }

    ESP_LOGI(TAG, "selftest: %u/%u frames  bus_err=%u",
             matched, n, app_can_error_count());
    return matched;
}
