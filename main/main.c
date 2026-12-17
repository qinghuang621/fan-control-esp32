/*
 * 收放线机 · ESP32-S3 网页显示 UWB 测距
 *
 * 硬件：
 *   ESP32-S3-DevKitC-1 v1.1，板载 WS2812 接 GPIO38（注意：v1.0 是 GPIO48）
 *   UWB EWM550 基站：TXD -> GPIO4，RXD -> GPIO5，3.3V，共地
 *
 * UWB 协议（实测版手册）：
 *   921600 8N1 无流控
 *   基站帧： P<序号>,<地址>,<距离>cm,<SNR>dB\r\n   例 P0,2222,25cm,15dB
 *   休眠帧： LP<序号>,<地址>,<距离>cm,<SNR>dB\r\n
 *   标签帧： P,<地址>,<距离>cm\r\n                 少一个序号段
 *   => 统一按「跳过 2 个逗号取第 3 段」解析，两种格式都对
 *   距离带 cm 后缀、SNR 带 dB 后缀，atoi() 遇非数字自动停止，不必手工剥后缀
 *
 * 注意：最少两片 UWB（一基站一从站）才出数据，单片静默
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "driver/rmt_tx.h"
#include "driver/uart.h"
#include "app_config.h"
#include "app_can.h"
#include "app_neo.h"

static const char *TAG = "WEB";

/* ---------------- 板载 WS2812 ---------------- */

#define LED_GPIO            38      /* v1.1 是 38，v1.0 是 48 */
#define LED_RES_HZ          10000000
#define LED_T0H_TICKS       3
#define LED_T0L_TICKS       9
#define LED_T1H_TICKS       9
#define LED_T1L_TICKS       3

static rmt_channel_handle_t s_led_chan = NULL;
static rmt_encoder_handle_t s_led_enc  = NULL;
static rmt_symbol_word_t    s_led_sym[24];
static SemaphoreHandle_t    s_led_mtx  = NULL;

static volatile bool    s_led_on  = false;
static volatile uint8_t s_led_r   = 255;
static volatile uint8_t s_led_g   = 255;
static volatile uint8_t s_led_b   = 255;
static volatile char    s_led_col = 'w';

static void led_init(void)
{
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .gpio_num          = LED_GPIO,
        .mem_block_symbols = 48,
        .resolution_hz     = LED_RES_HZ,
        .trans_queue_depth = 4,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_cfg, &s_led_chan));

    rmt_copy_encoder_config_t copy_cfg = {};   /* IDF 5.x 该结构体为空，写 {0} 会报 excess elements */
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_cfg, &s_led_enc));

    ESP_ERROR_CHECK(rmt_enable(s_led_chan));

    s_led_mtx = xSemaphoreCreateMutex();
    configASSERT(s_led_mtx != NULL);

    ESP_LOGI(TAG, "WS2812 on GPIO%d ready", LED_GPIO);
}

static void led_flush(void)
{
    if (s_led_chan == NULL || s_led_mtx == NULL) {
        return;
    }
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
        s_led_sym[i].level0    = 1;
        s_led_sym[i].duration0 = bit ? LED_T1H_TICKS : LED_T0H_TICKS;
        s_led_sym[i].level1    = 0;
        s_led_sym[i].duration1 = bit ? LED_T1L_TICKS : LED_T0L_TICKS;
    }

    rmt_transmit_config_t tx_cfg = { .loop_count = 0 };

    esp_err_t err = rmt_transmit(s_led_chan, s_led_enc, s_led_sym,
                                 sizeof(s_led_sym), &tx_cfg);
    if (err == ESP_OK) {
        err = rmt_tx_wait_all_done(s_led_chan, 100);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "led flush: %s", esp_err_to_name(err));
    }

    xSemaphoreGive(s_led_mtx);
}

static void led_set_color(char c)
{
    switch (c) {
        case 'r': s_led_r = 255; s_led_g = 0;   s_led_b = 0;   break;
        case 'g': s_led_r = 0;   s_led_g = 255; s_led_b = 0;   break;
        case 'b': s_led_r = 0;   s_led_g = 0;   s_led_b = 255; break;
        default:  s_led_r = 255; s_led_g = 255; s_led_b = 255; c = 'w'; break;
    }
    s_led_col = c;
}

static void led_selftest(void)
{
    ESP_LOGI(TAG, "LED selftest: R -> G -> B -> off");
    s_led_on = true;
    led_set_color('r'); led_flush(); vTaskDelay(pdMS_TO_TICKS(350));
    led_set_color('g'); led_flush(); vTaskDelay(pdMS_TO_TICKS(350));
    led_set_color('b'); led_flush(); vTaskDelay(pdMS_TO_TICKS(350));
    s_led_on = false;
    led_flush();
    led_set_color('w');
}

/* ---------------- UWB 串口 ---------------- */

#define UWB_UART_PORT       UART_NUM_1
#define UWB_TX_GPIO         5       /* ESP32 -> UWB RXD（只收数据可以不接） */
#define UWB_RX_GPIO         4       /* UWB TXD -> ESP32 */
#define UWB_BAUD            921600
#define UWB_LINE_MAX        128
#define UWB_PRINT_MS        200     /* 串口打印间隔(ms)；改 0 = 每帧都打（33Hz 会刷屏） */
#define UWB_MEDIAN_WIN      5       /* 中值滤波窗，5 点约 60ms 延迟（33Hz 下 2 帧） */

static volatile int      s_uwb_dist_raw = -1;   /* 最新一帧原始值 */
static volatile int      s_uwb_dist_cm  = -1;   /* 中值滤波后的值；-1 = 还没收到过 */
static int               s_med_buf[UWB_MEDIAN_WIN];
static int               s_med_idx = 0;
static int               s_med_cnt = 0;
static volatile int      s_uwb_snr_db  = 0;
static volatile uint32_t s_uwb_frames  = 0;
static volatile int64_t  s_uwb_last_us = 0;
static int64_t           s_last_print_us = 0;

/* 5 点中值：插入排序后取中间值。抑制近距离多径造成的离群帧 */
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

/* 解析一行：P0,2222,25cm,15dB  /  LP0,2222,25cm,15dB  /  P,2222,25cm */
static void uwb_parse_line(const char *s)
{
    /* 只认 P 开头（含 LP） */
    if (s[0] != 'P' && s[0] != 'L') {
        return;
    }

    /* 跳过前两个逗号，指针落到第 3 段 = 距离 */
    const char *p = strchr(s, ',');
    if (p == NULL) return;
    p = strchr(p + 1, ',');
    if (p == NULL) return;
    p++;

    int d = atoi(p);
    if (d <= 0) return;             /* 0cm 视为无效帧 */

    int snr = 0;
    const char *q = strchr(p, ',');
    if (q != NULL) {
        snr = atoi(q + 1);          /* SNR 可能为负，atoi 支持 */
    }

    s_uwb_dist_raw = d;

    /* 5 点移动中值。填满前先直出原始值，避免上电后前 4 帧显示 -1 */
    s_med_buf[s_med_idx] = d;
    s_med_idx = (s_med_idx + 1) % UWB_MEDIAN_WIN;
    if (s_med_cnt < UWB_MEDIAN_WIN) {
        s_med_cnt++;
    }
    s_uwb_dist_cm = (s_med_cnt >= UWB_MEDIAN_WIN)
                    ? median_int(s_med_buf, UWB_MEDIAN_WIN)
                    : d;

    s_uwb_snr_db  = snr;
    s_uwb_frames++;
    s_uwb_last_us = esp_timer_get_time();

    /*
     * 同步打到 console 串口：UART0(GPIO43/44) -> CP2102 -> USB -> COM15
     * 节流到 UWB_PRINT_MS，否则 33Hz 会把日志刷爆
     */
    if (UWB_PRINT_MS == 0 ||
        (s_uwb_last_us - s_last_print_us) >= (int64_t)UWB_PRINT_MS * 1000) {
        s_last_print_us = s_uwb_last_us;
        ESP_LOGI("UWB", "raw %3d cm -> %3d cm  |  SNR %d dB  |  #%u",
                 d, s_uwb_dist_cm, snr, (unsigned)s_uwb_frames);
    }
}

static void uwb_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = UWB_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(UWB_UART_PORT, 2048, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UWB_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UWB_UART_PORT, UWB_TX_GPIO, UWB_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "UWB UART%d  baud=%d  RX=GPIO%d  TX=GPIO%d",
             UWB_UART_PORT, UWB_BAUD, UWB_RX_GPIO, UWB_TX_GPIO);
}

/* 收字节流，按 \r\n 切行后解析 */
static void uwb_task(void *arg)
{
    uint8_t buf[256];
    char    line[UWB_LINE_MAX];
    size_t  len = 0;

    for (;;) {
        int n = uart_read_bytes(UWB_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(30));
        if (n <= 0) {
            continue;
        }

        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];

            if (c == '\n') {
                if (len > 0) {
                    line[len] = '\0';
                    uwb_parse_line(line);
                    len = 0;
                }
            } else if (c != '\r') {
                if (len < UWB_LINE_MAX - 1) {
                    line[len++] = c;
                } else {
                    len = 0;        /* 超长丢整行，防止脏数据卡死 */
                }
            }
        }
    }
}

/* ---------------- 内嵌网页 ---------------- */

extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");

/* 站点图标（EMBED_FILES 嵌入的二进制，不是文本） */
extern const uint8_t favicon_ico_start[] asm("_binary_favicon_ico_start");
extern const uint8_t favicon_ico_end[]   asm("_binary_favicon_ico_end");

/* ---------------- HTTP 处理函数 ---------------- */

static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)index_html_start,
                           index_html_end - index_html_start);
}

/* 把 Neo 状态拼成 JSON 片段；yaw 做 ±180° 归一化，unknown 值输出 null */
static void neo_json(char *out, size_t out_sz, const app_neo_state_t *n)
{
    bool online = n->link_up && n->has_pose && n->state != 0;
    bool valid  = online && (n->flags & 0x01);

    float yaw_deg = 0.0f;
    if (n->has_pose) {
        yaw_deg = (float)n->yaw_raw * 0.01f;
        yaw_deg = fmodf(yaw_deg + 180.0f, 360.0f);
        if (yaw_deg < 0.0f) {
            yaw_deg += 360.0f;
        }
        yaw_deg -= 180.0f;
    }

    char conf_s[8];
    if (n->confidence == 255) {
        strcpy(conf_s, "null");
    } else {
        snprintf(conf_s, sizeof(conf_s), "%u", (unsigned)n->confidence);
    }

    char age_s[8];
    if (n->age_ms == 65535) {
        strcpy(age_s, "null");
    } else {
        snprintf(age_s, sizeof(age_s), "%u", (unsigned)n->age_ms);
    }

    snprintf(out, out_sz,
             "\"neo\":{\"link\":%s,\"online\":%s,\"has_pose\":%s,\"has_status\":%s,"
             "\"state\":%u,\"flags\":%u,\"valid\":%s,\"active\":%s,\"new_origin\":%s,"
             "\"partial\":%s,\"axes_body\":%s,\"segment\":%u,"
             "\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"yaw\":%.2f,"
             "\"distance\":%.2f,\"meters\":%.2f,\"confidence\":%s,"
             "\"vio_state\":%u,\"tracking\":%u,\"alarm\":%u,\"age_ms\":%s,"
             "\"landmarks\":%u,\"lost\":%u,\"crc_err\":%u,\"frames\":%u}",
             n->link_up ? "true" : "false",
             online ? "true" : "false",
             n->has_pose ? "true" : "false",
             n->has_status ? "true" : "false",
             (unsigned)n->state,
             (unsigned)n->flags,
             valid ? "true" : "false",
             (n->flags & 0x02) ? "true" : "false",
             (n->flags & 0x04) ? "true" : "false",
             (n->flags & 0x08) ? "true" : "false",
             (n->flags & 0x10) ? "true" : "false",
             (unsigned)n->segment,
             (double)n->x_cm / 100.0,
             (double)n->y_cm / 100.0,
             (double)n->z_cm / 100.0,
             (double)yaw_deg,
             (double)n->distance_cm / 100.0,
             (double)n->meters_cm / 100.0,
             conf_s,
             (unsigned)n->vio_state,
             (unsigned)n->tracking,
             (unsigned)n->alarm,
             age_s,
             (unsigned)n->landmarks,
             (unsigned)n->lost_frames,
             (unsigned)n->crc_err,
             (unsigned)n->frames_ok);
}

static esp_err_t state_handler(httpd_req_t *req)
{
    /*
     * static：httpd 任务栈默认 4096，buf+neo_js 就要 ~1.5K，
     * 再叠 snprintf 的浮点格式化栈，放栈上会溢出（表现为网页反复断开）。
     * httpd 是单任务顺序处理，static 安全。
     */
    static char buf[1024];
    static char neo_js[640];

    wifi_sta_list_t sta;
    int client_num = 0;
    if (esp_wifi_ap_get_sta_list(&sta) == ESP_OK) {
        client_num = sta.num;
    }

    int64_t up_ms = esp_timer_get_time() / 1000;

    /* age：距最后一帧的毫秒数，-1 表示从未收到 */
    int64_t age = -1;
    if (s_uwb_last_us > 0) {
        age = (esp_timer_get_time() - s_uwb_last_us) / 1000;
    }

    app_neo_state_t neo;
    app_neo_get(&neo);
    neo_json(neo_js, sizeof(neo_js), &neo);

    snprintf(buf, sizeof(buf),
             "{\"up\":%lld,\"heap\":%u,\"cli\":%d,"
             "\"led\":%s,\"color\":\"%c\","
             "\"dist\":%d,\"raw\":%d,\"snr\":%d,\"age\":%lld,\"frames\":%u,"
             "%s}",
             (long long)up_ms,
             (unsigned)esp_get_free_heap_size(),
             client_num,
             s_led_on ? "true" : "false",
             s_led_col,
             s_uwb_dist_cm,
             s_uwb_dist_raw,
             s_uwb_snr_db,
             (long long)age,
             (unsigned)s_uwb_frames,
             neo_js);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t led_handler(httpd_req_t *req)
{
    char query[48] = {0};
    char val[8];

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "on", val, sizeof(val)) == ESP_OK) {
            s_led_on = (val[0] == '1');
        }
        if (httpd_query_key_value(query, "c", val, sizeof(val)) == ESP_OK) {
            led_set_color(val[0]);
        }
        ESP_LOGI(TAG, "led -> %s color=%c", s_led_on ? "ON" : "OFF", s_led_col);
    }

    led_flush();
    return state_handler(req);
}

/* 浏览器会自动请求 /favicon.ico；返回内嵌图标，顺带消掉 httpd 的 404 警告 */
static esp_err_t favicon_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "image/x-icon");
    httpd_resp_set_hdr(req, "Cache-Control", "public, max-age=86400");
    return httpd_resp_send(req, (const char *)favicon_ico_start,
                           favicon_ico_end - favicon_ico_start);
}

static const httpd_uri_t uri_root = {
    .uri = "/", .method = HTTP_GET, .handler = root_handler,
};
static const httpd_uri_t uri_favicon = {
    .uri = "/favicon.ico", .method = HTTP_GET, .handler = favicon_handler,
};
static const httpd_uri_t uri_state = {
    .uri = "/api/state", .method = HTTP_GET, .handler = state_handler,
};
static const httpd_uri_t uri_led = {
    .uri = "/api/led", .method = HTTP_GET, .handler = led_handler,
};

/* ---------------- WiFi AP ---------------- */

#define AP_SSID "ESP32-FanCtrl"
#define AP_PASS "12345678"

static void wifi_init_ap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wc = {
        .ap = {
            .ssid           = AP_SSID,
            .ssid_len       = strlen(AP_SSID),
            .password       = AP_PASS,
            .max_connection = 4,
            .authmode       = WIFI_AUTH_WPA2_PSK,
            .channel        = 1,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "AP started  SSID=%s  PASS=%s  http://192.168.4.1", AP_SSID, AP_PASS);
}

static void start_webserver(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;

    httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &cfg));

    httpd_register_uri_handler(server, &uri_root);
    httpd_register_uri_handler(server, &uri_state);
    httpd_register_uri_handler(server, &uri_led);
    httpd_register_uri_handler(server, &uri_favicon);

    ESP_LOGI(TAG, "HTTP server on port %d", cfg.server_port);
}

/* ---------------- 入口 ---------------- */

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    led_init();
    led_selftest();

    if (app_can_init(CAN_BAUD, CAN_LOOPBACK_DEFAULT) == ESP_OK) {
#if CAN_SELFTEST_ON_BOOT
        app_can_selftest(100);   /* 结果打到 CAN 通道；失败不阻断启动 */
#endif
    } else {
        ESP_LOGE(TAG, "CAN init failed");
    }

    uwb_init();
    /* UWB 解析放 core1，和 WiFi 隔开，跟 V2 的任务划分一致 */
    xTaskCreatePinnedToCore(uwb_task, "uwb", 4096, NULL, 8, NULL, 1);

    if (app_neo_init() != ESP_OK) {
        ESP_LOGE(TAG, "Neo 数传 UART2 初始化失败");
    }

    wifi_init_ap();
    start_webserver();

    ESP_LOGI(TAG, "Ready. Phone -> WiFi \"%s\" -> http://192.168.4.1", AP_SSID);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
