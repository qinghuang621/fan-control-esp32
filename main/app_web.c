#include <string.h>
#include <stdio.h>
#include <math.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "app_config.h"
#include "app_led.h"
#include "app_uwb.h"
#include "app_neo.h"
#include "app_web.h"

static const char *TAG = "WEB";
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[] asm("_binary_index_html_end");
extern const uint8_t favicon_ico_start[] asm("_binary_favicon_ico_start");
extern const uint8_t favicon_ico_end[] asm("_binary_favicon_ico_end");

static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)index_html_start,
                           index_html_end - index_html_start);
}

static void neo_json(char *out, size_t out_sz, const app_neo_state_t *n)
{
    bool online = n->link_up && n->has_pose && n->state != 0;
    bool valid = online && (n->flags & 0x01);
    float yaw_deg = 0.0f;
    if (n->has_pose) {
        yaw_deg = (float)n->yaw_raw * 0.01f;
        yaw_deg = fmodf(yaw_deg + 180.0f, 360.0f);
        if (yaw_deg < 0.0f) yaw_deg += 360.0f;
        yaw_deg -= 180.0f;
    }
    char conf_s[8];
    if (n->confidence == 255) strcpy(conf_s, "null");
    else snprintf(conf_s, sizeof(conf_s), "%u", (unsigned)n->confidence);
    char age_s[8];
    if (n->age_ms == 65535) strcpy(age_s, "null");
    else snprintf(age_s, sizeof(age_s), "%u", (unsigned)n->age_ms);
    snprintf(out, out_sz,
             "\"neo\":{\"link\":%s,\"online\":%s,\"has_pose\":%s,\"has_status\":%s,"
             "\"state\":%u,\"flags\":%u,\"valid\":%s,\"active\":%s,\"new_origin\":%s,"
             "\"partial\":%s,\"axes_body\":%s,\"segment\":%u,"
             "\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"yaw\":%.2f,"
             "\"distance\":%.2f,\"meters\":%.2f,\"confidence\":%s,"
             "\"vio_state\":%u,\"tracking\":%u,\"alarm\":%u,\"age_ms\":%s,"
             "\"landmarks\":%u,\"lost\":%u,\"crc_err\":%u,\"frames\":%u}",
             n->link_up ? "true" : "false", online ? "true" : "false",
             n->has_pose ? "true" : "false", n->has_status ? "true" : "false",
             (unsigned)n->state, (unsigned)n->flags, valid ? "true" : "false",
             (n->flags & 0x02) ? "true" : "false",
             (n->flags & 0x04) ? "true" : "false",
             (n->flags & 0x08) ? "true" : "false",
             (n->flags & 0x10) ? "true" : "false", (unsigned)n->segment,
             (double)n->x_cm / 100.0, (double)n->y_cm / 100.0,
             (double)n->z_cm / 100.0, (double)yaw_deg,
             (double)n->distance_cm / 100.0, (double)n->meters_cm / 100.0,
             conf_s, (unsigned)n->vio_state, (unsigned)n->tracking,
             (unsigned)n->alarm, age_s, (unsigned)n->landmarks,
             (unsigned)n->lost_frames, (unsigned)n->crc_err, (unsigned)n->frames_ok);
}

static esp_err_t state_handler(httpd_req_t *req)
{
    static char buf[1024];
    static char neo_js[640];
    wifi_sta_list_t sta;
    int client_num = 0;
    if (esp_wifi_ap_get_sta_list(&sta) == ESP_OK) client_num = sta.num;
    int64_t up_ms = esp_timer_get_time() / 1000;
    int64_t age = -1;
    if (app_uwb_last_us() > 0) age = (esp_timer_get_time() - app_uwb_last_us()) / 1000;
    app_neo_state_t neo;
    app_neo_get(&neo);
    neo_json(neo_js, sizeof(neo_js), &neo);
    snprintf(buf, sizeof(buf),
             "{\"up\":%lld,\"heap\":%u,\"cli\":%d,"
             "\"led\":%s,\"color\":\"%c\","
             "\"dist\":%d,\"raw\":%d,\"snr\":%d,\"age\":%lld,\"frames\":%u,"
             "%s}",
             (long long)up_ms, (unsigned)esp_get_free_heap_size(), client_num,
             app_led_is_on() ? "true" : "false", app_led_get_color(),
             app_uwb_dist_cm(), app_uwb_dist_raw(), app_uwb_snr_db(),
             (long long)age, (unsigned)app_uwb_frames(), neo_js);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t led_handler(httpd_req_t *req)
{
    char query[48] = {0};
    char val[8];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "on", val, sizeof(val)) == ESP_OK)
            app_led_set_on(val[0] == '1');
        if (httpd_query_key_value(query, "c", val, sizeof(val)) == ESP_OK)
            app_led_set_color(val[0]);
        ESP_LOGI(TAG, "led -> %s color=%c", app_led_is_on() ? "ON" : "OFF", app_led_get_color());
    }
    app_led_flush();
    return state_handler(req);
}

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

static void wifi_init_ap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    wifi_config_t wc = {
        .ap = {
            .ssid = AP_SSID,
            .ssid_len = strlen(AP_SSID),
            .password = AP_PASS,
            .max_connection = AP_MAX_CONNECTION,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .channel = AP_CHANNEL,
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

void app_web_init(void)
{
    wifi_init_ap();
    start_webserver();
}
