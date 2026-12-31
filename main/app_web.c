#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "app_config.h"
#include "app_uwb.h"
#include "app_neo.h"
#include "app_canopen.h"
#include "app_web.h"

static const char *TAG = "WEB";

/* STA 连上热点后拿到的 IP，空字符串表示没连上 */
static char s_sta_ip[16];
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
             "\"ip\":\"%s\","
             "\"dist\":%d,\"raw\":%d,\"snr\":%d,\"age\":%lld,\"frames\":%u,"
             "%s}",
             (long long)up_ms, (unsigned)esp_get_free_heap_size(), client_num,
             s_sta_ip,
             app_uwb_dist_cm(), app_uwb_dist_raw(), app_uwb_snr_db(),
             (long long)age, (unsigned)app_uwb_frames(), neo_js);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

/* 驱动器状态：只读缓存，不在 HTTP 回调里操作 CAN */
static esp_err_t can_handler(httpd_req_t *req)
{
    static char buf[640];
    canopen_status_t s;
    app_canopen_get(&s);
    snprintf(buf, sizeof(buf),
             "{\"node\":%u,\"baud\":%u,\"online\":%s,\"state\":\"%s\",\"sw\":%u,"
             "\"pos\":%ld,\"vel\":%ld,\"cur\":%ld,\"ec\":%u,"
             "\"i_rated\":%ld,\"vbus\":%ld,\"tq\":%ld,\"tq_rated\":%ld,\"ereg\":%u,"
             "\"age\":%lld,\"ok\":%u,\"err\":%u,"
             "\"cmd\":\"%s\",\"cmd_ok\":%d,"
             "\"ctrl\":%u,\"sel\":%u,\"md\":%u,"
             "\"tspd\":%ld,\"ttq\":%ld,\"imax\":%ld,\"guard\":%s}",
             (unsigned)CAN_NODE_ID, (unsigned)CAN_BAUD,
             s.online ? "true" : "false",
             app_canopen_state(s.statusword), (unsigned)s.statusword,
             (long)s.position, (long)s.velocity, (long)s.current,
             (unsigned)s.error_code,
             (long)s.rated_current, (long)s.bus_voltage,
             (long)s.torque_actual, (long)s.torque_rated, (unsigned)s.error_reg,
             (long long)s.age_ms,
             (unsigned)s.ok_count, (unsigned)s.err_count,
             s.last_cmd ? s.last_cmd : "", s.last_cmd_ok,
             (unsigned)s.ctrl_mode, (unsigned)s.selected_mode, (unsigned)s.mode_display,
             (long)s.target_speed, (long)s.target_torque, (long)s.max_current,
             s.torque_guard ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

/* 只读对象浏览器：/api/can/obj?idx=6502&sub=0 （idx 按十六进制解析） */
static esp_err_t can_obj_handler(httpd_req_t *req)
{
    char query[64] = {0};
    char val[16];
    static char buf[192];

    uint32_t index = 0;
    uint32_t sub = 0;
    bool ok = false;
    uint32_t value = 0;

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "idx", val, sizeof(val)) == ESP_OK) {
            index = (uint32_t)strtoul(val, NULL, 16);
        }
        if (httpd_query_key_value(query, "sub", val, sizeof(val)) == ESP_OK) {
            sub = (uint32_t)strtoul(val, NULL, 16);
        }
        if (index > 0xFFFF) {
            index = 0;
        }
        if (index != 0) {
            ok = app_canopen_read_obj((uint16_t)index, (uint8_t)sub, &value);
        }
    }

    snprintf(buf, sizeof(buf),
             "{\"idx\":\"0x%04X\",\"sub\":%u,\"ok\":%s,\"value\":%u,\"hex\":\"0x%08X\"}",
             (unsigned)index, (unsigned)sub,
             ok ? "true" : "false", (unsigned)value, (unsigned)value);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

/* 写对象（白名单）：/api/can/set?idx=6073&val=10400 */
static esp_err_t can_set_handler(httpd_req_t *req)
{
    static const uint16_t kAllowed[] = {
        0x6073,   /* 最大电流（0x6075 的千分比） */
        0x6072,   /* 最大转矩（0x6076 的千分比） */
        0x6071,   /* 目标转矩（0x6076 的千分比） */
        0x6075,   /* 电机额定电流（mA），写 10400 按铭牌 10.4A */
        0x6076,   /* 电机额定转矩（mNm），写 1270 按铭牌 1.27N·m */
        0x60FF,   /* 目标速度 */
        0x6060,   /* 运行模式 */
        0x6040,   /* 控制字 */
        0x1010,   /* 保存参数（写签名 "save" = 0x65766173） */
    };

    char query[96] = {0};
    char val[20];
    static char buf[256];

    uint32_t index = 0;
    uint32_t sub = 0;
    uint32_t value = 0;
    bool allowed = false;

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "idx", val, sizeof(val)) == ESP_OK) {
            index = (uint32_t)strtoul(val, NULL, 16);
        }
        if (httpd_query_key_value(query, "sub", val, sizeof(val)) == ESP_OK) {
            sub = (uint32_t)strtoul(val, NULL, 16);
        }
        if (httpd_query_key_value(query, "val", val, sizeof(val)) == ESP_OK) {
            /* base 0：既能写十进制 11000，也能写 0x65766173 这种签名 */
            value = (uint32_t)strtoul(val, NULL, 0);
        }
        for (size_t i = 0; i < sizeof(kAllowed) / sizeof(kAllowed[0]); i++) {
            if ((uint32_t)kAllowed[i] == index) {
                allowed = true;
                break;
            }
        }
        /* 0x1010 是数组：子索引 0 只读（组数），保存要写子索引 1 */
        if (index == 0x1010 && sub == 0) {
            sub = 1;
        }
    }

    uint32_t before = 0;
    uint32_t after  = 0;
    bool ok = false;

    if (allowed) {
        app_canopen_read_obj((uint16_t)index, (uint8_t)sub, &before);
        ok = app_canopen_write_obj((uint16_t)index, (uint8_t)sub, value);
        app_canopen_read_obj((uint16_t)index, (uint8_t)sub, &after);
        ESP_LOGI(TAG, "写 0x%04X = %u -> %s (读回 %u)",
                 (unsigned)index, (unsigned)value, ok ? "OK" : "FAIL", (unsigned)after);
    }

    snprintf(buf, sizeof(buf),
             "{\"idx\":\"0x%04X\",\"allowed\":%s,\"ok\":%s,"
             "\"before\":%u,\"after\":%u,\"hex\":\"0x%08X\"}",
             (unsigned)index, allowed ? "true" : "false", ok ? "true" : "false",
             (unsigned)before, (unsigned)after, (unsigned)after);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

/* 厂商对象区扫描：第一次调用触发，之后轮询同一接口拿进度和结果 */
static esp_err_t can_scan_handler(httpd_req_t *req)
{
    static char buf[2240];
    char query[32] = {0};

    /* ?restart=1 强制重扫；否则只启动一次，之后单纯取结果 */
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        strstr(query, "restart=1") != NULL) {
        app_canopen_scan_restart();
    } else {
        app_canopen_scan_start();
    }

    int n = snprintf(buf, sizeof(buf),
                     "{\"running\":%s,\"progress\":%u,\"count\":%d,\"hits\":[",
                     app_canopen_scan_running() ? "true" : "false",
                     (unsigned)app_canopen_scan_progress(),
                     app_canopen_scan_count());

    const canopen_scan_hit_t *hits = app_canopen_scan_hits();
    const int count = app_canopen_scan_count();
    for (int i = 0; i < count && n > 0 && n < (int)sizeof(buf) - 64; i++) {
        n += snprintf(buf + n, sizeof(buf) - (size_t)n,
                      "%s{\"i\":\"0x%04X\",\"v\":%u,\"h\":\"0x%08X\"}",
                      (i == 0) ? "" : ",",
                      (unsigned)hits[i].index, (unsigned)hits[i].value,
                      (unsigned)hits[i].value);
    }
    if (n > 0 && n < (int)sizeof(buf) - 4) {
        snprintf(buf + n, sizeof(buf) - (size_t)n, "]}");
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

/* 错误寄存器 0x1001 + 历史故障 0x1003 */
static esp_err_t can_err_handler(httpd_req_t *req)
{
    static char buf[384];
    uint16_t codes[5] = { 0 };
    const int n = app_canopen_read_history(codes, 5);

    int off = snprintf(buf, sizeof(buf), "{\"count\":%d,\"codes\":[", n);
    for (int i = 0; i < n && off > 0 && off < (int)sizeof(buf) - 24; i++) {
        off += snprintf(buf + off, sizeof(buf) - (size_t)off,
                        "%s\"0x%04X\"", (i == 0) ? "" : ",", (unsigned)codes[i]);
    }
    if (off > 0 && off < (int)sizeof(buf) - 4) {
        snprintf(buf + off, sizeof(buf) - (size_t)off, "]}");
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

/* 登记高层控制命令，真正执行在 CAN 轮询任务里；val 为可选参数 */
static esp_err_t can_cmd_handler(httpd_req_t *req)
{
    char query[96] = {0};
    char op[24] = {0};

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "do", op, sizeof(op)) == ESP_OK) {
        char arg_s[24] = {0};
        int32_t arg = 0;
        if (httpd_query_key_value(query, "val", arg_s, sizeof(arg_s)) == ESP_OK) {
            arg = (int32_t)strtol(arg_s, NULL, 0);
        }

        if (strcmp(op, "enable") == 0) {
            app_canopen_request(CANOPEN_CMD_ENABLE, 0);
        } else if (strcmp(op, "disable") == 0) {
            app_canopen_request(CANOPEN_CMD_DISABLE, 0);
        } else if (strcmp(op, "reset") == 0) {
            app_canopen_request(CANOPEN_CMD_FAULT_RESET, 0);
        } else if (strcmp(op, "mode_speed") == 0) {
            app_canopen_request(CANOPEN_CMD_SELECT_SPEED, 0);
        } else if (strcmp(op, "mode_torque") == 0) {
            app_canopen_request(CANOPEN_CMD_SELECT_TORQUE, 0);
        } else if (strcmp(op, "speed") == 0) {
            app_canopen_request(CANOPEN_CMD_SET_SPEED, arg);
        } else if (strcmp(op, "torque") == 0) {
            app_canopen_request(CANOPEN_CMD_SET_TORQUE, arg);
        } else if (strcmp(op, "ilim") == 0) {
            app_canopen_request(CANOPEN_CMD_SET_ILIM, arg);
        } else if (strcmp(op, "manual") == 0) {
            app_canopen_request(CANOPEN_CMD_CTRL_MANUAL, 0);
        } else if (strcmp(op, "auto") == 0) {
            app_canopen_request(CANOPEN_CMD_CTRL_AUTO, 0);
        } else {
            ESP_LOGW(TAG, "未知 can cmd: %s", op);
        }
        ESP_LOGI(TAG, "can cmd -> %s (arg=%ld)", op, (long)arg);
    }

    return can_handler(req);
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
static const httpd_uri_t uri_can = {
    .uri = "/api/can", .method = HTTP_GET, .handler = can_handler,
};
static const httpd_uri_t uri_can_cmd = {
    .uri = "/api/can/cmd", .method = HTTP_GET, .handler = can_cmd_handler,
};
static const httpd_uri_t uri_can_obj = {
    .uri = "/api/can/obj", .method = HTTP_GET, .handler = can_obj_handler,
};
static const httpd_uri_t uri_can_set = {
    .uri = "/api/can/set", .method = HTTP_GET, .handler = can_set_handler,
};
static const httpd_uri_t uri_can_scan = {
    .uri = "/api/can/scan", .method = HTTP_GET, .handler = can_scan_handler,
};
static const httpd_uri_t uri_can_err = {
    .uri = "/api/can/err", .method = HTTP_GET, .handler = can_err_handler,
};

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_sta_ip[0] = '\0';
        ESP_LOGW(TAG, "STA 断开，重连 %s", STA_SSID);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *ev = (const ip_event_got_ip_t *)data;
        snprintf(s_sta_ip, sizeof(s_sta_ip), IPSTR, IP2STR(&ev->ip_info.ip));
        ESP_LOGI(TAG, "STA 已连 %s  ->  http://%s", STA_SSID, s_sta_ip);
    }
}

static void wifi_init_ap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    const bool use_sta = (STA_SSID[0] != '\0');
    if (use_sta) {
        esp_netif_create_default_wifi_sta();
    }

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
    ESP_ERROR_CHECK(esp_wifi_set_mode(use_sta ? WIFI_MODE_APSTA : WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));

    if (use_sta) {
        wifi_config_t ws = { 0 };
        strncpy((char *)ws.sta.ssid, STA_SSID, sizeof(ws.sta.ssid) - 1);
        strncpy((char *)ws.sta.password, STA_PASS, sizeof(ws.sta.password) - 1);
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &ws));
        ESP_ERROR_CHECK(esp_event_handler_instance_register(
            WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));
        ESP_ERROR_CHECK(esp_event_handler_instance_register(
            IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL));
    }

    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "AP started  SSID=%s  PASS=%s  http://192.168.4.1", AP_SSID, AP_PASS);
}

static void start_webserver(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;
    cfg.max_uri_handlers = 16;   /* 默认 8 个槽不够：现在注册了 9 个接口 */
    httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &cfg));
    httpd_register_uri_handler(server, &uri_root);
    httpd_register_uri_handler(server, &uri_state);
    httpd_register_uri_handler(server, &uri_can);
    httpd_register_uri_handler(server, &uri_can_cmd);
    httpd_register_uri_handler(server, &uri_can_obj);
    httpd_register_uri_handler(server, &uri_can_set);
    httpd_register_uri_handler(server, &uri_can_scan);
    httpd_register_uri_handler(server, &uri_can_err);
    httpd_register_uri_handler(server, &uri_favicon);
    ESP_LOGI(TAG, "HTTP server on port %d", cfg.server_port);
}

void app_web_init(void)
{
    wifi_init_ap();
    start_webserver();
}
