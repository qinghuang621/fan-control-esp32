#include "app_neo.h"

#include <string.h>

#include "app_config.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "NEO";

#define NEO_UART_PORT       UART_NUM_2
#define NEO_BUF_MAX         512
#define NEO_LINK_TIMEOUT_US 1000000LL      /* 超过 1s 没完整帧 = 链路中断 */

static app_neo_state_t s_st;
static SemaphoreHandle_t s_mtx;
static uint8_t  s_buf[NEO_BUF_MAX];
static size_t   s_len;

/* ---------------- 小工具 ---------------- */

static uint16_t crc16_modbus(const uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int j = 0; j < 8; j++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static int16_t rd_i16(const uint8_t *p)
{
    return (int16_t)rd_u16(p);
}

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void lock_state(void)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
}

static void unlock_state(void)
{
    xSemaphoreGive(s_mtx);
}

/* ---------------- 帧分发 ---------------- */

static void handle_frame(const uint8_t *f, uint8_t type)
{
    lock_state();
    app_neo_state_t *s = &s_st;

    if (type == 0x01) {
        const uint8_t *p = f + 5;

        /* seq 跳变 = 丢帧（u8 回绕，按无符号差值算） */
        if (s->has_pose) {
            uint8_t d = (uint8_t)(f[3] - s->pose_seq);
            if (d > 1) {
                s->lost_frames += (uint32_t)(d - 1);
            }
        }
        s->pose_seq = f[3];

        s->flags       = p[0];
        s->state       = p[1];
        s->segment     = p[2];
        s->x_cm        = rd_i16(p + 3);
        s->y_cm        = rd_i16(p + 5);
        s->z_cm        = rd_i16(p + 7);
        s->yaw_raw     = rd_i16(p + 9);
        s->distance_cm = rd_u16(p + 11);
        s->meters_cm   = rd_u32(p + 13);
        s->confidence  = p[17];
        s->has_pose    = true;

    } else if (type == 0x02) {
        const uint8_t *p = f + 5;

        if (s->has_status) {
            uint8_t d = (uint8_t)(f[3] - s->status_seq);
            if (d > 1) {
                s->lost_frames += (uint32_t)(d - 1);
            }
        }
        s->status_seq = f[3];

        s->vio_state = p[0];
        s->tracking  = p[1];
        s->alarm     = p[2];
        s->age_ms    = rd_u16(p + 3);
        s->landmarks = rd_u16(p + 5);
        s->has_status = true;
    }

    s->frames_ok++;
    s->ts_us = esp_timer_get_time();
    unlock_state();
}

/* ---------------- 字节流解帧 ---------------- */

/*
 * 喂入任意长度的字节流，内部循环切帧：
 *   找 AA55 -> 读 type/len 定总长 -> 等够 -> CRC 校验 -> 出帧 -> 继续
 * 边界：半帧留在缓冲；非法头跳 1 字节；坏 CRC 跳 1 字节重新找头。
 */
static void neo_feed(const uint8_t *data, size_t n)
{
    if (data == NULL || n == 0) {
        return;
    }

    /* 追加（防溢出：丢弃最旧的部分，保留最近数据） */
    if (n > NEO_BUF_MAX) {
        data += (n - NEO_BUF_MAX);
        n = NEO_BUF_MAX;
    }
    if (s_len + n > NEO_BUF_MAX) {
        size_t drop = s_len + n - NEO_BUF_MAX;
        memmove(s_buf, s_buf + drop, s_len - drop);
        s_len -= drop;
    }
    memcpy(s_buf + s_len, data, n);
    s_len += n;

    for (;;) {
        /* 找帧头 */
        int start = -1;
        for (size_t i = 0; i + 1 < s_len; i++) {
            if (s_buf[i] == 0xAA && s_buf[i + 1] == 0x55) {
                start = (int)i;
                break;
            }
        }

        if (start < 0) {
            /* 没有帧头：保留最后一个字节（可能正好是被截断的 0xAA 前半） */
            if (s_len > 0) {
                s_buf[0] = s_buf[s_len - 1];
                s_len = 1;
            }
            return;
        }
        if (start > 0) {
            memmove(s_buf, s_buf + start, s_len - (size_t)start);
            s_len -= (size_t)start;
        }

        if (s_len < 5) {
            return;                 /* 头还没收全 */
        }

        uint8_t type = s_buf[2];
        uint8_t len  = s_buf[4];
        size_t  need;

        if (type == 0x01 && len == 18) {
            need = 25;
        } else if (type == 0x02 && len == 7) {
            need = 14;
        } else {
            /* 不认识的 type/len：跳过一个字节继续找头 */
            memmove(s_buf, s_buf + 1, s_len - 1);
            s_len--;
            continue;
        }

        if (s_len < need) {
            return;                 /* 半帧，等下次 */
        }

        uint16_t crc_rx = rd_u16(s_buf + need - 2);
        if (crc16_modbus(s_buf + 2, (size_t)3 + len) != crc_rx) {
            lock_state();
            s_st.crc_err++;
            unlock_state();

            memmove(s_buf, s_buf + 1, s_len - 1);
            s_len--;
            continue;
        }

        handle_frame(s_buf, type);

        memmove(s_buf, s_buf + need, s_len - need);
        s_len -= need;
    }
}

/* ---------------- UART + 任务 ---------------- */

static void neo_task(void *arg)
{
    (void)arg;
    uint8_t buf[256];

    for (;;) {
        int n = uart_read_bytes(NEO_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(50));
        if (n > 0) {
            neo_feed(buf, (size_t)n);
        }
    }
}

esp_err_t app_neo_init(void)
{
    s_mtx = xSemaphoreCreateMutex();
    if (s_mtx == NULL) {
        return ESP_ERR_NO_MEM;
    }

    memset(&s_st, 0, sizeof(s_st));
    s_len = 0;

    uart_config_t cfg = {
        .baud_rate  = NEO_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_param_config(NEO_UART_PORT, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "param_config: %s", esp_err_to_name(err));
        return err;
    }
    err = uart_set_pin(NEO_UART_PORT, PIN_NEO_TX, PIN_NEO_RX,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_pin: %s", esp_err_to_name(err));
        return err;
    }
    err = uart_driver_install(NEO_UART_PORT, 1024, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "driver_install: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "Neo UART%d baud=%d RX=GPIO%d TX=GPIO%d (via E32 TTL)",
             NEO_UART_PORT, NEO_BAUD, PIN_NEO_RX, PIN_NEO_TX);

#if NEO_SELFTEST_ON_BOOT
    app_neo_selftest();
#endif

    xTaskCreatePinnedToCore(neo_task, "neo", 4096, NULL, 7, NULL, 1);
    return ESP_OK;
}

/* ---------------- 对外读状态 ---------------- */

void app_neo_get(app_neo_state_t *out)
{
    if (out == NULL) {
        return;
    }

    lock_state();
    *out = s_st;
    unlock_state();

    out->link_up = (out->ts_us > 0) &&
                   ((esp_timer_get_time() - out->ts_us) < NEO_LINK_TIMEOUT_US);
}

/* ---------------- 样例帧自测 ---------------- */

/* 协议文档 §7 的 4 条样例帧（CRC 已用 Python 核对过） */
static const uint8_t SAMPLE_POSE_VALID[] = {
    0xAA, 0x55, 0x01, 0x01, 0x12, 0x13, 0x03, 0x02, 0x7B, 0x00, 0xD3, 0xFF,
    0x43, 0x00, 0x94, 0x11, 0x94, 0x00, 0xD2, 0x04, 0x00, 0x00, 0xFF, 0x70, 0x3C
};
static const uint8_t SAMPLE_POSE_OFFLINE[] = {
    0xAA, 0x55, 0x01, 0x02, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x8F, 0x13
};
static const uint8_t SAMPLE_STATUS_OK[] = {
    0xAA, 0x55, 0x02, 0x01, 0x07, 0x02, 0x02, 0x00, 0x0C, 0x00, 0x41, 0x01, 0x4D, 0x59
};
static const uint8_t SAMPLE_STATUS_OFFLINE[] = {
    0xAA, 0x55, 0x02, 0x02, 0x07, 0x05, 0x03, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0xDC, 0x5C
};

uint32_t app_neo_selftest(void)
{
    const uint32_t total = 7;
    uint32_t pass = 0;
    app_neo_state_t s;

    memset(&s_st, 0, sizeof(s_st));
    s_len = 0;

    /* 1. 有效位姿帧：x=1.23m y=-0.45m z=0.67m yaw=45.00° dist=1.48m meters=12.34m */
    neo_feed(SAMPLE_POSE_VALID, sizeof(SAMPLE_POSE_VALID));
    app_neo_get(&s);
    if (s.has_pose && s.state == 3 && s.flags == 0x13 && s.segment == 2 &&
        s.x_cm == 123 && s.y_cm == -45 && s.z_cm == 67 &&
        s.yaw_raw == 4500 && s.distance_cm == 148 && s.meters_cm == 1234 &&
        s.confidence == 255 && s.pose_seq == 1) {
        pass++;
    } else {
        ESP_LOGE(TAG, "selftest[1] pose valid FAIL");
    }

    /* 2. 状态扩展帧：running/valid/age=12ms/321 点 */
    neo_feed(SAMPLE_STATUS_OK, sizeof(SAMPLE_STATUS_OK));
    app_neo_get(&s);
    if (s.has_status && s.vio_state == 2 && s.tracking == 2 &&
        s.alarm == 0 && s.age_ms == 12 && s.landmarks == 321) {
        pass++;
    } else {
        ESP_LOGE(TAG, "selftest[2] status ok FAIL");
    }

    /* 3. 离线位姿帧：全 0 */
    neo_feed(SAMPLE_POSE_OFFLINE, sizeof(SAMPLE_POSE_OFFLINE));
    app_neo_get(&s);
    if (s.state == 0 && s.flags == 0 && s.x_cm == 0 && s.y_cm == 0 &&
        s.z_cm == 0 && s.confidence == 255) {
        pass++;
    } else {
        ESP_LOGE(TAG, "selftest[3] pose offline FAIL");
    }

    /* 4. 离线状态帧：vio=5 / tracking=3 / age=65535 / 0 点 */
    neo_feed(SAMPLE_STATUS_OFFLINE, sizeof(SAMPLE_STATUS_OFFLINE));
    app_neo_get(&s);
    if (s.vio_state == 5 && s.tracking == 3 && s.age_ms == 65535 && s.landmarks == 0) {
        pass++;
    } else {
        ESP_LOGE(TAG, "selftest[4] status offline FAIL");
    }

    /* 5. 粘包：两帧拼一起一次喂入 */
    memset(&s_st, 0, sizeof(s_st));
    s_len = 0;
    {
        uint8_t both[sizeof(SAMPLE_POSE_VALID) + sizeof(SAMPLE_STATUS_OK)];
        memcpy(both, SAMPLE_POSE_VALID, sizeof(SAMPLE_POSE_VALID));
        memcpy(both + sizeof(SAMPLE_POSE_VALID), SAMPLE_STATUS_OK, sizeof(SAMPLE_STATUS_OK));
        neo_feed(both, sizeof(both));
    }
    app_neo_get(&s);
    if (s.state == 3 && s.x_cm == 123 && s.vio_state == 2 && s.landmarks == 321) {
        pass++;
    } else {
        ESP_LOGE(TAG, "selftest[5] sticky frames FAIL");
    }

    /* 6. 半包：先喂 10 字节、再喂剩余 */
    memset(&s_st, 0, sizeof(s_st));
    s_len = 0;
    neo_feed(SAMPLE_POSE_VALID, 10);
    app_neo_get(&s);
    if (s.has_pose) {
        ESP_LOGE(TAG, "selftest[6] half frame parsed too early FAIL");
    } else {
        neo_feed(SAMPLE_POSE_VALID + 10, sizeof(SAMPLE_POSE_VALID) - 10);
        app_neo_get(&s);
        if (s.has_pose && s.x_cm == 123) {
            pass++;
        } else {
            ESP_LOGE(TAG, "selftest[6] half frame complete FAIL");
        }
    }

    /* 7. 坏 CRC 必须丢弃（改 x 的低字节） */
    memset(&s_st, 0, sizeof(s_st));
    s_len = 0;
    {
        uint8_t bad[sizeof(SAMPLE_POSE_VALID)];
        memcpy(bad, SAMPLE_POSE_VALID, sizeof(bad));
        bad[8] ^= 0xFF;
        neo_feed(bad, sizeof(bad));
    }
    app_neo_get(&s);
    if (!s.has_pose && s.crc_err == 1) {
        pass++;
    } else {
        ESP_LOGE(TAG, "selftest[7] bad crc FAIL (crc_err=%u)", (unsigned)s.crc_err);
    }

    /* 清掉测试状态 */
    memset(&s_st, 0, sizeof(s_st));
    s_len = 0;

    ESP_LOGI(TAG, "selftest: %u/%u passed", (unsigned)pass, (unsigned)total);
    return pass;
}
