#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
    int64_t  ts_us;
} can_frame_t;

/* 采样点：ESP-IDF 默认 80%，CiA 301 在 1Mbps 下推荐 87.5%，两者差 7.5% 会互相收错 */
typedef enum {
    CAN_SP_875 = 0,   /* 87.5%，CiA 推荐 */
    CAN_SP_80  = 1,   /* 80%，ESP-IDF 默认 */
} can_sample_point_t;

/* 安装并启动 TWAI。baud 支持 125k/250k/500k/1M，其它值返回 ESP_ERR_INVALID_ARG */
esp_err_t app_can_init(uint32_t baud, bool loopback);

/* 同上，但显式指定采样点 */
esp_err_t app_can_init_sp(uint32_t baud, bool loopback, can_sample_point_t sp);

/* 停止并卸载驱动，之后可以换波特率或模式重新 init */
esp_err_t app_can_uninstall(void);

esp_err_t app_can_send(const can_frame_t *frame);
bool      app_can_receive(can_frame_t *out, uint32_t timeout_ms);

uint32_t app_can_error_count(void);
uint32_t app_can_rx_count(void);

/*
 * loopback 自测：发 n 帧并逐帧校验回环内容，返回成功帧数。
 * 需要在 loopback 模式下调用（init 时 loopback=true）。
 */
uint32_t app_can_selftest(uint32_t n);
