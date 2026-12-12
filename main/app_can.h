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

/* 安装并启动 TWAI。baud 支持 125k/250k/500k/1M，其它值返回 ESP_ERR_INVALID_ARG */
esp_err_t app_can_init(uint32_t baud, bool loopback);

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
