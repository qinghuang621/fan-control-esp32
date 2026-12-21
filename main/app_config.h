#pragma once

/* UART_NUM_x 在本文件里被引用，显式包含避免依赖调用方的包含顺序 */
#include "driver/uart.h"

#define PIN_CAN_TX              8
#define PIN_CAN_RX              9
#define CAN_BAUD                500000
#define CAN_NODE_ID             1
#define CAN_LOOPBACK_DEFAULT    1       /* 1 = loopback 自发自收（无收发器时用）；接硬件后改 0 */

/* 上电是否跑一次 CAN loopback 自测。1=跑（打印结果，不阻断启动），0=不跑 */
#define CAN_SELFTEST_ON_BOOT    1

/* ---- Neo 数传（E32-433T30D 接收端 TTL，接 UART2） ---- */
#define PIN_NEO_RX              17      /* E32 TXD -> ESP32 RX */
#define PIN_NEO_TX              18      /* ESP32 TX -> E32 RXD（只收时可留空） */
#define NEO_BAUD                9600
/* 1 = 上电喂文档里的样例帧自测解析器（不需要数传模块到位） */
#define NEO_SELFTEST_ON_BOOT    1

#define NEO_UART_PORT           UART_NUM_2

/* 板载 WS2812（v1.1 是 GPIO38，v1.0 是 GPIO48） */
#define LED_GPIO                38
#define LED_RES_HZ              10000000
#define LED_T0H_TICKS           3
#define LED_T0L_TICKS           9
#define LED_T1H_TICKS           9
#define LED_T1L_TICKS           3
#define LED_MEM_BLOCK_SYMBOLS   48
#define LED_TRANS_QUEUE_DEPTH   4

/* UWB 串口 */
#define UWB_UART_PORT           UART_NUM_1
#define UWB_TX_GPIO             5       /* ESP32 -> UWB RXD（只收数据可以不接） */
#define UWB_RX_GPIO             4       /* UWB TXD -> ESP32 */
#define UWB_BAUD                921600
#define UWB_RX_BUFFER_SIZE      2048
#define UWB_READ_BUFFER_SIZE    256
#define UWB_LINE_MAX            128
#define UWB_PRINT_MS            200     /* 串口打印间隔(ms)；改 0 = 每帧都打（33Hz 会刷屏） */
#define UWB_MEDIAN_WIN          5       /* 中值滤波窗，5 点约 60ms 延迟（33Hz 下 2 帧） */

/* WiFi AP */
#define AP_SSID                 "ESP32-FanCtrl"
#define AP_PASS                 "12345678"
#define AP_MAX_CONNECTION       4
#define AP_CHANNEL              1
