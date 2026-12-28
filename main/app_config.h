#pragma once

/* UART_NUM_x 在本文件里被引用，显式包含避免依赖调用方的包含顺序 */
#include "driver/uart.h"

/* ---- CAN（实测自 D2 驱动器：500kbps / 节点 127 / 采样点 87.5%） ---- */
#define PIN_CAN_TX              8
#define PIN_CAN_RX              9
#define CAN_BAUD                500000
#define CAN_NODE_ID             127     /* 实测本机驱动器节点号 127（不是默认 1） */
#define CAN_LOOPBACK_DEFAULT    0       /* 1 = loopback 自发自收（无收发器时用）；接硬件后改 0 */

/* 1 = 87.5%（CiA 301 推荐，实测本机驱动器用这个）；0 = 80%（ESP-IDF 默认，本机收不到） */
#define CAN_SAMPLE_POINT_875    1

/*
 * 使能时写入的运行模式（0x6060）：
 *   3 = PV 轮廓速度，用 0x60FF 给目标速度，适合验证转向和转速
 *   4 = TQ 轮廓转矩，用 0x6071 给目标转矩，张力控制用
 * 实测这台驱动器支持 4（虽然 0x6502 位图里没标，是厂家填错了）
 */
#define CAN_OPERATION_MODE      3

/*
 * 开机自动写入的最大电流（0x6073，单位 mA）。0 = 不写。
 * 这台驱动器不接受标准 0x1010 保存，所以不靠它掉电保存，
 * 改成每次上电由 ESP32 写一遍，结果可预期。
 */
#define CAN_MAX_CURRENT_MA      11000

/* 上电是否跑一次 CAN loopback 自测。normal 模式下没有 ACK 会失败，保持 0 */
#define CAN_SELFTEST_ON_BOOT    0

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

/*
 * 同时连一个外部 WiFi（手机热点 / 路由器）。
 * STA_SSID 留空 = 只开 AP 热点。
 * 填了之后是 APSTA 双模：热点照旧能用，同时 ESP32 从对方 DHCP 拿一个 IP，
 * 串口会打印出来，网页底部也会显示。IP 每次启动可能变，认串口那行。
 */
#define STA_SSID                "iqooneo11"
#define STA_PASS                "12345678"
