#pragma once

#include <stdint.h>

/* UART_NUM_x 在本文件里被引用，显式包含避免依赖调用方的包含顺序 */
#include "driver/uart.h"

/* ---- CAN（实测自 D2 驱动器：500kbps / 节点 127 / 采样点 87.5%） ---- */
#define PIN_CAN_TX              8
#define PIN_CAN_RX              9
#define CAN_BAUD                500000
#define CAN_NODE_ID             127     /* 实测本机驱动器节点号 127（不是默认 1） */

/* 1 = 87.5%（CiA 301 推荐，实测本机驱动器用这个）；0 = 80%（ESP-IDF 默认，本机收不到） */
#define CAN_SAMPLE_POINT_875    1

/*
 * 上电默认的手动运行模式（0x6060），网页上可随时在速度/转矩之间切换：
 *   3 = PV 轮廓速度，用 0x60FF 给目标速度（counts/s），适合验证转向和转速
 *   4 = TQ 轮廓转矩，用 0x6071 给目标转矩（0.1% 额定），张力控制用
 * 0x6502 = 0x3ED 的位图里 bit3(tq)、bit9(cst) 都是置位的（DS402 默认值），
 * 之前日志里“没标转矩”是解码代码位偏移写错，不是驱动器不支持
 */
#define CAN_OPERATION_MODE      3

/* 17 位编码器：131072 counts/rev。实测 0x606C/0x60FF 单位是 counts/s */
#define CAN_ENCODER_CPR         131072

/*
 * 转矩模式下的软件限速（rpm）：
 * 空载给恒定转矩会一直加速（实测 200‰ 冲到 3840 rpm 触发驱动器 0x8382 超速保护），
 * 超过此值时 ESP32 自动把 0x6071 清 0，防止飞车。
 */
#define CAN_TORQUE_SPEED_LIMIT_RPM  600
#define CAN_TORQUE_SPEED_LIMIT_CS   ((int32_t)((int64_t)CAN_TORQUE_SPEED_LIMIT_RPM * CAN_ENCODER_CPR / 60))

/*
 * 最大电流上限（mA）。0 = 不写。
 * DS402 规定 0x6073 的单位是「0x6075 额定电流的千分比」，不是 mA：
 *   写入值 = 本值 * 1000 / 0x6075
 * （例：0x6075=2120 时直接写 11000 实际是 23.3A，所以上电时先换算再写）
 * 这台驱动器不支持标准 0x1010 保存，每次上电由 ESP32 重写一遍。
 */
#define CAN_MAX_CURRENT_MA      11000

/*
 * 电机铭牌值（DS402：0x6075 单位 mA、0x6076 单位 mNm）。0 = 不写。
 * 实测这台驱动器掉电会回到出厂默认 2120（CL[1]=2.12A），0x6075/0x6076 不会保存，
 * 所以每次上电由 ESP32 写成铭牌值；0x6073 的千分比换算依赖 0x6075。
 */
#define CAN_MOTOR_RATED_CURRENT_MA   10400   /* 铭牌 10.4 A */
#define CAN_MOTOR_RATED_TORQUE_MNM   1270    /* 铭牌 1.27 N·m */

/* ---- Neo 数传（E32-433T30D 接收端 TTL，接 UART2） ---- */
#define PIN_NEO_RX              17      /* E32 TXD -> ESP32 RX */
#define PIN_NEO_TX              18      /* ESP32 TX -> E32 RXD（只收时可留空） */
#define NEO_BAUD                9600
/* 1 = 上电喂文档里的样例帧自测解析器（不需要数传模块到位） */
#define NEO_SELFTEST_ON_BOOT    1

#define NEO_UART_PORT           UART_NUM_2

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
