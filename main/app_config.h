#pragma once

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
