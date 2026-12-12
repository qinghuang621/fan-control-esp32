#pragma once

#define PIN_CAN_TX              8
#define PIN_CAN_RX              9
#define CAN_BAUD                500000
#define CAN_NODE_ID             1
#define CAN_LOOPBACK_DEFAULT    1       /* 1 = loopback 自发自收（无收发器时用）；接硬件后改 0 */

/* 上电是否跑一次 CAN loopback 自测。1=跑（打印结果，不阻断启动），0=不跑 */
#define CAN_SELFTEST_ON_BOOT    1
