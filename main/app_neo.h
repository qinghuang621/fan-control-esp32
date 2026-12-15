#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/*
 * Neo 数传协议（车端 -> 地面站）接收解析
 *
 * 链路：Neo（数据源）-> 车端 -> E32 发 -> 无线 -> E32 收 -> TTL -> ESP32 UART2
 * 帧格式（小端）：
 *   AA 55 | type(1) | seq(1) | len(1) | payload(len) | crc16(2)
 *   type 0x01 位姿帧  len=18  总长 25
 *   type 0x02 状态帧  len=7   总长 14
 *   CRC16 Modbus（多项式 0xA001，初值 0xFFFF），覆盖 type..payload 末尾
 *
 * 一次串口 read 可能带 2~3 个完整帧，也可能只有半帧——喂字节流即可，内部缓冲。
 */
typedef struct {
    /* 链路状态 */
    bool     link_up;          /* 1s 内收到过有效帧 */
    bool     has_pose;         /* 收到过 0x01 */
    bool     has_status;       /* 收到过 0x02 */

    /* ---- 0x01 位姿帧 ---- */
    uint8_t  flags;            /* bit0 VALID / bit1 ACTIVE / bit2 NEW_ORIGIN / bit3 PARTIAL / bit4 AXES_BODY */
    uint8_t  state;            /* 0 offline / 1 connecting / 2 waiting / 3 valid / 4 error */
    uint8_t  segment;          /* 轨迹分段号 */
    int16_t  x_cm;             /* 起点坐标系，向前为正 */
    int16_t  y_cm;             /* 向左为正 */
    int16_t  z_cm;             /* 向上为正 */
    int16_t  yaw_raw;          /* 0.01°，逆时针为正，int16 会在 ±327.68° 回绕 */
    uint16_t distance_cm;      /* 到起点三维直线距离 */
    uint32_t meters_cm;        /* 本次巡检累计行程 */
    uint8_t  confidence;       /* 0~100；255 = 未知 */
    uint8_t  pose_seq;

    /* ---- 0x02 状态扩展帧 ---- */
    uint8_t  vio_state;        /* 0 stopped / 1 starting / 2 running / 3 stopping / 4 restarting / 5 unknown */
    uint8_t  tracking;         /* 0 invalid / 1 initializing / 2 valid / 3 unknown */
    uint8_t  alarm;            /* bit0 CALIBRATION_REQUIRED / bit1 WARNING / bit2 ERROR */
    uint16_t age_ms;           /* 最新位姿样本年龄；65535 = 未知 */
    uint16_t landmarks;        /* 当前环境点数量 0~3200 */
    uint8_t  status_seq;

    /* ---- 统计 ---- */
    uint32_t frames_ok;        /* 通过 CRC 的帧数（两型合计） */
    uint32_t crc_err;          /* CRC 失败次数 */
    uint32_t lost_frames;      /* seq 跳变累计（每种 type 各自统计） */
    int64_t  ts_us;            /* 最后一帧时间（esp_timer） */
} app_neo_state_t;

/* 初始化 UART2 + 启动接收任务。失败返回错误，不影响其它功能 */
esp_err_t app_neo_init(void);

/* 线程安全拷贝当前状态，并实时计算 link_up */
void app_neo_get(app_neo_state_t *out);

/*
 * 用协议文档里的 4 条样例帧自测解析器（含粘包/半包/坏 CRC 用例）。
 * 返回通过的检查项数，总项数 = 7。
 */
uint32_t app_neo_selftest(void);
