#pragma once

#include <stdbool.h>
#include <stdint.h>

/* 控制模式（网页顶部的 手动/自动 切换） */
#define CANOPEN_CTRL_MANUAL   0
#define CANOPEN_CTRL_AUTO     1

/* 下发给轮询任务的命令（HTTP 只登记，不直接操作 CAN） */
typedef enum {
    CANOPEN_CMD_NONE = 0,
    CANOPEN_CMD_ENABLE,
    CANOPEN_CMD_DISABLE,
    CANOPEN_CMD_FAULT_RESET,       /* 0x6040 = 0x0080 故障复位 */
    CANOPEN_CMD_SELECT_SPEED,      /* 手动模式切到速度模式 0x6060=3 */
    CANOPEN_CMD_SELECT_TORQUE,     /* 手动模式切到转矩模式 0x6060=4 */
    CANOPEN_CMD_SET_SPEED,         /* arg = 目标速度 0x60FF，counts/s，可负 */
    CANOPEN_CMD_SET_TORQUE,        /* arg = 目标转矩 0x6071，千分比，可负 */
    CANOPEN_CMD_SET_ILIM,          /* arg = 电流上限，mA */
    CANOPEN_CMD_CTRL_MANUAL,
    CANOPEN_CMD_CTRL_AUTO,
} canopen_cmd_t;

/* 驱动器实时状态快照。轮询任务写，HTTP 只读缓存，双方不碰 CAN */
typedef struct {
    bool     online;        /* 最近一轮轮询是否成功 */
    uint16_t statusword;    /* 0x6041 CiA 402 状态字 */
    int32_t  position;      /* 0x6064 实际位置（编码器计数） */
    int32_t  velocity;      /* 0x606C 实际速度（counts/s） */
    int32_t  current;       /* 0x6078 实际电流（额定电流的千分比） */
    int32_t  torque_actual; /* 0x6077 实际转矩，0.1% 额定 */
    int32_t  torque_rated;  /* 0x6076 额定转矩，mN·m */
    int32_t  rated_current; /* 0x6075 额定电流（驱动单位，多数是 mA） */
    int32_t  bus_voltage;   /* 0x6079 母线电压（多数是 mV） */
    uint16_t error_reg;     /* 0x1001 错误寄存器 */
    uint16_t error_code;    /* 0x603F 错误码 */
    uint8_t  ctrl_mode;     /* 0 手动 / 1 自动 */
    uint8_t  selected_mode; /* 手动模式选择：3 速度 / 4 转矩 */
    uint8_t  mode_display;  /* 0x6061 当前运行模式显示 */
    int32_t  target_speed;  /* 0x60FF 当前目标速度 */
    int32_t  target_torque; /* 0x6071 当前目标转矩（千分比） */
    int32_t  max_current;   /* 0x6073 电流上限（0x6075 的千分比） */
    bool     torque_guard;  /* 转矩模式超速保护已触发 */
    int64_t  age_ms;        /* 距最近一次成功的毫秒数 */
    uint32_t ok_count;      /* 成功轮询次数 */
    uint32_t err_count;     /* 失败轮询次数 */
    const char *last_cmd;   /* 最近执行的命令名，NULL = 还没执行过 */
    int      last_cmd_ok;   /* 1 成功 / -1 失败 */
} canopen_status_t;

/* 启动轮询任务（每 200ms 读一轮）。node 传 CAN_NODE_ID */
void app_canopen_start(uint8_t node);

/* 取当前快照，任意任务可调用 */
void app_canopen_get(canopen_status_t *out);

/* 登记一条命令，由轮询任务在下一周期执行；arg 含义见 canopen_cmd_t */
void app_canopen_request(canopen_cmd_t cmd, int32_t arg);

/* 只读一个对象（调试用）。总线访问内部串行化，可与轮询共存 */
bool app_canopen_read_obj(uint16_t index, uint8_t sub, uint32_t *value);

/* 写一个对象（调试用）。字节宽度按对象推断：0x6060=1、0x6040=2、其余=4 */
bool app_canopen_write_obj(uint16_t index, uint8_t sub, uint32_t value);

/* ---- 厂商对象区扫描（只读，后台任务执行） ---- */
#define CANOPEN_SCAN_MAX   48

typedef struct {
    uint16_t index;
    uint32_t value;
} canopen_scan_hit_t;

void app_canopen_scan_start(void);
void app_canopen_scan_restart(void);
bool app_canopen_scan_running(void);
uint16_t app_canopen_scan_progress(void);
int  app_canopen_scan_count(void);
const canopen_scan_hit_t *app_canopen_scan_hits(void);

/* 读 0x1003 历史故障，返回条数，-1 表示读不到 */
int app_canopen_read_history(uint16_t *codes, int max);

/* 状态字翻译成可读名（内部复用 app_cia402） */
const char *app_canopen_state(uint16_t statusword);
