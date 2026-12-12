#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * CiA 402 状态字（Statusword）位定义
 * 注意 bit0 是 Ready to switch on，不是 Switched on——差一个词，看代码时别混
 */
#define CIA402_SW_READY_TO_SWITCH_ON    (1u << 0)
#define CIA402_SW_SWITCHED_ON           (1u << 1)
#define CIA402_SW_OPERATION_ENABLED     (1u << 2)
#define CIA402_SW_FAULT                 (1u << 3)
#define CIA402_SW_VOLTAGE_ENABLED       (1u << 4)
#define CIA402_SW_QUICK_STOP            (1u << 5)
#define CIA402_SW_SWITCH_ON_DISABLED    (1u << 6)
#define CIA402_SW_WARNING               (1u << 7)

/*
 * 状态字掩码匹配值
 * CiA 402 的判据是「status & 0x6F 等于某个定值」，不是若干个 bit 的与组合。
 * 用定值匹配才不会因为厂商对 bit4/bit5 的实现差异而误判。
 */
#define CIA402_ST_MASK                  0x6Fu
#define CIA402_ST_SWITCH_ON_DISABLED    0x40u
#define CIA402_ST_READY_TO_SWITCH_ON    0x21u
#define CIA402_ST_SWITCHED_ON           0x23u
#define CIA402_ST_OPERATION_ENABLED     0x27u
#define CIA402_ST_QUICK_STOP_ACTIVE     0x07u
#define CIA402_ST_FAULT_REACTION        0x0Fu
#define CIA402_ST_FAULT                 0x08u

/* CiA 402 控制字（Controlword）命令 */
#define CIA402_CW_SHUTDOWN              0x0006u
#define CIA402_CW_SWITCH_ON             0x0007u
#define CIA402_CW_ENABLE_OP             0x000Fu
#define CIA402_CW_DISABLE_VOLTAGE       0x0000u
#define CIA402_CW_QUICK_STOP            0x0002u
#define CIA402_CW_FAULT_RESET           0x0080u

/* 旧命名兼容（历史代码里用过） */
#define CIA402_STATUS_FAULT              CIA402_SW_FAULT
#define CIA402_STATUS_SWITCH_ON          CIA402_SW_READY_TO_SWITCH_ON
#define CIA402_STATUS_SWITCHED_ON        CIA402_SW_SWITCHED_ON
#define CIA402_STATUS_OPERATION_ENABLED  CIA402_SW_OPERATION_ENABLED
#define CIA402_STATUS_VOLTAGE_ENABLED    CIA402_SW_VOLTAGE_ENABLED
#define CIA402_STATUS_QUICK_STOP         CIA402_SW_QUICK_STOP
#define CIA402_STATUS_SWITCH_ON_DISABLED CIA402_SW_SWITCH_ON_DISABLED
#define CIA402_STATUS_WARNING            CIA402_SW_WARNING

/* 根据当前状态字，返回下一步应该下发的控制字 */
uint16_t app_cia402_next_control_word(uint16_t status_word);

/* 同上的带错检查版本；status_word 处于 Fault 时返回 false（需先复位） */
bool app_cia402_build_control_word(uint16_t status_word,
                                   uint16_t *control_word);

/* 状态字 bit3 = Fault */
bool app_cia402_faulted(uint16_t status_word);

/* 把状态字翻译成可读状态名，用于日志 */
const char *app_cia402_state_name(uint16_t status_word);
