#include "app_cia402.h"

#include <stddef.h>

bool app_cia402_faulted(uint16_t status_word)
{
    return (status_word & CIA402_SW_FAULT) != 0;
}

const char *app_cia402_state_name(uint16_t status_word)
{
    if (app_cia402_faulted(status_word)) {
        return "Fault";
    }

    switch (status_word & CIA402_ST_MASK) {
        case CIA402_ST_SWITCH_ON_DISABLED: return "SwitchOnDisabled";
        case CIA402_ST_READY_TO_SWITCH_ON: return "ReadyToSwitchOn";
        case CIA402_ST_SWITCHED_ON:        return "SwitchedOn";
        case CIA402_ST_OPERATION_ENABLED:  return "OperationEnabled";
        case CIA402_ST_QUICK_STOP_ACTIVE:  return "QuickStopActive";
        case CIA402_ST_FAULT_REACTION:     return "FaultReaction";
        default:                           return "Unknown";
    }
}

/*
 * CiA 402 状态机：按状态字返回下一步控制字
 *
 * 判据用 status & 0x6F 与定值比对，这是标准做法。
 * 早期版本用「几个 bit 的与组合」判断，会在真实驱动器上误判：
 * 比如 SwitchedOn(0x23) 会先命中 OperationEnabled 的分支，跳过中间状态。
 */
uint16_t app_cia402_next_control_word(uint16_t status_word)
{
    /* Fault 优先：必须先发复位，其它控制字一律无效 */
    if (app_cia402_faulted(status_word)) {
        return CIA402_CW_FAULT_RESET;          /* 0x80 */
    }

    switch (status_word & CIA402_ST_MASK) {
        case CIA402_ST_SWITCH_ON_DISABLED:     /* 0x40 */
            return CIA402_CW_SHUTDOWN;         /* 0x06 */

        case CIA402_ST_READY_TO_SWITCH_ON:     /* 0x21 */
            return CIA402_CW_SWITCH_ON;        /* 0x07 */

        case CIA402_ST_SWITCHED_ON:            /* 0x23 */
            return CIA402_CW_ENABLE_OP;        /* 0x0F */

        case CIA402_ST_OPERATION_ENABLED:      /* 0x27 */
            return CIA402_CW_ENABLE_OP;        /* 0x0F，保持 */

        case CIA402_ST_QUICK_STOP_ACTIVE:      /* 0x07 */
            return CIA402_CW_SHUTDOWN;         /* 0x06，先退出快停 */

        case CIA402_ST_FAULT_REACTION:         /* 0x0F，故障反应中，等它落到 Fault */
            return CIA402_CW_DISABLE_VOLTAGE;  /* 0x00 */

        default:
            return CIA402_CW_DISABLE_VOLTAGE;
    }
}

/*
 * 带错检查版本。
 * 行为与早期版本有一处不同：Fault 状态下不再返回 false，
 * 而是正常给出 0x80（故障复位）指令——复位本身就是有效动作。
 * 返回 false 的唯一情况是 control_word 为空指针。
 */
bool app_cia402_build_control_word(uint16_t status_word,
                                   uint16_t *control_word)
{
    if (control_word == NULL) {
        return false;
    }

    *control_word = app_cia402_next_control_word(status_word);
    return true;
}
