#include "app_canopen.h"

#include <string.h>

#include "app_can.h"
#include "app_config.h"
#include "app_cia402.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "CANOPEN";

#define POLL_INTERVAL_MS   200
#define SDO_TIMEOUT_MS     100
#define SDO_SCAN_TIMEOUT_MS 15
#define LOG_INTERVAL_MS    500

static canopen_status_t s_status;
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_bus_lock;
static uint8_t s_node;

/* 命令队列（单槽）：HTTP 写，轮询任务取走执行 */
static portMUX_TYPE s_cmd_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile canopen_cmd_t s_pending = CANOPEN_CMD_NONE;
static volatile int32_t s_pending_arg = 0;

/* 控制层状态：手动/自动、手动选择的运行模式、转矩模式超速保护 */
static volatile uint8_t s_ctrl_mode = CANOPEN_CTRL_MANUAL;
static volatile uint8_t s_manual_mode = (CAN_OPERATION_MODE == 4) ? 4 : 3;
static volatile bool s_torque_guard = false;

void app_canopen_request(canopen_cmd_t cmd, int32_t arg)
{
    if (cmd != CANOPEN_CMD_NONE) {
        portENTER_CRITICAL(&s_cmd_mux);
        s_pending_arg = arg;
        s_pending = cmd;
        portEXIT_CRITICAL(&s_cmd_mux);
    }
}

const char *app_canopen_state(uint16_t statusword)
{
    return app_cia402_state_name(statusword);
}

void app_canopen_get(canopen_status_t *out)
{
    if (out == NULL) {
        return;
    }

    if (s_lock != NULL && xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        *out = s_status;
        xSemaphoreGive(s_lock);
    } else {
        *out = s_status;   /* 拿不到锁也给个可能半新半旧的值，不阻塞 HTTP */
    }

    if (out->age_ms > 0) {
        out->age_ms = (esp_timer_get_time() - out->age_ms) / 1000;
    } else {
        out->age_ms = -1;   /* 还没成功过一次 */
    }
}

/* 丢掉接收队列里的残留帧，避免上一轮的迟到应答被这一轮误认 */
static void drain_rx(void)
{
    can_frame_t drop;
    while (app_can_receive(&drop, 0)) {
        /* 丢弃 */
    }
}

/*
 * SDO 快速传输读对象（CiA 301 expedited upload）。
 * 响应必须同时匹配「索引 + 子索引」才认，否则上一条超时后的迟到应答
 * 会被下一条当成自己的结果，整串读取就会错位一格。
 */
static bool sdo_read_raw(uint8_t node, uint16_t index, uint8_t sub, uint32_t *value, uint32_t timeout_ms)
{
    drain_rx();

    can_frame_t req = {
        .id   = 0x600u + node,
        .dlc  = 8,
        .data = { 0x40,
                  (uint8_t)(index & 0xFFu), (uint8_t)(index >> 8),
                  sub, 0, 0, 0, 0 },
    };

    if (app_can_send(&req) != ESP_OK) {
        return false;
    }

    const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        can_frame_t rx;
        if (!app_can_receive(&rx, 10)) {
            continue;
        }
        if (rx.id != (0x580u + node) || rx.dlc < 8) {
            continue;
        }

        /* 索引/子索引对不上就是别人的应答，跳过 */
        const uint16_t rsp_index = (uint16_t)rx.data[1] | ((uint16_t)rx.data[2] << 8);
        if (rsp_index != index || rx.data[3] != sub) {
            continue;
        }

        const uint8_t cmd = rx.data[0];

        if (cmd == 0x80) {                  /* SDO abort */
            return false;
        }
        if ((cmd & 0xE0u) != 0x40u || (cmd & 0x02u) == 0) {
            return false;                   /* 非快速传输 */
        }

        const uint8_t bytes = (uint8_t)(4u - ((cmd >> 2) & 0x03u));
        uint32_t v = 0;
        for (uint8_t i = 0; i < bytes; i++) {
            v |= (uint32_t)rx.data[4 + i] << (8 * i);
        }
        *value = v;
        return true;
    }

    return false;
}

/* 一次完整 SDO 事务期间独占总线，避免和 HTTP 的调试读取互相打断 */
static bool sdo_read(uint8_t node, uint16_t index, uint8_t sub, uint32_t *value)
{
    if (s_bus_lock == NULL ||
        xSemaphoreTake(s_bus_lock, pdMS_TO_TICKS(500)) != pdTRUE) {
        return sdo_read_raw(node, index, sub, value, SDO_TIMEOUT_MS);
    }
    const bool ok = sdo_read_raw(node, index, sub, value, SDO_TIMEOUT_MS);
    xSemaphoreGive(s_bus_lock);
    return ok;
}

/* 扫描用：短超时，避免不存在的对象把时间拖光 */
static bool sdo_read_quick(uint8_t node, uint16_t index, uint8_t sub, uint32_t *value)
{
    if (s_bus_lock == NULL ||
        xSemaphoreTake(s_bus_lock, pdMS_TO_TICKS(500)) != pdTRUE) {
        return sdo_read_raw(node, index, sub, value, SDO_SCAN_TIMEOUT_MS);
    }
    const bool ok = sdo_read_raw(node, index, sub, value, SDO_SCAN_TIMEOUT_MS);
    xSemaphoreGive(s_bus_lock);
    return ok;
}

/* 读一个对象，成功返回 true 并写入 value */
static bool read_obj(uint8_t node, uint16_t index, uint8_t sub, uint32_t *value)
{
    return sdo_read(node, index, sub, value);
}

/* SDO 快速传输写对象，bytes 取 1/2/4 */
static bool sdo_write_raw(uint8_t node, uint16_t index, uint8_t sub, uint32_t value,
                          uint8_t bytes, uint32_t timeout_ms)
{
    drain_rx();

    uint8_t cmd;
    if (bytes == 4)      cmd = 0x23u;
    else if (bytes == 2) cmd = 0x2Bu;
    else                 cmd = 0x2Fu;

    can_frame_t req = {
        .id   = 0x600u + node,
        .dlc  = 8,
        .data = { cmd,
                  (uint8_t)(index & 0xFFu), (uint8_t)(index >> 8), sub,
                  (uint8_t)(value & 0xFFu),
                  (uint8_t)((value >> 8) & 0xFFu),
                  (uint8_t)((value >> 16) & 0xFFu),
                  (uint8_t)((value >> 24) & 0xFFu) },
    };

    if (app_can_send(&req) != ESP_OK) {
        return false;
    }

    const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        can_frame_t rx;
        if (!app_can_receive(&rx, 10)) {
            continue;
        }
        if (rx.id != (0x580u + node) || rx.dlc < 8) {
            continue;
        }

        const uint16_t rsp_index = (uint16_t)rx.data[1] | ((uint16_t)rx.data[2] << 8);
        if (rsp_index != index || rx.data[3] != sub) {
            continue;
        }

        if (rx.data[0] == 0x80u) {
            ESP_LOGW(TAG, "SDO abort 写 0x%04X:%u code=0x%08X",
                     (unsigned)index, (unsigned)sub,
                     (unsigned)(rx.data[4] | ((uint32_t)rx.data[5] << 8) |
                                ((uint32_t)rx.data[6] << 16) | ((uint32_t)rx.data[7] << 24)));
            return false;
        }
        return rx.data[0] == 0x60u;   /* 0x60 = 写成功 */
    }

    return false;
}

static bool sdo_write_long(uint8_t node, uint16_t index, uint8_t sub, uint32_t value,
                           uint8_t bytes, uint32_t timeout_ms)
{
    if (s_bus_lock == NULL ||
        xSemaphoreTake(s_bus_lock, pdMS_TO_TICKS(timeout_ms + 500)) != pdTRUE) {
        return sdo_write_raw(node, index, sub, value, bytes, timeout_ms);
    }
    const bool ok = sdo_write_raw(node, index, sub, value, bytes, timeout_ms);
    xSemaphoreGive(s_bus_lock);
    return ok;
}

static bool sdo_write(uint8_t node, uint16_t index, uint8_t sub, uint32_t value, uint8_t bytes)
{
    return sdo_write_long(node, index, sub, value, bytes, SDO_TIMEOUT_MS);
}

static uint16_t read_status(uint8_t node)
{
    uint32_t v = 0;
    if (!sdo_read(node, 0x6041, 0, &v)) {
        return 0xFFFFu;
    }
    return (uint16_t)(v & 0xFFFFu);
}

/* 写一拍控制字，并等状态字落到期望状态 */
static bool control_word_step(uint8_t node, uint16_t cw,
                              uint16_t mask, uint16_t expect, uint32_t wait_ms)
{
    if (!sdo_write(node, 0x6040, 0, cw, 2)) {
        ESP_LOGW(TAG, "写控制字 0x%04X 失败", (unsigned)cw);
        return false;
    }

    const int64_t deadline = esp_timer_get_time() + (int64_t)wait_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        vTaskDelay(pdMS_TO_TICKS(20));
        const uint16_t sw = read_status(node);
        if (sw != 0xFFFFu && (sw & mask) == expect) {
            return true;
        }
    }
    return false;
}

/*
 * CiA 402 使能：Shutdown -> SwitchOn -> EnableOperation
 * 先把目标（速度/转矩）清 0 再使能，使能瞬间电机不会动。
 * mode: 3 = 速度模式（0x60FF），4 = 转矩模式（0x6071）
 */
static bool motor_enable(uint8_t node, uint8_t mode)
{
    const uint16_t sw = read_status(node);
    if (sw == 0xFFFFu) {
        ESP_LOGE(TAG, "读状态字失败，放弃使能");
        return false;
    }
    ESP_LOGI(TAG, "使能前 %s (0x%04X)，模式 %s", app_cia402_state_name(sw), (unsigned)sw,
             (mode == 4) ? "转矩" : "速度");

    if (app_cia402_faulted(sw)) {
        ESP_LOGW(TAG, "有故障，先发故障复位 0x0080");
        sdo_write(node, 0x6040, 0, CIA402_CW_FAULT_RESET, 2);
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    if (mode == 4) {
        /* 转矩模式：目标转矩先清 0，使能瞬间不会出力 */
        if (!sdo_write(node, 0x6060, 0, 4, 1)) {
            ESP_LOGW(TAG, "0x6060 写转矩模式失败，继续尝试");
        }
        sdo_write(node, 0x6071, 0, 0, 2);
    } else {
        /* 速度模式：目标速度先清 0 */
        if (!sdo_write(node, 0x6060, 0, 3, 1)) {
            ESP_LOGW(TAG, "0x6060 写速度模式失败，继续尝试");
        }
        sdo_write(node, 0x60FF, 0, 0, 4);
    }

    if (!control_word_step(node, CIA402_CW_SHUTDOWN, CIA402_ST_MASK,
                           CIA402_ST_READY_TO_SWITCH_ON, 300)) {
        ESP_LOGW(TAG, "Shutdown -> ReadyToSwitchOn 未达成");
    }
    if (!control_word_step(node, CIA402_CW_SWITCH_ON, CIA402_ST_MASK,
                           CIA402_ST_SWITCHED_ON, 300)) {
        ESP_LOGW(TAG, "SwitchOn -> SwitchedOn 未达成");
    }
    if (!control_word_step(node, CIA402_CW_ENABLE_OP, CIA402_ST_MASK,
                           CIA402_ST_OPERATION_ENABLED, 500)) {
        ESP_LOGE(TAG, "EnableOperation 失败，当前 %s (0x%04X)",
                 app_cia402_state_name(read_status(node)), (unsigned)read_status(node));
        return false;
    }

    ESP_LOGI(TAG, "已使能（%s模式），目标为 0，电机不应转动", (mode == 4) ? "转矩" : "速度");
    return true;
}

static bool motor_disable(uint8_t node)
{
    sdo_write(node, 0x60FF, 0, 0, 4);                       /* 清目标速度 */
    sdo_write(node, 0x6071, 0, 0, 2);                       /* 清目标转矩 */
    const bool ok = sdo_write(node, 0x6040, 0, CIA402_CW_SHUTDOWN, 2);
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "已失能（Shutdown）");
    return ok;
}

/* 故障复位：写 0x6040=0x0080，确认状态字不再带 Fault */
static bool motor_fault_reset(uint8_t node)
{
    const uint16_t sw = read_status(node);
    if (sw == 0xFFFFu) {
        ESP_LOGE(TAG, "读状态字失败，无法复位");
        return false;
    }
    if (!app_cia402_faulted(sw)) {
        ESP_LOGI(TAG, "当前无故障（%s），无需复位", app_cia402_state_name(sw));
        return true;
    }
    if (!sdo_write(node, 0x6040, 0, CIA402_CW_FAULT_RESET, 2)) {
        ESP_LOGE(TAG, "写故障复位 0x0080 失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(120));
    const uint16_t sw2 = read_status(node);
    const bool ok = (sw2 != 0xFFFFu) && !app_cia402_faulted(sw2);
    ESP_LOGI(TAG, "故障复位后 %s (0x%04X)：%s", app_cia402_state_name(sw2),
             (unsigned)sw2, ok ? "成功" : "失败");
    return ok;
}

/*
 * 上电只打一次：把「不接动力线也能读」的关键信息列出来。
 * 0x6502 是标准对象「支持的驱动模式」位图，直接决定能不能用转矩模式。
 */
static void boot_dump(uint8_t node)
{
    uint32_t v = 0;

    if (sdo_read(node, 0x6502, 0, &v)) {
        char modes[96] = {0};
        /* 位义见 DS402 0x6502：bit0=pp bit1=vl bit2=pv bit3=tq bit5=hm
           bit6=ip bit7=csp bit8=csv bit9=cst（默认 0x3ED，即以上全支持） */
        if (v & (1u << 0))  strncat(modes, "PP ", sizeof(modes) - strlen(modes) - 1);
        if (v & (1u << 1))  strncat(modes, "VL ", sizeof(modes) - strlen(modes) - 1);
        if (v & (1u << 2))  strncat(modes, "PV(速度) ", sizeof(modes) - strlen(modes) - 1);
        if (v & (1u << 3))  strncat(modes, "TQ(转矩) ", sizeof(modes) - strlen(modes) - 1);
        if (v & (1u << 5))  strncat(modes, "HM ", sizeof(modes) - strlen(modes) - 1);
        if (v & (1u << 6))  strncat(modes, "IP ", sizeof(modes) - strlen(modes) - 1);
        if (v & (1u << 7))  strncat(modes, "CSP ", sizeof(modes) - strlen(modes) - 1);
        if (v & (1u << 8))  strncat(modes, "CSV ", sizeof(modes) - strlen(modes) - 1);
        if (v & (1u << 9))  strncat(modes, "CST(转矩) ", sizeof(modes) - strlen(modes) - 1);
        ESP_LOGI(TAG, "0x6502 支持模式 = 0x%08X  [%s]", (unsigned)v, modes);
    } else {
        ESP_LOGW(TAG, "0x6502 不支持（无法预知可用模式）");
    }

    if (sdo_read(node, 0x6075, 0, &v)) {
        ESP_LOGI(TAG, "0x6075 额定电流 = %u", (unsigned)v);
    }
    if (sdo_read(node, 0x6073, 0, &v)) {
        ESP_LOGI(TAG, "0x6073 最大电流 = %u", (unsigned)v);
    }
    if (sdo_read(node, 0x6079, 0, &v)) {
        ESP_LOGI(TAG, "0x6079 母线电压 = %u", (unsigned)v);
    }
    if (sdo_read(node, 0x1016, 1, &v)) {
        ESP_LOGI(TAG, "0x1016:1 心跳消费者 = 0x%08X（主站掉线监控）", (unsigned)v);
    } else {
        ESP_LOGW(TAG, "0x1016 无心跳消费者：主站掉线时驱动器不会自动停机");
    }
    if (sdo_read(node, 0x100A, 0, &v)) {
        ESP_LOGI(TAG, "0x100A 固件版本 = 0x%08X", (unsigned)v);
    }
}

/*
 * 写入电机铭牌参数和限流。
 * 实测 0x6075/0x6076/0x6073 掉电不保存（驱动器会回到出厂默认 2120/2120/50000），
 * 所以每次驱动器上线都要写一遍；0x6073 必须在 0x6075 写成铭牌值之后再换算。
 */
static void apply_motor_config(uint8_t node)
{
#if (CAN_MOTOR_RATED_CURRENT_MA > 0) || (CAN_MOTOR_RATED_TORQUE_MNM > 0)
    {
#if CAN_MOTOR_RATED_CURRENT_MA > 0
        bool rated_ok = false;
        for (int i = 0; i < 3 && !rated_ok; i++) {
            uint32_t cur = 0;
            if (sdo_write(node, 0x6075, 0, CAN_MOTOR_RATED_CURRENT_MA, 4) &&
                sdo_read(node, 0x6075, 0, &cur) &&
                cur == CAN_MOTOR_RATED_CURRENT_MA) {
                rated_ok = true;
            } else {
                vTaskDelay(pdMS_TO_TICKS(120));
            }
        }
        ESP_LOGI(TAG, "额定电流 0x6075 = %u mA：%s",
                 (unsigned)CAN_MOTOR_RATED_CURRENT_MA, rated_ok ? "成功" : "失败");
#endif
#if CAN_MOTOR_RATED_TORQUE_MNM > 0
        bool torque_ok = false;
        for (int i = 0; i < 3 && !torque_ok; i++) {
            uint32_t cur = 0;
            if (sdo_write(node, 0x6076, 0, CAN_MOTOR_RATED_TORQUE_MNM, 4) &&
                sdo_read(node, 0x6076, 0, &cur) &&
                cur == CAN_MOTOR_RATED_TORQUE_MNM) {
                torque_ok = true;
            } else {
                vTaskDelay(pdMS_TO_TICKS(120));
            }
        }
        ESP_LOGI(TAG, "额定转矩 0x6076 = %u mNm：%s",
                 (unsigned)CAN_MOTOR_RATED_TORQUE_MNM, torque_ok ? "成功" : "失败");
#endif
    }
#endif

#if CAN_MAX_CURRENT_MA > 0
    {
        uint32_t rated = 0;
        bool have_rated = false;
        for (int i = 0; i < 5 && !have_rated; i++) {
            have_rated = sdo_read(node, 0x6075, 0, &rated) && rated > 0;
            if (!have_rated) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
        }
        if (have_rated) {
            bool ok = false;
            const uint32_t permille =
                (uint32_t)(((uint64_t)CAN_MAX_CURRENT_MA * 1000ULL + rated / 2) / rated);
            for (int i = 0; i < 3 && !ok; i++) {
                uint32_t cur = 0;
                if (sdo_write(node, 0x6073, 0, permille, 4) &&
                    sdo_read(node, 0x6073, 0, &cur) &&
                    cur == permille) {
                    ok = true;
                } else {
                    vTaskDelay(pdMS_TO_TICKS(120));
                }
            }
            ESP_LOGI(TAG, "限流 %u mA -> 0x6073=%u（0x6075 额定 %u mA 的千分比）：%s",
                     (unsigned)CAN_MAX_CURRENT_MA, (unsigned)permille,
                     (unsigned)rated, ok ? "成功" : "失败（需检查 0x6073）");
        } else {
            ESP_LOGW(TAG, "限流未设置：读不到 0x6075 额定电流");
        }
    }
#endif
}

static void poll_task(void *arg)
{
    const uint8_t node = (uint8_t)(uintptr_t)arg;

    ESP_LOGI(TAG, "轮询节点 %u，周期 %d ms", (unsigned)node, POLL_INTERVAL_MS);
    boot_dump(node);
    apply_motor_config(node);

    int64_t next_cfg_try_ms = 0;
    int64_t next_log = 0;

    while (1) {
        /* 先执行登记的命令：全部在轮询任务里做，HTTP 只登记 */
        canopen_cmd_t cmd;
        int32_t arg;
        portENTER_CRITICAL(&s_cmd_mux);
        cmd = s_pending;
        arg = s_pending_arg;
        s_pending = CANOPEN_CMD_NONE;
        portEXIT_CRITICAL(&s_cmd_mux);

        if (cmd != CANOPEN_CMD_NONE) {
            const char *name = "none";
            bool cmd_ok = false;

            switch (cmd) {
            case CANOPEN_CMD_ENABLE:
                name = "enable";
                if (s_ctrl_mode == CANOPEN_CTRL_MANUAL) {
                    cmd_ok = motor_enable(node, s_manual_mode);
                    if (cmd_ok) {
                        s_torque_guard = false;
                    }
                } else {
                    ESP_LOGW(TAG, "自动控制尚未接入，拒绝使能");
                }
                break;

            case CANOPEN_CMD_DISABLE:
                name = "disable";
                cmd_ok = motor_disable(node);
                s_torque_guard = false;
                break;

            case CANOPEN_CMD_FAULT_RESET:
                name = "reset";
                cmd_ok = motor_fault_reset(node);
                break;

            case CANOPEN_CMD_SELECT_SPEED:
            case CANOPEN_CMD_SELECT_TORQUE: {
                const uint8_t mode = (cmd == CANOPEN_CMD_SELECT_TORQUE) ? 4 : 3;
                name = (mode == 4) ? "select_torque" : "select_speed";
                if (s_ctrl_mode != CANOPEN_CTRL_MANUAL) {
                    ESP_LOGW(TAG, "自动控制尚未接入，忽略模式切换");
                    break;
                }
                /* 先失能再切模式，避免带负载运行时直接换模式；SDO 偶发超时就重试 */
                motor_disable(node);
                for (int i = 0; i < 3 && !cmd_ok; i++) {
                    cmd_ok = sdo_write(node, 0x6060, 0, mode, 1);
                    if (!cmd_ok) {
                        vTaskDelay(pdMS_TO_TICKS(100));
                    }
                }
                if (cmd_ok) {
                    s_manual_mode = mode;
                    s_torque_guard = false;
                }
                ESP_LOGI(TAG, "选择手动模式 %s：%s",
                         (mode == 4) ? "转矩(0x6060=4)" : "速度(0x6060=3)",
                         cmd_ok ? "成功" : "失败");
                break;
            }

            case CANOPEN_CMD_SET_SPEED: {
                name = "set_speed";
                if (s_ctrl_mode == CANOPEN_CTRL_MANUAL) {
                    const uint16_t sw = read_status(node);
                    const bool enabled = (sw != 0xFFFFu) &&
                        ((sw & CIA402_ST_MASK) == CIA402_ST_OPERATION_ENABLED);
                    if (enabled || arg == 0) {
                        cmd_ok = sdo_write(node, 0x60FF, 0, (uint32_t)arg, 4);
                        ESP_LOGI(TAG, "目标速度 0x60FF = %ld counts/s（%.1f rpm）：%s",
                                 (long)arg, (double)arg * 60.0 / (double)CAN_ENCODER_CPR,
                                 cmd_ok ? "成功" : "失败");
                    } else {
                        ESP_LOGW(TAG, "电机未使能，忽略目标速度 %ld counts/s", (long)arg);
                    }
                }
                break;
            }

            case CANOPEN_CMD_SET_TORQUE: {
                name = "set_torque";
                if (s_ctrl_mode == CANOPEN_CTRL_MANUAL) {
                    const uint16_t sw = read_status(node);
                    const bool enabled = (sw != 0xFFFFu) &&
                        ((sw & CIA402_ST_MASK) == CIA402_ST_OPERATION_ENABLED);
                    if (arg > 1000) arg = 1000;
                    if (arg < -1000) arg = -1000;
                    if (enabled || arg == 0) {
                        cmd_ok = sdo_write(node, 0x6071, 0, (uint32_t)(arg & 0xFFFF), 2);
                        if (cmd_ok) {
                            s_torque_guard = false;
                        }
                        ESP_LOGI(TAG, "目标转矩 0x6071 = %ld‰：%s",
                                 (long)arg, cmd_ok ? "成功" : "失败");
                    } else {
                        ESP_LOGW(TAG, "电机未使能，忽略目标转矩 %ld‰", (long)arg);
                    }
                }
                break;
            }

            case CANOPEN_CMD_SET_ILIM: {
                name = "set_ilim";
                if (s_ctrl_mode != CANOPEN_CTRL_MANUAL) {
                    break;
                }
                uint32_t rated = (uint32_t)s_status.rated_current;
                if (rated == 0) {
                    sdo_read(node, 0x6075, 0, &rated);
                }
                if (rated > 0) {
                    if (arg < 100) arg = 100;
                    if (arg > CAN_MAX_CURRENT_MA) arg = CAN_MAX_CURRENT_MA;
                    const uint32_t permille =
                        (uint32_t)(((uint64_t)(uint32_t)arg * 1000ULL + rated / 2) / rated);
                    cmd_ok = sdo_write(node, 0x6073, 0, permille, 4);
                    ESP_LOGI(TAG, "限流 %ld mA -> 0x6073 = %u：%s",
                             (long)arg, (unsigned)permille, cmd_ok ? "成功" : "失败");
                } else {
                    ESP_LOGW(TAG, "设置限流失败：读不到 0x6075 额定电流");
                }
                break;
            }

            case CANOPEN_CMD_CTRL_MANUAL:
                name = "manual";
                s_ctrl_mode = CANOPEN_CTRL_MANUAL;
                cmd_ok = true;
                break;

            case CANOPEN_CMD_CTRL_AUTO:
                name = "auto";
                /* 自动控制算法尚未接入：切自动前先失能，避免电机处于未知控制状态 */
                if (s_ctrl_mode == CANOPEN_CTRL_MANUAL) {
                    motor_disable(node);
                }
                s_ctrl_mode = CANOPEN_CTRL_AUTO;
                s_torque_guard = false;
                cmd_ok = true;
                break;

            default:
                break;
            }

            if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
                s_status.last_cmd = name;
                s_status.last_cmd_ok = cmd_ok ? 1 : -1;
                xSemaphoreGive(s_lock);
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }

        canopen_status_t s;
        uint32_t v = 0;

        s.online        = false;
        s.statusword    = 0;
        s.position      = 0;
        s.velocity      = 0;
        s.current       = 0;
        s.torque_actual = 0;
        s.torque_rated  = 0;
        s.error_reg     = 0;
        s.rated_current = 0;
        s.bus_voltage   = 0;
        s.error_code    = 0;
        s.mode_display  = 0;
        s.target_speed  = 0;
        s.target_torque = 0;
        s.max_current   = 0;

        bool ok = read_obj(node, 0x6041, 0, &v);
        if (ok) {
            s.statusword = (uint16_t)(v & 0xFFFFu);

            if (read_obj(node, 0x6064, 0, &v)) s.position = (int32_t)v;
            if (read_obj(node, 0x606C, 0, &v)) s.velocity = (int32_t)v;
            if (read_obj(node, 0x6078, 0, &v)) s.current  = (int32_t)(int16_t)(v & 0xFFFFu);
            if (read_obj(node, 0x6077, 0, &v)) s.torque_actual = (int32_t)(int16_t)(v & 0xFFFFu);
            if (read_obj(node, 0x6076, 0, &v)) s.torque_rated  = (int32_t)v;
            if (read_obj(node, 0x1001, 0, &v)) s.error_reg     = (uint16_t)(v & 0xFFFFu);
            if (read_obj(node, 0x6075, 0, &v)) s.rated_current = (int32_t)v;
            if (read_obj(node, 0x6079, 0, &v)) s.bus_voltage   = (int32_t)v;
            if (read_obj(node, 0x603F, 0, &v)) s.error_code    = (uint16_t)(v & 0xFFFFu);
            if (read_obj(node, 0x6061, 0, &v)) s.mode_display  = (uint8_t)(v & 0xFFu);
            if (read_obj(node, 0x60FF, 0, &v)) s.target_speed  = (int32_t)v;
            if (read_obj(node, 0x6071, 0, &v)) s.target_torque = (int32_t)(int16_t)(v & 0xFFFFu);
            if (read_obj(node, 0x6073, 0, &v)) s.max_current   = (int32_t)v;

            /* 转矩模式软件限速：空载恒转矩会一直加速到驱动器超速保护 */
            if (s_ctrl_mode == CANOPEN_CTRL_MANUAL && s_manual_mode == 4 &&
                !s_torque_guard &&
                ((s.statusword & CIA402_ST_MASK) == CIA402_ST_OPERATION_ENABLED) &&
                (s.velocity > CAN_TORQUE_SPEED_LIMIT_CS ||
                 s.velocity < -CAN_TORQUE_SPEED_LIMIT_CS)) {
                sdo_write(node, 0x6071, 0, 0, 2);
                s_torque_guard = true;
                ESP_LOGW(TAG, "转矩模式软件限速触发：vel=%ld counts/s 超过 %d rpm，已清零 0x6071",
                         (long)s.velocity, CAN_TORQUE_SPEED_LIMIT_RPM);
            }
        }

#if CAN_MOTOR_RATED_CURRENT_MA > 0
        /*
         * ESP32 比驱动器先上电、或驱动器掉电重启时，开机写的铭牌参数会丢。
         * 发现 0x6075 不是铭牌值时自动补写一遍（3 秒冷却，避免写失败时刷屏）。
         */
        if (ok && s.rated_current != CAN_MOTOR_RATED_CURRENT_MA) {
            const int64_t now_ms = esp_timer_get_time() / 1000;
            if (now_ms >= next_cfg_try_ms) {
                next_cfg_try_ms = now_ms + 3000;
                ESP_LOGW(TAG, "0x6075=%ld 不是铭牌值 %u，重新写入电机参数",
                         (long)s.rated_current, (unsigned)CAN_MOTOR_RATED_CURRENT_MA);
                apply_motor_config(node);
            }
        }
#endif

        s.ctrl_mode     = s_ctrl_mode;
        s.selected_mode = s_manual_mode;
        s.torque_guard  = s_torque_guard;

        if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
            s.online = ok;
            /* 只在成功时刷新时间戳，失败时让它继续变老 */
            if (ok) {
                s.age_ms = esp_timer_get_time();
            } else {
                s.age_ms = s_status.age_ms;
            }
            uint32_t ok_n = s_status.ok_count;
            uint32_t err_n = s_status.err_count;
            if (ok && !s_status.online) {
                ok_n = 0;       /* 重新连上：清掉离线期间累计的失败次数 */
                err_n = 0;
            }
            s.ok_count  = ok_n + (ok ? 1u : 0u);
            s.err_count = err_n + (ok ? 0u : 1u);
            s.last_cmd    = s_status.last_cmd;
            s.last_cmd_ok = s_status.last_cmd_ok;
            s_status = s;
            xSemaphoreGive(s_lock);
        }

        const int64_t now = esp_timer_get_time() / 1000;
        if (now >= next_log) {
            next_log = now + LOG_INTERVAL_MS;
            if (ok) {
                ESP_LOGI(TAG, "%-18s sw=0x%04X pos=%ld vel=%ld cur=%ld ec=0x%04X ok=%u err=%u",
                         app_canopen_state(s.statusword), (unsigned)s.statusword,
                         (long)s.position, (long)s.velocity, (long)s.current,
                         (unsigned)s.error_code,
                         (unsigned)s.ok_count, (unsigned)s.err_count);
            } else {
                ESP_LOGW(TAG, "节点 %u 无响应  ok=%u err=%u",
                         (unsigned)node, (unsigned)s.ok_count, (unsigned)s.err_count);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(POLL_INTERVAL_MS));
    }
}

void app_canopen_start(uint8_t node)
{
    s_node = node;

    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            ESP_LOGE(TAG, "互斥锁创建失败");
            return;
        }
    }
    if (s_bus_lock == NULL) {
        s_bus_lock = xSemaphoreCreateMutex();
        if (s_bus_lock == NULL) {
            ESP_LOGE(TAG, "总线锁创建失败");
            return;
        }
    }

    if (xTaskCreate(poll_task, "canopen", 4096, (void *)(uintptr_t)node, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "轮询任务创建失败");
    }
}

bool app_canopen_read_obj(uint16_t index, uint8_t sub, uint32_t *value)
{
    if (value == NULL) {
        return false;
    }
    return sdo_read(s_node, index, sub, value);
}

bool app_canopen_write_obj(uint16_t index, uint8_t sub, uint32_t value)
{
    uint8_t bytes = 4;
    if (index == 0x6060) {
        bytes = 1;              /* 运行模式是 int8 */
    } else if (index == 0x6040) {
        bytes = 2;              /* 控制字是 uint16 */
    }
    if (index == 0x1010) {
        /* 保存参数要擦写 Flash，驱动器应答比普通 SDO 慢，给 1.5 秒超时 */
        return sdo_write_long(s_node, index, sub, value, bytes, 1500);
    }
    return sdo_write(s_node, index, sub, value, bytes);
}

/* ---------- 厂商对象区扫描 ---------- */

static volatile bool     s_scan_running;
static volatile bool     s_scan_done;
static volatile uint16_t s_scan_progress;
static volatile int      s_scan_count;
static canopen_scan_hit_t s_scan_hits[CANOPEN_SCAN_MAX];

static void scan_task(void *arg)
{
    (void)arg;

    s_scan_count = 0;
    s_scan_progress = 0;
    s_scan_done = false;
    s_scan_running = true;
    ESP_LOGI(TAG, "开始扫描厂商对象区 0x2000~0x21FF（只读）");

    for (uint32_t idx = 0x2000; idx <= 0x21FF; idx++) {
        uint32_t v = 0;
        if (sdo_read_quick(s_node, (uint16_t)idx, 0, &v)) {
            const int n = s_scan_count;
            if (n < CANOPEN_SCAN_MAX) {
                s_scan_hits[n].index = (uint16_t)idx;
                s_scan_hits[n].value = v;
                s_scan_count = n + 1;
                ESP_LOGI(TAG, "  0x%04X = 0x%08X (%u)",
                         (unsigned)idx, (unsigned)v, (unsigned)v);
            }
        }
        s_scan_progress = (uint16_t)idx;
        vTaskDelay(pdMS_TO_TICKS(1));    /* 让轮询任务能插进来 */
    }

    s_scan_running = false;
    s_scan_done = true;
    ESP_LOGI(TAG, "扫描完成，命中 %d 个对象", s_scan_count);
    vTaskDelete(NULL);
}

void app_canopen_scan_start(void)
{
    /* 已经在跑，或已经扫过了（结果还在），就不再重来 */
    if (s_scan_running || s_scan_done) {
        return;
    }
    if (xTaskCreate(scan_task, "can_scan", 4096, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "扫描任务创建失败");
    }
}

void app_canopen_scan_restart(void)
{
    if (s_scan_running) {
        return;
    }
    s_scan_done = false;
    s_scan_count = 0;
    app_canopen_scan_start();
}

bool app_canopen_scan_running(void) { return s_scan_running; }
uint16_t app_canopen_scan_progress(void) { return s_scan_progress; }
int app_canopen_scan_count(void) { return s_scan_count; }
const canopen_scan_hit_t *app_canopen_scan_hits(void) { return s_scan_hits; }

/* 读 0x1003 历史故障：子索引 0 是条数，1..n 是故障码 */
int app_canopen_read_history(uint16_t *codes, int max)
{
    if (codes == NULL || max <= 0) {
        return -1;
    }

    uint32_t cnt = 0;
    if (!sdo_read(s_node, 0x1003, 0, &cnt)) {
        return -1;
    }
    if (cnt > (uint32_t)max) {
        cnt = (uint32_t)max;
    }

    int n = 0;
    for (uint32_t i = 1; i <= cnt; i++) {
        uint32_t v = 0;
        if (sdo_read(s_node, 0x1003, (uint8_t)i, &v)) {
            codes[n++] = (uint16_t)(v & 0xFFFFu);
        }
    }
    return n;
}
