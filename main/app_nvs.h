#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/*
 * 固件参数（NVS 持久化）
 *
 * 设计取舍：每个参数用独立的 key，而不是整组塞一个 blob。
 * 原因：固件迭代时结构体会加字段，一组 key 能平滑过渡（新 key 缺了给默认值），
 * 整组 blob 一旦长度变化，旧数据全部作废。
 *
 * float 在 NVS 里没有原生类型，统一用 4 字节 blob 装。
 */
typedef struct {
    /* --- 张力设定 --- */
    float    target_tension_n;      /* 目标张力，N */
    float    tension_min_n;         /* 允许下限，N */
    float    tension_max_n;         /* 允许上限，N */

    /* --- 机械参数 --- */
    float    reel_dia_empty_mm;     /* 空卷筒直径，mm */
    float    reel_dia_full_mm;      /* 满卷筒直径，mm */
    float    gear_ratio;            /* 减速比 i（电机转速 / 卷筒转速） */
    float    efficiency;            /* 传动效率 η，0~1 */
    float    t_rated_nm;            /* 电机额定转矩，N·m */

    /* --- 控制环 --- */
    float    kp;                    /* 比例增益 */
    float    ki;                    /* 积分增益 */
    float    kd;                    /* 微分增益 */
    uint32_t ctrl_period_ms;        /* 控制周期，ms */
} app_params_t;

/* 填充出厂默认值（不写 NVS） */
void app_params_defaults(app_params_t *p);

/*
 * 从 NVS 读取。首次运行（namespace 不存在）会写入默认值并返回 ESP_OK。
 * 单个 key 缺失时用默认值补，不影响其它参数——这是分组存 key 的核心收益。
 */
esp_err_t app_params_load(app_params_t *p);

/* 整组写入并 commit */
esp_err_t app_params_save(const app_params_t *p);

/* 抹掉整个 namespace，下次 load 会重建默认值 */
esp_err_t app_params_reset(void);

/* 范围检查；越界时打印哪一项不对并返回 false */
bool app_params_validate(const app_params_t *p);

/* 打印当前参数，方便看日志 */
void app_params_dump(const app_params_t *p);
