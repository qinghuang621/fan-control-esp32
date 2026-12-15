#include "app_nvs.h"

#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "NVS";

#define NVS_NS          "fanctl"

/*
 * key 名一律 ≤15 字符（NVS_KEY_NAME_MAX_SIZE = 16，含结尾 \0）
 * float 没有原生类型，统一用 4 字节 blob 装
 */
#define K_TENSION       "tension"
#define K_TENSION_LO    "tension_lo"
#define K_TENSION_HI    "tension_hi"
#define K_DIA_EMPTY     "dia_empty"
#define K_DIA_FULL      "dia_full"
#define K_GEAR          "gear_ratio"
#define K_EFF           "efficiency"
#define K_T_RATED       "t_rated"
#define K_KP            "kp"
#define K_KI            "ki"
#define K_KD            "kd"
#define K_CTRL_MS       "ctrl_ms"

/* ---------------- float 读写封装 ---------------- */

static esp_err_t put_f32(nvs_handle_t h, const char *key, float v)
{
    return nvs_set_blob(h, key, &v, sizeof(float));
}

/*
 * 读不到、或长度不是 4 字节（数据损坏/旧格式），都返回默认值。
 * 这样单个 key 出问题不会连累其它参数。
 */
static float get_f32(nvs_handle_t h, const char *key, float def)
{
    float v = def;
    size_t len = sizeof(float);

    esp_err_t err = nvs_get_blob(h, key, &v, &len);
    if (err != ESP_OK || len != sizeof(float)) {
        return def;
    }
    return v;
}

/* ---------------- 默认值 ---------------- */

void app_params_defaults(app_params_t *p)
{
    memset(p, 0, sizeof(*p));

    p->target_tension_n  = 50.0f;
    p->tension_min_n     = 0.0f;
    p->tension_max_n     = 200.0f;

    p->reel_dia_empty_mm = 200.0f;
    p->reel_dia_full_mm  = 400.0f;
    p->gear_ratio        = 10.0f;
    p->efficiency        = 0.90f;
    p->t_rated_nm        = 1.27f;

    p->kp                = 2.0f;
    p->ki                = 0.05f;
    p->kd                = 0.0f;
    p->ctrl_period_ms    = 20;
}

/* ---------------- 加载 ---------------- */

esp_err_t app_params_load(app_params_t *p)
{
    app_params_defaults(p);

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READONLY, &h);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "namespace '%s' 不存在，写入默认值", NVS_NS);
        return app_params_save(p);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "open failed: %s", esp_err_to_name(err));
        return err;
    }

    p->target_tension_n  = get_f32(h, K_TENSION,    p->target_tension_n);
    p->tension_min_n     = get_f32(h, K_TENSION_LO, p->tension_min_n);
    p->tension_max_n     = get_f32(h, K_TENSION_HI, p->tension_max_n);

    p->reel_dia_empty_mm = get_f32(h, K_DIA_EMPTY,  p->reel_dia_empty_mm);
    p->reel_dia_full_mm  = get_f32(h, K_DIA_FULL,   p->reel_dia_full_mm);
    p->gear_ratio        = get_f32(h, K_GEAR,       p->gear_ratio);
    p->efficiency        = get_f32(h, K_EFF,        p->efficiency);
    p->t_rated_nm        = get_f32(h, K_T_RATED,    p->t_rated_nm);

    p->kp                = get_f32(h, K_KP,         p->kp);
    p->ki                = get_f32(h, K_KI,         p->ki);
    p->kd                = get_f32(h, K_KD,         p->kd);

    /* 读失败时不改值，保留默认 */
    nvs_get_u32(h, K_CTRL_MS, &p->ctrl_period_ms);

    nvs_close(h);

    if (!app_params_validate(p)) {
        ESP_LOGW(TAG, "参数越界，回退默认值并重写");
        app_params_defaults(p);
        app_params_save(p);
    }

    app_params_dump(p);
    return ESP_OK;
}

/* ---------------- 保存 ---------------- */

esp_err_t app_params_save(const app_params_t *p)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "open RW failed: %s", esp_err_to_name(err));
        return err;
    }

    put_f32(h, K_TENSION,    p->target_tension_n);
    put_f32(h, K_TENSION_LO, p->tension_min_n);
    put_f32(h, K_TENSION_HI, p->tension_max_n);

    put_f32(h, K_DIA_EMPTY,  p->reel_dia_empty_mm);
    put_f32(h, K_DIA_FULL,   p->reel_dia_full_mm);
    put_f32(h, K_GEAR,       p->gear_ratio);
    put_f32(h, K_EFF,        p->efficiency);
    put_f32(h, K_T_RATED,    p->t_rated_nm);

    put_f32(h, K_KP,         p->kp);
    put_f32(h, K_KI,         p->ki);
    put_f32(h, K_KD,         p->kd);

    nvs_set_u32(h, K_CTRL_MS, p->ctrl_period_ms);

    /* 没有 commit 的话，掉电后全部丢失——这是最常见的 NVS 坑 */
    err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "已保存 %d 项", 12);
    } else {
        ESP_LOGE(TAG, "commit failed: %s", esp_err_to_name(err));
    }
    return err;
}

/* ---------------- 复位 ---------------- */

esp_err_t app_params_reset(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;              /* 本来就没有，视作已复位 */
    }
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_erase_all(h);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);

    ESP_LOGI(TAG, "已复位: %s", esp_err_to_name(err));
    return err;
}

/* ---------------- 校验 ---------------- */

bool app_params_validate(const app_params_t *p)
{
    bool ok = true;

    if (p->tension_max_n <= p->tension_min_n) {
        ESP_LOGE(TAG, "tension 上下限倒挂: %.1f <= %.1f",
                 p->tension_max_n, p->tension_min_n);
        ok = false;
    }
    if (p->target_tension_n < p->tension_min_n ||
        p->target_tension_n > p->tension_max_n) {
        ESP_LOGE(TAG, "目标张力 %.1f 超出 [%.1f, %.1f]",
                 p->target_tension_n, p->tension_min_n, p->tension_max_n);
        ok = false;
    }

    if (p->reel_dia_empty_mm <= 0.0f ||
        p->reel_dia_full_mm <= p->reel_dia_empty_mm) {
        ESP_LOGE(TAG, "卷径不合理: 空 %.0f / 满 %.0f",
                 p->reel_dia_empty_mm, p->reel_dia_full_mm);
        ok = false;
    }

    if (p->gear_ratio <= 0.0f) {
        ESP_LOGE(TAG, "减速比必须 > 0，当前 %.2f", p->gear_ratio);
        ok = false;
    }
    if (p->efficiency <= 0.0f || p->efficiency > 1.0f) {
        ESP_LOGE(TAG, "效率必须在 (0,1]，当前 %.2f", p->efficiency);
        ok = false;
    }
    if (p->t_rated_nm <= 0.0f) {
        ESP_LOGE(TAG, "额定转矩必须 > 0，当前 %.2f", p->t_rated_nm);
        ok = false;
    }
    if (p->ctrl_period_ms < 5) {
        ESP_LOGE(TAG, "控制周期过小: %u ms", (unsigned)p->ctrl_period_ms);
        ok = false;
    }

    return ok;
}

/* ---------------- 打印 ---------------- */

void app_params_dump(const app_params_t *p)
{
    ESP_LOGI(TAG, "张力 %.1f N [%.1f~%.1f]  卷径 %.0f→%.0f mm",
             p->target_tension_n, p->tension_min_n, p->tension_max_n,
             p->reel_dia_empty_mm, p->reel_dia_full_mm);
    ESP_LOGI(TAG, "减速比 %.2f  效率 %.2f  额定转矩 %.2f Nm",
             p->gear_ratio, p->efficiency, p->t_rated_nm);
    ESP_LOGI(TAG, "PID %.2f / %.3f / %.2f  周期 %u ms",
             p->kp, p->ki, p->kd, (unsigned)p->ctrl_period_ms);
}
