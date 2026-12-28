#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "app_config.h"
#include "app_can.h"
#include "app_canopen.h"
#include "app_neo.h"
#include "app_led.h"
#include "app_uwb.h"
#include "app_web.h"

static const char *TAG = "APP";

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    app_led_init();
    app_led_selftest();

    if (app_can_init(CAN_BAUD, CAN_LOOPBACK_DEFAULT) == ESP_OK) {
#if CAN_SELFTEST_ON_BOOT
        app_can_selftest(100);   /* 结果打到 CAN 通道；失败不阻断启动 */
#endif
        app_canopen_start(CAN_NODE_ID);
    } else {
        ESP_LOGE(TAG, "CAN init failed");
    }

    app_uwb_init();

    if (app_neo_init() != ESP_OK) {
        ESP_LOGE(TAG, "Neo 数传 UART2 初始化失败");
    }

    app_web_init();

    ESP_LOGI(TAG, "Ready. Phone -> WiFi \"%s\" -> http://192.168.4.1", AP_SSID);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
