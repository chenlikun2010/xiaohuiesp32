#include <esp_log.h>
#include <esp_err.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <driver/gpio.h>
#include <esp_event.h>
#include <esp_system.h>

#include "application.h"
#include "system_info.h"

#define TAG "main"

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "app_main enter");
    ESP_LOGW(TAG, "Reset reason: %d", static_cast<int>(esp_reset_reason()));

    // Initialize the default event loop
    ESP_LOGI(TAG, "creating default event loop...");
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_LOGI(TAG, "default event loop created");

    // Initialize NVS flash for WiFi configuration
    ESP_LOGI(TAG, "initializing NVS...");
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "Erasing NVS flash to fix corruption");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG, "NVS initialized");

    // Launch the application
    ESP_LOGI(TAG, "getting application instance...");
    auto& app = Application::GetInstance();
    ESP_LOGI(TAG, "starting application...");
    app.Start();
    ESP_LOGI(TAG, "app.Start returned");
}
