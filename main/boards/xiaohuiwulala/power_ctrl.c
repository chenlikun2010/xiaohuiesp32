#include "power_ctrl.h"
#include "config.h"

#if ENABLE_PCA9557
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "pca9557.h"

static const char *TAG = "power_ctrl";

static bool s_monitor_started;
static bool s_boot_chat_monitor_started;
static bool s_io4_hold_started;
static bool s_boot_done;
static bool s_shutdown_requested;
static bool s_wifi_config_at_boot;
static bool s_boot_chat_gpio_ready;
static bool s_power_key_released;
static uint16_t s_latest_input;
static int64_t s_shutdown_grace_end_us;
static esp_timer_handle_t s_power_hold_timer;
static void (*s_shutdown_callback)(void *arg);
static void *s_shutdown_callback_arg;

#define BOOT_CHAT_PRESS_COUNT       4
#define BOOT_CHAT_RELEASE_COUNT     2

static void boot_chat_button_gpio_init(void)
{
    if (s_boot_chat_gpio_ready) {
        return;
    }
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << POWER_CTRL_BOOT_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    s_boot_chat_gpio_ready = true;
}

static void power_ctrl_poll_boot_chat_button(void)
{
    if (s_wifi_config_at_boot) {
        return;
    }

    boot_chat_button_gpio_init();

    static bool saw_release = false;
    static bool armed = false;
    static int press_streak = 0;
    static int release_streak = 0;

    const bool pressed = gpio_get_level(POWER_CTRL_BOOT_BUTTON_GPIO) == 0;
    /* 4G 切 WiFi 时长按会跨过复位。这次按下在开机前就开始了，松手不能当成新的配网点击。 */
    if (!saw_release) {
        if (!pressed) {
            saw_release = true;
        }
        return;
    }
    if (pressed) {
        press_streak++;
        release_streak = 0;
        if (press_streak >= BOOT_CHAT_PRESS_COUNT) {
            armed = true;
        }
    } else {
        release_streak++;
        press_streak = 0;
        if (armed && release_streak >= BOOT_CHAT_RELEASE_COUNT) {
            s_wifi_config_at_boot = true;
            ESP_LOGI(TAG, "boot chat button click -> request wifi config");
            armed = false;
            release_streak = 0;
        }
    }
}

bool power_ctrl_consume_wifi_config_request(void)
{
    const bool requested = s_wifi_config_at_boot;
    s_wifi_config_at_boot = false;
    return requested;
}

bool power_ctrl_is_boot_done(void)
{
    return s_boot_done;
}

/* P07 按下为低。 */
static bool input_power_key_pressed(uint16_t input)
{
    return (input & (1U << PCA9557_PIN_POWER_KEY)) == 0;
}

static bool power_key_pressed_once(void)
{
    bool pressed = false;
    if (pca9557_read_power_key_pressed(&pressed) != ESP_OK) {
        return false;
    }
    return pressed;
}

void power_ctrl_mark_shutdown(void)
{
    s_shutdown_requested = true;
}

bool power_ctrl_is_shutting_down(void)
{
    return s_shutdown_requested;
}

static void power_ctrl_request_shutdown(void)
{
    if (s_shutdown_requested) {
        return;
    }
    s_shutdown_requested = true;
    power_ctrl_shutdown_peripherals();
}

void power_ctrl_finish_shutdown(void)
{
    /* 关机任务里已经先拉低 P15，这里再确认一次，防止中间被改回去。 */
    s_shutdown_requested = true;
    pca9557_indicator_set(false);
    pca9557_fill_light_set(false);
    pca9557_camera_power_set(false);
    pca9557_battery_off_confirmed(10);
}

esp_err_t power_ctrl_init(void)
{
    if (!pca9557_is_initialized()) {
        ESP_LOGE(TAG, "PCA9557 not ready, cannot run boot power sequence");
        return ESP_ERR_INVALID_STATE;
    }

    if (s_boot_done) {
        ESP_LOGI(TAG, "already booted, skip power sequence");
        return ESP_OK;
    }

    bool batt_already_on = false;
    if (pca9557_verify_battery_pin(true, &batt_already_on) == ESP_OK && batt_already_on) {
        esp_err_t err = pca9557_set_boot_outputs(true, true);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "keep IO4 HIGH but indicator sync failed: %s",
                     esp_err_to_name(err));
        }
        s_boot_done = true;
        s_shutdown_requested = false;
        ESP_LOGI(TAG, "IO4 already latched HIGH after reset, keep battery power");
        power_ctrl_dump_status("soft_reboot_keep_io4");
        return ESP_OK;
    }

    bool key_down = power_key_pressed_once();
    if (key_down) {
        /* 先锁存，再做后面的确认。确认期间用户可以松手。 */
        esp_err_t err = pca9557_set_boot_outputs(true, false);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "P15 drive failed: %s", esp_err_to_name(err));
            return err;
        }
        ESP_LOGI(TAG, "P15 HIGH while power key held");
    }

    power_ctrl_dump_status("before_boot_check");
    ESP_LOGI(TAG, "boot power_key(P07)=%s", key_down ? "PRESSED" : "RELEASED");

    if (!key_down) {
        ESP_LOGW(TAG, "power key already released, keep P15 HIGH");
        esp_err_t keep = pca9557_set_boot_outputs(true, false);
        if (keep != ESP_OK) {
            return keep;
        }
    }

    ESP_LOGI(TAG, "P15 held, indicator after %d ms", POWER_KEY_LATCH_MS);
    int64_t latch_end = esp_timer_get_time() + (int64_t)POWER_KEY_LATCH_MS * 1000;
    while (esp_timer_get_time() < latch_end) {
        pca9557_set_boot_outputs(true, false);
        power_ctrl_poll_boot_chat_button();
        vTaskDelay(PCA9557_POLL_DELAY_TICKS);
    }

    bool batt_ok = false;
    pca9557_verify_battery_pin(true, &batt_ok);
    if (!batt_ok) {
        ESP_LOGW(TAG, "P15 output bit not high, drive it again");
        pca9557_set_boot_outputs(true, false);
    }

    esp_err_t err = pca9557_set_boot_outputs(true, true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "indicator sync failed, keep P15 HIGH: %s", esp_err_to_name(err));
        pca9557_set_boot_outputs(true, false);
        return err;
    }

    s_boot_done = true;
    s_shutdown_requested = false;
    ESP_LOGI(TAG, "boot OK: IO4 latched HIGH + IO2 indicator HIGH (key may release now)");
    power_ctrl_dump_status("after_battery_on");
    return ESP_OK;
}

void power_ctrl_dump_status(const char *stage)
{
    const char *label = (stage != NULL) ? stage : "?";

    ESP_LOGI(TAG, "=== power status [%s] ===", label);
    if (!pca9557_is_initialized()) {
        ESP_LOGW(TAG, "  PCA9557 offline, skip IO read");
        return;
    }

    bool pressed = power_key_pressed_once();
    ESP_LOGI(TAG, "  power_key(P07): %s", pressed ? "PRESSED" : "RELEASED");
    pca9557_dump_status(label);
}

void power_ctrl_shutdown_peripherals(void)
{
    if (s_shutdown_callback) {
        s_shutdown_callback(s_shutdown_callback_arg);
    }
}

void power_ctrl_set_shutdown_callback(void (*callback)(void *arg), void *arg)
{
    s_shutdown_callback = callback;
    s_shutdown_callback_arg = arg;
}

static void power_hold_timer_callback(void *arg)
{
    (void)arg;
    const bool pressed = input_power_key_pressed(s_latest_input);
    if (pressed && !s_shutdown_requested) {
        ESP_LOGI(TAG, "power key held %d ms, request shutdown", POWER_KEY_HOLD_MS);
        power_ctrl_request_shutdown();
    }
}

static void boot_chat_monitor_task(void *arg)
{
    (void)arg;
    const int64_t deadline =
        esp_timer_get_time() + (int64_t)POWER_BOOT_GRACE_MS * 1000;
    ESP_LOGI(TAG, "boot chat key monitor started, window=%dms",
             POWER_BOOT_GRACE_MS);
    while (!s_wifi_config_at_boot && esp_timer_get_time() < deadline) {
        power_ctrl_poll_boot_chat_button();
        vTaskDelay(PCA9557_POLL_DELAY_TICKS);
    }
    s_boot_chat_monitor_started = false;
    vTaskDelete(NULL);
}

void power_ctrl_handle_input(uint16_t input, uint16_t changed_mask)
{
    s_latest_input = input;
    if (!s_monitor_started || !s_boot_done || s_shutdown_requested) {
        return;
    }
    if ((changed_mask & (1U << PCA9557_PIN_POWER_KEY)) == 0) {
        return;
    }

    const bool pressed = input_power_key_pressed(input);
    if (!pressed) {
        s_power_key_released = true;
        if (s_power_hold_timer) {
            esp_timer_stop(s_power_hold_timer);
        }
        return;
    }
    if (!s_power_key_released || esp_timer_get_time() < s_shutdown_grace_end_us) {
        return;
    }

    if (s_power_hold_timer) {
        esp_timer_stop(s_power_hold_timer);
    }
    ESP_LOGI(TAG, "power key down, start %dms shutdown timer", POWER_KEY_HOLD_MS);
    ESP_ERROR_CHECK_WITHOUT_ABORT(
        esp_timer_start_once(s_power_hold_timer, (uint64_t)POWER_KEY_HOLD_MS * 1000));
}

static void io4_hold_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "IO4 hold task started (refresh every 100ms)");

    while (1) {
        if (s_boot_done && !s_shutdown_requested && pca9557_is_initialized() &&
            !pca9557_is_i2c_paused()) {
            bool out_high = false;
            bool pin_ok = false;
            if (pca9557_get_level(PCA9557_PIN_BATTERY_PWR, &out_high) == ESP_OK) {
                pca9557_verify_battery_pin(true, &pin_ok);
                if (!out_high || !pin_ok) {
                    ESP_LOGW(TAG, "IO4 dropped (out=%d pin_ok=%d), re-assert HIGH",
                             out_high, pin_ok);
                    pca9557_set_boot_outputs(true, true);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

esp_err_t power_ctrl_start_io4_hold(void)
{
    if (s_io4_hold_started) {
        return ESP_OK;
    }
    BaseType_t ok = xTaskCreate(io4_hold_task, "io4_hold", 2048, NULL, 7, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "create io4_hold task failed");
    s_io4_hold_started = true;
    return ESP_OK;
}

esp_err_t power_ctrl_start_monitor(void)
{
    if (s_monitor_started) {
        return ESP_OK;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = power_hold_timer_callback,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "power_hold",
        .skip_unhandled_events = true,
    };
    ESP_RETURN_ON_ERROR(
        esp_timer_create(&timer_args, &s_power_hold_timer), TAG, "create power timer");
    s_shutdown_grace_end_us =
        esp_timer_get_time() + (int64_t)POWER_BOOT_GRACE_MS * 1000;
    s_monitor_started = true;
    ESP_LOGI(TAG, "event-driven shutdown monitor ready, grace=%dms hold=%dms",
             POWER_BOOT_GRACE_MS, POWER_KEY_HOLD_MS);
    if (!s_boot_chat_monitor_started) {
        BaseType_t ok = xTaskCreate(boot_chat_monitor_task, "boot_chat_key",
                                    2048, NULL, 4, NULL);
        ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG,
                            "create boot chat monitor failed");
        s_boot_chat_monitor_started = true;
    }
    return ESP_OK;
}

#else /* !ENABLE_PCA9557 */

#include "esp_log.h"

static const char *TAG = "power_ctrl";

esp_err_t power_ctrl_init(void)
{
    ESP_LOGI(TAG, "PCA9557 disabled, skip power_ctrl_init");
    return ESP_OK;
}

esp_err_t power_ctrl_start_monitor(void) { return ESP_OK; }
esp_err_t power_ctrl_start_io4_hold(void) { return ESP_OK; }
void power_ctrl_handle_input(uint16_t input, uint16_t changed_mask)
{
    (void)input;
    (void)changed_mask;
}
void power_ctrl_mark_shutdown(void) {}
bool power_ctrl_is_shutting_down(void) { return false; }
void power_ctrl_finish_shutdown(void) {}
void power_ctrl_shutdown_peripherals(void) {}
void power_ctrl_set_shutdown_callback(void (*callback)(void *arg), void *arg) { (void)callback; (void)arg; }
void power_ctrl_dump_status(const char *stage) { (void)stage; }
bool power_ctrl_consume_wifi_config_request(void) { return false; }
bool power_ctrl_is_boot_done(void) { return true; }

#endif /* ENABLE_PCA9557 */
