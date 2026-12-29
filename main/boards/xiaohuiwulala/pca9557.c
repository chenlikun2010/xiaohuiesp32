#include "config.h"

#if ENABLE_PCA9557

#include "pca9557.h"

#include <string.h>
#include "driver/i2c_master.h"   // ESP-IDF v5.x new I2C master driver
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "fca9555";

/** FCA9555 / PCA9555：偶地址是 port0，接着的字节是 port1。 */
#define PCA9557_REG_INPUT       0x00
#define PCA9557_REG_OUTPUT      0x02
#define PCA9557_REG_POLARITY    0x04
#define PCA9557_REG_CONFIG      0x06
#define PCA9557_LEGACY_ADDR     0x19

/**
 * 输出位写 0。P03/P06 悬空，保持输入。P07 是电源键输入。
 * 输出：指示灯、功放、屏复位、摄像头电源、电池锁存、4G 复位、4G PWRKEY。
 */
#define PCA9557_OUTPUT_BITS ( \
    (1U << PCA9557_PIN_INDICATOR) | (1U << PCA9557_PIN_AMP_PWR) | \
    (1U << PCA9557_PIN_LCD_RESET) | (1U << PCA9557_PIN_CAMERA_PWR) | \
    (1U << PCA9557_PIN_BATTERY_PWR) | (1U << PCA9557_PIN_ML307_RST) | \
    (1U << PCA9557_PIN_ML307_PWR))
#define PCA9557_REG_CONFIG_INIT  ((uint16_t)~PCA9557_OUTPUT_BITS)
/**
 * 上电先不要锁电池。屏复位保持释放。
 * 摄像头电源 P12 默认关。待机保持低，打开摄像头前再拉高。
 * 功放仍默认关，出声前再拉高。
 * 4G 的复位和 PWRKEY 保持释放。
 */
#define PCA9557_OUTPUT_INIT ( \
    (1U << PCA9557_PIN_LCD_RESET))

#define PCA9557_I2C_TIMEOUT_MS  100
#define PCA9557_INIT_RETRY      3
#define PCA9557_INIT_RETRY_MS   50
#define PCA9557_POWER_ON_DELAY_MS  100
/** ?????????????????????????*/
#define PCA9557_OFFLINE_FAILURE_THRESHOLD  5
/** ????????????????????10ms ???????*/
#define PCA9557_AUTO_RECOVER_MS            500

/* ????????????board ???????? */
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static SemaphoreHandle_t s_i2c_mutex;
static TaskHandle_t s_input_poll_task;
static bool s_int_armed;
static bool s_initialized;
static bool s_legacy;
static bool s_external_bus;   /* ?????????????????????????*/
static uint16_t s_input_cache;
static bool s_input_cache_valid;
static uint16_t s_output_cache;
static bool s_output_cache_valid;
static bool s_io7_saw_high;
static uint16_t s_boot_output_last_log;
static bool s_boot_output_last_log_valid;
static volatile bool s_i2c_paused;
static volatile bool s_poll_quiet;
static esp_timer_handle_t s_poll_quiet_timer;
static pca9557_config_t s_active_cfg;
static bool s_active_cfg_valid;
static unsigned s_i2c_failure_streak;
static int64_t s_last_auto_recover_us;
static bool s_auto_recovering;
static pca9557_input_callback_t s_input_callback;
static void *s_input_callback_arg;

static esp_err_t pca9557_read_reg(uint8_t reg, uint16_t *value);
static esp_err_t pca9557_write_reg(uint8_t reg, uint16_t value);
static esp_err_t pca9557_i2c_recover(const char *reason);
static void pca9557_mark_offline(const char *reason);
static esp_err_t pca9557_hw_init_registers(const pca9557_config_t *cfg);
static esp_err_t pca9557_try_auto_recover(void);

/* ---------- ???? ---------- */

static void pca9557_mark_offline(const char *reason)
{
    if (!s_initialized) {
        return;
    }
    s_initialized = false;
    s_input_cache_valid = false;
    ESP_LOGE(TAG, "I2C lost (%s), mark offline for re-init", reason ? reason : "?");
}

static void pca9557_note_transfer_result(esp_err_t err, const char *operation)
{
    if (err == ESP_OK) {
        if (s_i2c_failure_streak != 0) {
            ESP_LOGI(TAG, "I2C recovered after %u transient failure(s)", s_i2c_failure_streak);
        }
        s_i2c_failure_streak = 0;
        return;
    }

    s_i2c_failure_streak++;
    if (s_i2c_failure_streak == 1 ||
        s_i2c_failure_streak == PCA9557_OFFLINE_FAILURE_THRESHOLD) {
        ESP_LOGW(TAG, "%s failed: %s, consecutive=%u/%u",
                 operation ? operation : "I2C", esp_err_to_name(err),
                 s_i2c_failure_streak, PCA9557_OFFLINE_FAILURE_THRESHOLD);
    }
    if (s_i2c_failure_streak >= PCA9557_OFFLINE_FAILURE_THRESHOLD) {
        pca9557_mark_offline(operation);
    }
}

static esp_err_t pca9557_i2c_recover(const char *reason)
{
    if (!s_bus) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGW(TAG, "I2C recover: %s", reason ? reason : "?");
    esp_err_t err = i2c_master_bus_reset(s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bus reset failed: %s", esp_err_to_name(err));
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    return err;
}

// Keep the board API in FCA9555 bit order. The 8-bit board has different
// volume and battery pins, and uses GPIO14 for LCD reset instead of INT.
static const struct {
    pca9557_pin_t logical;
    uint8_t physical;
} s_legacy_pins[] = {
    {PCA9557_PIN_INDICATOR, 2},
    {PCA9557_PIN_BATTERY_PWR, 4},
    {PCA9557_PIN_VOL_UP, 5},
    {PCA9557_PIN_VOL_DOWN, 6},
    {PCA9557_PIN_POWER_KEY, 7},
};

static esp_err_t pca9557_read_reg_once(uint8_t reg, uint16_t *value)
{
    uint8_t raw[2] = {0, 0};
    const uint8_t address = s_legacy ? reg / 2 : reg;
    esp_err_t err = i2c_master_transmit_receive(s_dev, &address, 1, raw,
                                               s_legacy ? 1 : sizeof(raw), PCA9557_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }
    if (!s_legacy) {
        *value = (uint16_t)raw[0] | ((uint16_t)raw[1] << 8);
        return ESP_OK;
    }
    // Absent active-low inputs read as released. Unmapped config/output
    // bits retain the logical defaults used by register verification.
    *value = reg == PCA9557_REG_INPUT ? UINT16_MAX :
             reg == PCA9557_REG_CONFIG ? PCA9557_REG_CONFIG_INIT :
             reg == PCA9557_REG_OUTPUT ? PCA9557_OUTPUT_INIT : 0;
    for (size_t i = 0; i < sizeof(s_legacy_pins) / sizeof(s_legacy_pins[0]); ++i) {
        const uint16_t bit = 1U << s_legacy_pins[i].logical;
        *value &= (uint16_t)~bit;
        if (raw[0] & (1U << s_legacy_pins[i].physical)) {
            *value |= bit;
        }
    }
    return err;
}

static esp_err_t pca9557_write_reg_once(uint8_t reg, uint16_t value)
{
    if (s_legacy) {
        // IO1 drives the active-low fill light and defaults to off.
        uint8_t buf[2] = {reg / 2, 0};
        if (reg == PCA9557_REG_CONFIG) {
            buf[1] = (1U << 0) | (1U << 3);
        } else if (reg == PCA9557_REG_OUTPUT) {
            buf[1] = 1U << 1;
        }
        for (size_t i = 0; i < sizeof(s_legacy_pins) / sizeof(s_legacy_pins[0]); ++i) {
            if (value & (1U << s_legacy_pins[i].logical)) {
                buf[1] |= 1U << s_legacy_pins[i].physical;
            }
        }
        return i2c_master_transmit(s_dev, buf, sizeof(buf), PCA9557_I2C_TIMEOUT_MS);
    }
    uint8_t buf[3] = {reg, (uint8_t)value, (uint8_t)(value >> 8)};
    return i2c_master_transmit(s_dev, buf, sizeof(buf), PCA9557_I2C_TIMEOUT_MS);
}

static esp_err_t pca9557_read_reg(uint8_t reg, uint16_t *value)
{
    if (s_i2c_paused) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_dev || !s_i2c_mutex) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_i2c_mutex, pdMS_TO_TICKS(PCA9557_I2C_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = pca9557_read_reg_once(reg, value);
    if (err != ESP_OK) {
        vTaskDelay(1);
        err = pca9557_read_reg_once(reg, value);
        if (err != ESP_OK &&
            s_i2c_failure_streak + 1 >= PCA9557_OFFLINE_FAILURE_THRESHOLD) {
            pca9557_i2c_recover("read failures reached threshold");
            err = pca9557_read_reg_once(reg, value);
        }
    }
    pca9557_note_transfer_result(err, "read reg");
    xSemaphoreGive(s_i2c_mutex);
    return err;
}

static esp_err_t pca9557_write_reg(uint8_t reg, uint16_t value)
{
    if (s_i2c_paused) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_dev || !s_i2c_mutex) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_i2c_mutex, pdMS_TO_TICKS(PCA9557_I2C_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = pca9557_write_reg_once(reg, value);
    if (err != ESP_OK) {
        vTaskDelay(1);
        err = pca9557_write_reg_once(reg, value);
        if (err != ESP_OK &&
            s_i2c_failure_streak + 1 >= PCA9557_OFFLINE_FAILURE_THRESHOLD) {
            pca9557_i2c_recover("write failures reached threshold");
            err = pca9557_write_reg_once(reg, value);
        }
    }
    pca9557_note_transfer_result(err, "write reg");
    xSemaphoreGive(s_i2c_mutex);
    return err;
}

/* ---------- 输入口：GPIO14 下降沿，读完才松开 INT# ---------- */

static void pca9557_handle_sample(uint16_t input)
{
    const bool initial = !s_input_cache_valid;
    const uint16_t previous = s_input_cache;
    const uint16_t changed = initial ? 0xFFFFU : (uint16_t)(previous ^ input);
    if (!s_poll_quiet && !initial && changed != 0) {
        ESP_LOGI(TAG, "INPUT 0x%04X -> 0x%04X (vol+=%s vol-=%s led=%s pwr=%s chg=%s full=%s)",
                 previous, input,
                 ((input >> PCA9557_PIN_VOL_UP) & 1) ? "H" : "L",
                 ((input >> PCA9557_PIN_VOL_DOWN) & 1) ? "H" : "L",
                 ((input >> PCA9557_PIN_LED_KEY) & 1) ? "H" : "L",
                 ((input >> PCA9557_PIN_POWER_KEY) & 1) ? "H" : "L",
                 ((input >> PCA9557_PIN_CHARGING) & 1) ? "H" : "L",
                 ((input >> PCA9557_PIN_PGOOD) & 1) ? "H" : "L");
    }
    s_input_cache = input;
    s_input_cache_valid = true;
    if ((input & (1U << PCA9557_PIN_POWER_KEY)) != 0) {
        s_io7_saw_high = true;
    }
    if (s_input_callback == NULL) {
        return;
    }
    if (s_poll_quiet) {
        const uint16_t keys = (1U << PCA9557_PIN_LED_KEY) |
                              (1U << PCA9557_PIN_VOL_UP) |
                              (1U << PCA9557_PIN_VOL_DOWN) |
                              (1U << PCA9557_PIN_POWER_KEY);
        if ((changed & keys) != 0) {
            s_input_callback(input, changed, false, s_input_callback_arg);
        }
        return;
    }
    if (initial || changed != 0) {
        s_input_callback(input, changed, initial, s_input_callback_arg);
    }
}

static bool pca9557_service_read(void)
{
    uint16_t input = 0;
    if (pca9557_read_reg(PCA9557_REG_INPUT, &input) != ESP_OK) {
        return false;
    }
    pca9557_handle_sample(input);
    return true;
}

static void IRAM_ATTR pca9557_int_isr(void *arg)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)arg, &woken);
    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static esp_err_t pca9557_arm_int(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << EXT_IO_INT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
        return err;
    }
    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    gpio_isr_handler_remove(EXT_IO_INT_GPIO);
    err = gpio_isr_handler_add(EXT_IO_INT_GPIO, pca9557_int_isr,
                               xTaskGetCurrentTaskHandle());
    if (err != ESP_OK) {
        return err;
    }
    err = gpio_set_intr_type(EXT_IO_INT_GPIO, GPIO_INTR_NEGEDGE);
    if (err != ESP_OK) {
        gpio_isr_handler_remove(EXT_IO_INT_GPIO);
        return err;
    }
    s_int_armed = true;
    return ESP_OK;
}

static void pca9557_input_poll_task(void *arg)
{
    (void)arg;
    const bool use_irq = !s_legacy && pca9557_arm_int() == ESP_OK;
    if (s_legacy) {
        ESP_LOGI(TAG, "PCA9557 key polling");
    } else if (!use_irq) {
        ESP_LOGW(TAG, "GPIO%d interrupt unavailable, fall back to slow read",
                 EXT_IO_INT_GPIO);
    } else {
        ESP_LOGI(TAG, "FCA9555 INT on GPIO%d, read I2C only when inputs change",
                 EXT_IO_INT_GPIO);
    }

    if (s_initialized && !s_i2c_paused) {
        pca9557_service_read();
    }
    if (use_irq) {
        gpio_intr_enable(EXT_IO_INT_GPIO);
        if (gpio_get_level(EXT_IO_INT_GPIO) == 0) {
            xTaskNotifyGive(xTaskGetCurrentTaskHandle());
        }
    }

    while (1) {
        const bool idle_irq = use_irq && s_initialized && !s_i2c_paused;
        TickType_t wait = portMAX_DELAY;
        if (!idle_irq) {
            if (!s_initialized) {
                wait = pdMS_TO_TICKS(PCA9557_AUTO_RECOVER_MS);
            } else if (!use_irq) {
                wait = s_legacy ? PCA9557_POLL_DELAY_TICKS : pdMS_TO_TICKS(100);
            } else {
                wait = pdMS_TO_TICKS(500);
            }
        }
        ulTaskNotifyTake(pdTRUE, wait);

        if (s_i2c_paused) {
            continue;
        }
        if (!s_initialized) {
            const int64_t now = esp_timer_get_time();
            if (now - s_last_auto_recover_us >=
                (int64_t)PCA9557_AUTO_RECOVER_MS * 1000) {
                s_last_auto_recover_us = now;
                if (pca9557_try_auto_recover() == ESP_OK) {
                    pca9557_service_read();
                }
            }
            continue;
        }

        bool ok = true;
        int guard = 0;
        do {
            ok = pca9557_service_read();
            if (!ok) {
                break;
            }
        } while (use_irq && gpio_get_level(EXT_IO_INT_GPIO) == 0 && ++guard < 8);
        if (use_irq && !ok && gpio_get_level(EXT_IO_INT_GPIO) == 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
            xTaskNotifyGive(xTaskGetCurrentTaskHandle());
        }
    }
}

static void pca9557_stop_input_poll(void)
{
    if (s_int_armed) {
        gpio_intr_disable(EXT_IO_INT_GPIO);
        gpio_isr_handler_remove(EXT_IO_INT_GPIO);
        s_int_armed = false;
    }
    if (s_input_poll_task) {
        vTaskDelete(s_input_poll_task);
        s_input_poll_task = NULL;
    }
    s_input_cache_valid = false;
}

static void pca9557_input_poll_start(void)
{
    if (s_input_poll_task) {
        return;
    }
    BaseType_t ok = xTaskCreate(pca9557_input_poll_task, "pca9557_in", 2048, NULL, 6, &s_input_poll_task);
    if (ok != pdPASS) {
        ESP_LOGW(TAG, "input service task create failed");
    }
}

esp_err_t pca9557_start_input_poll(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    pca9557_input_poll_start();
    return s_input_poll_task ? ESP_OK : ESP_ERR_NO_MEM;
}

void pca9557_set_input_callback(pca9557_input_callback_t callback, void *arg)
{
    s_input_callback = callback;
    s_input_callback_arg = arg;
    if (callback && s_input_cache_valid) {
        callback(s_input_cache, 0xFFFFU, true, arg);
    }
}

void pca9557_set_i2c_paused(bool paused)
{
    s_i2c_paused = paused;
    s_input_cache_valid = false;
    ESP_LOGI(TAG, "I2C access %s for shared TF card SPI pins", paused ? "paused" : "resumed");
    if (!paused && s_bus) {
        i2c_master_bus_reset(s_bus);
    }
    if (s_input_poll_task) {
        xTaskNotifyGive(s_input_poll_task);
    }
}

bool pca9557_is_i2c_paused(void)
{
    return s_i2c_paused;
}

static void pca9557_poll_quiet_timeout(void *arg)
{
    (void)arg;
    if (!s_poll_quiet) {
        return;
    }
    s_poll_quiet = false;
    ESP_LOGW(TAG, "I2C input log quiet expired after %d ms",
             PCA9557_POLL_QUIET_MAX_MS);
}

void pca9557_set_poll_quiet(bool quiet)
{
    if (quiet && s_poll_quiet_timer == NULL) {
        const esp_timer_create_args_t args = {
            .callback = pca9557_poll_quiet_timeout,
            .arg = NULL,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "pca9557_quiet",
            .skip_unhandled_events = true,
        };
        if (esp_timer_create(&args, &s_poll_quiet_timer) != ESP_OK) {
            ESP_LOGW(TAG, "quiet timer create failed, quiet will not auto-expire");
            s_poll_quiet_timer = NULL;
        }
    }
    s_poll_quiet = quiet;
    if (s_poll_quiet_timer) {
        esp_timer_stop(s_poll_quiet_timer);
        if (quiet) {
            esp_timer_start_once(s_poll_quiet_timer,
                                 (uint64_t)PCA9557_POLL_QUIET_MAX_MS * 1000);
        }
    }
    ESP_LOGI(TAG, "I2C input log %s for ML307 UART detect", quiet ? "quiet" : "on");
}

bool pca9557_is_poll_quiet(void)
{
    return s_poll_quiet;
}

/* ---------- I2C ?????? ---------- */

static const char *pca9557_known_dev(uint8_t addr)
{
    switch (addr) {
    case 0x18: return "ES8311";
    case PCA9557_LEGACY_ADDR: return "PCA9557";
    case 0x20: return "FCA9555";
    case 0x41: return "ES7210";
    default:   return "";
    }
}

static void pca9557_i2c_scan(i2c_master_bus_handle_t bus)
{
    ESP_LOGW(TAG, "I2C full scan (0x03-0x77) on SCL=%d SDA=%d:",
             PCA9557_I2C_SCL_GPIO, PCA9557_I2C_SDA_GPIO);
    int found = 0;
    for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
        if (i2c_master_probe(bus, addr, PCA9557_I2C_TIMEOUT_MS) == ESP_OK) {
            const char *name = pca9557_known_dev(addr);
            ESP_LOGW(TAG, "  -> ACK at 0x%02X %s", addr, name);
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGE(TAG, "  NO device on bus (expect ES8311@0x18, FCA9555@0x20, ES7210@0x41)");
        ESP_LOGE(TAG, "  -> SCL/SDA likely NOT on GPIO%d/%d, or wiring/power issue",
                 PCA9557_I2C_SCL_GPIO, PCA9557_I2C_SDA_GPIO);
    } else {
        ESP_LOGW(TAG, "  scan done, %d device(s) responded", found);
    }
}

/* ---------- ???? ---------- */

static void pca9557_cleanup_dev(void)
{
    pca9557_stop_input_poll();
    if (s_dev) {
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
    /* ????????????????????? */
    if (s_bus && !s_external_bus) {
        i2c_del_master_bus(s_bus);
        s_bus = NULL;
    } else {
        s_bus = NULL;
    }
    if (s_i2c_mutex) {
        vSemaphoreDelete(s_i2c_mutex);
        s_i2c_mutex = NULL;
    }
    s_initialized = false;
    s_input_cache_valid = false;
    s_output_cache_valid = false;
    s_io7_saw_high = false;
    s_boot_output_last_log = 0;
    s_boot_output_last_log_valid = false;
    s_external_bus = false;
    s_i2c_failure_streak = 0;
    s_last_auto_recover_us = 0;
    s_auto_recovering = false;
    s_input_callback = NULL;
    s_input_callback_arg = NULL;
}

/* ---------- ????????---------- */

static bool pca9557_pin_valid(pca9557_pin_t pin)
{
    switch (pin) {
    case PCA9557_PIN_VOL_UP:
    case PCA9557_PIN_VOL_DOWN:
    case PCA9557_PIN_INDICATOR:
    case PCA9557_PIN_JACK_DET:
    case PCA9557_PIN_AMP_PWR:
    case PCA9557_PIN_POWER_KEY:
    case PCA9557_PIN_CHARGING:
    case PCA9557_PIN_LCD_RESET:
    case PCA9557_PIN_CAMERA_PWR:
    case PCA9557_PIN_LED_KEY:
    case PCA9557_PIN_PGOOD:
    case PCA9557_PIN_BATTERY_PWR:
    case PCA9557_PIN_ML307_RST:
    case PCA9557_PIN_ML307_PWR:
        return true;
    default:
        return false;
    }
}

static bool pca9557_pin_is_output(pca9557_pin_t pin)
{
    switch (pin) {
    case PCA9557_PIN_INDICATOR:
    case PCA9557_PIN_AMP_PWR:
    case PCA9557_PIN_LCD_RESET:
    case PCA9557_PIN_CAMERA_PWR:
    case PCA9557_PIN_BATTERY_PWR:
    case PCA9557_PIN_ML307_RST:
    case PCA9557_PIN_ML307_PWR:
        return true;
    default:
        return false;
    }
}

/* ---------- ???? ---------- */

static esp_err_t pca9557_add_device(i2c_master_bus_handle_t bus, const pca9557_config_t *cfg)
{
    s_legacy = cfg->i2c_addr == PCA9557_LEGACY_ADDR;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = cfg->i2c_addr,
        .scl_speed_hz = cfg->i2c_freq_hz,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add device 0x%02X failed: %s", cfg->i2c_addr, esp_err_to_name(err));
    }
    return err;
}

/* ---------- ?????? ---------- */

static esp_err_t pca9557_hw_init_registers(const pca9557_config_t *cfg)
{
    esp_err_t err = ESP_FAIL;
    uint16_t inp_pre = 0xFFFF;
    bool pwr_pressed = false;
    /* 电源键还按着时，第一件事就是拉高 P15。读失败再试几次，中间不空等。 */
    for (int i = 0; i < 4; i++) {
        err = pca9557_read_reg(PCA9557_REG_INPUT, &inp_pre);
        if (err == ESP_OK && (inp_pre & (1U << PCA9557_PIN_POWER_KEY)) == 0) {
            pwr_pressed = true;
            break;
        }
        if (err == ESP_OK) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    uint16_t cfg_pre = 0xFFFF;
    uint16_t out_pre = 0xFFFF;
    if (pca9557_read_reg(PCA9557_REG_CONFIG, &cfg_pre) != ESP_OK) {
        cfg_pre = 0xFFFF;
    }
    if (pca9557_read_reg(PCA9557_REG_OUTPUT, &out_pre) != ESP_OK) {
        out_pre = 0xFFFF;
    }

    const bool power_was_output =
        (cfg_pre & (1U << PCA9557_PIN_BATTERY_PWR)) == 0;
    const bool power_latched =
        power_was_output && ((out_pre & (1U << PCA9557_PIN_BATTERY_PWR)) != 0);

    /* 不管按键现在是不是还按着，P15 都必须是高。低电平一写上去，松手就掉电。 */
    uint16_t out_init = PCA9557_OUTPUT_INIT | (1U << PCA9557_PIN_BATTERY_PWR);
    ESP_LOGI(TAG, "P15 POWERENB HIGH (key=%d latched=%d)",
             pwr_pressed ? 1 : 0, power_latched ? 1 : 0);

    err = pca9557_write_reg(PCA9557_REG_OUTPUT, out_init);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "write OUTPUT failed: %s", esp_err_to_name(err));
        return err;
    }
    err = pca9557_write_reg(PCA9557_REG_CONFIG, PCA9557_REG_CONFIG_INIT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "write CONFIG failed: %s", esp_err_to_name(err));
        return err;
    }
    err = pca9557_write_reg(PCA9557_REG_POLARITY, 0x0000);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "write POLARITY failed: %s", esp_err_to_name(err));
        return err;
    }

    uint16_t cfg_rb = 0;
    uint16_t out_rb = 0;
    uint16_t inp_rb = 0;
    err = pca9557_read_reg(PCA9557_REG_CONFIG, &cfg_rb);
    if (err != ESP_OK) return err;
    err = pca9557_read_reg(PCA9557_REG_OUTPUT, &out_rb);
    if (err != ESP_OK) return err;
    err = pca9557_read_reg(PCA9557_REG_INPUT, &inp_rb);
    if (err != ESP_OK) return err;

    if (cfg_rb != PCA9557_REG_CONFIG_INIT) {
        ESP_LOGE(TAG, "CONFIG read-back mismatch: got 0x%04X expect 0x%04X",
                 cfg_rb, PCA9557_REG_CONFIG_INIT);
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (out_rb != out_init) {
        ESP_LOGE(TAG, "OUTPUT read-back mismatch: got 0x%04X expect 0x%04X",
                 out_rb, out_init);
        return ESP_ERR_INVALID_RESPONSE;
    }

    s_initialized = true;
    s_input_cache = inp_rb;
    s_input_cache_valid = true;
    s_output_cache = out_rb;
    s_output_cache_valid = true;
    s_io7_saw_high = (inp_rb & (1U << PCA9557_PIN_POWER_KEY)) != 0;
    ESP_LOGI(TAG, "%s init ok, addr=0x%02X, scl=%d, sda=%d, i2c=%luHz",
             s_legacy ? "PCA9557" : "FCA9555", cfg->i2c_addr, cfg->scl_gpio, cfg->sda_gpio,
             (unsigned long)cfg->i2c_freq_hz);
    pca9557_dump_status("init_done");
    return ESP_OK;
}

/**
 * ???? device handle ??????????????
 * ?? reset ??????/?????????????????????? IO4 ??????
 */
static esp_err_t pca9557_try_auto_recover(void)
{
    if (s_auto_recovering || s_i2c_paused || !s_bus || !s_dev || !s_active_cfg_valid) {
        return ESP_ERR_INVALID_STATE;
    }

    s_auto_recovering = true;
    ESP_LOGW(TAG, "auto-recover start (failure_streak=%u)", s_i2c_failure_streak);

    esp_err_t err = i2c_master_bus_reset(s_bus);
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(10));
        err = i2c_master_probe(s_bus, s_active_cfg.i2c_addr, PCA9557_I2C_TIMEOUT_MS);
    }
    if (err == ESP_OK) {
        s_i2c_failure_streak = 0;
        err = pca9557_hw_init_registers(&s_active_cfg);
    }

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "auto-recover success");
    } else {
        s_initialized = false;
        ESP_LOGW(TAG, "auto-recover failed: %s; retry in %dms",
                 esp_err_to_name(err), PCA9557_AUTO_RECOVER_MS);
    }
    s_auto_recovering = false;
    return err;
}

/* ========== ?? API ========== */

/**
 * ?????? I2C ????????????? board ????
 * ????????????/??????
 */
esp_err_t pca9557_init_with_bus(i2c_master_bus_handle_t bus, const pca9557_config_t *cfg)
{
    ESP_RETURN_ON_FALSE(cfg != NULL && bus != NULL, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    if (s_initialized) {
        return ESP_OK;
    }

    pca9557_cleanup_dev();

    s_i2c_mutex = xSemaphoreCreateMutex();
    if (!s_i2c_mutex) {
        return ESP_ERR_NO_MEM;
    }

    s_bus = bus;
    s_external_bus = true;
    s_active_cfg = *cfg;
    if (cfg->i2c_addr == PCA9557_I2C_ADDR_DEFAULT &&
        i2c_master_probe(bus, cfg->i2c_addr, PCA9557_I2C_TIMEOUT_MS) != ESP_OK &&
        i2c_master_probe(bus, PCA9557_LEGACY_ADDR, PCA9557_I2C_TIMEOUT_MS) == ESP_OK) {
        s_active_cfg.i2c_addr = PCA9557_LEGACY_ADDR;
    }
    s_active_cfg_valid = true;

    esp_err_t err = pca9557_add_device(bus, &s_active_cfg);
    if (err != ESP_OK) {
        pca9557_cleanup_dev();
        return err;
    }

    err = pca9557_hw_init_registers(&s_active_cfg);
    if (err != ESP_OK) {
        if (s_bus) {
            pca9557_i2c_scan(s_bus);
        }
        pca9557_cleanup_dev();
    }
    return err;
}

esp_err_t pca9557_init(const pca9557_config_t *cfg)
{
    ESP_RETURN_ON_FALSE(cfg != NULL, ESP_ERR_INVALID_ARG, TAG, "cfg is NULL");
    if (s_initialized) {
        return ESP_OK;
    }

    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < PCA9557_INIT_RETRY; i++) {
        if (i > 0) {
            ESP_LOGW(TAG, "init retry %d/%d", i + 1, PCA9557_INIT_RETRY);
            vTaskDelay(pdMS_TO_TICKS(PCA9557_INIT_RETRY_MS));
            pca9557_cleanup_dev();
        }

        s_i2c_mutex = xSemaphoreCreateMutex();
        if (!s_i2c_mutex) {
            return ESP_ERR_NO_MEM;
        }

        i2c_master_bus_config_t bus_cfg = {
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .i2c_port = I2C_NUM_0,
            .scl_io_num = cfg->scl_gpio,
            .sda_io_num = cfg->sda_gpio,
            .flags.enable_internal_pullup = false,
        };
        err = i2c_new_master_bus(&bus_cfg, &s_bus);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "i2c bus init failed: %s", esp_err_to_name(err));
            vSemaphoreDelete(s_i2c_mutex);
            s_i2c_mutex = NULL;
            continue;
        }
        s_external_bus = false;
        s_active_cfg = *cfg;
        s_active_cfg_valid = true;

        err = pca9557_add_device(s_bus, cfg);
        if (err != ESP_OK) {
            pca9557_cleanup_dev();
            continue;
        }

        err = pca9557_hw_init_registers(&s_active_cfg);
        if (err == ESP_OK) {
            return ESP_OK;
        }
        if (s_bus) {
            pca9557_i2c_scan(s_bus);
        }
        pca9557_cleanup_dev();
    }
    ESP_LOGE(TAG, "init failed after %d retries: %s", PCA9557_INIT_RETRY, esp_err_to_name(err));
    return err;
}

bool pca9557_is_initialized(void)
{
    return s_initialized;
}

bool pca9557_has_fca9555(void)
{
    return s_initialized && !s_legacy;
}

esp_err_t pca9557_deinit(void)
{
    pca9557_cleanup_dev();
    return ESP_OK;
}

/* ---------- ??????---------- */

static esp_err_t pca9557_update_output(uint16_t mask, uint16_t bits)
{
    if (!s_initialized || s_i2c_paused || !s_dev || !s_i2c_mutex) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_i2c_mutex, pdMS_TO_TICKS(PCA9557_I2C_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    uint16_t output = s_output_cache;
    esp_err_t err = ESP_OK;
    if (!s_output_cache_valid) {
        err = pca9557_read_reg_once(PCA9557_REG_OUTPUT, &output);
    }
    if (err == ESP_OK) {
        const uint16_t next = (uint16_t)((output & (uint16_t)~mask) | (bits & mask));
        if (!s_output_cache_valid || next != output) {
            err = pca9557_write_reg_once(PCA9557_REG_OUTPUT, next);
            if (err != ESP_OK) {
                vTaskDelay(1);
                err = pca9557_write_reg_once(PCA9557_REG_OUTPUT, next);
            }
        }
        if (err == ESP_OK) {
            s_output_cache = next;
            s_output_cache_valid = true;
        }
    }

    pca9557_note_transfer_result(err, "update output");
    xSemaphoreGive(s_i2c_mutex);
    return err;
}

esp_err_t pca9557_write_output(uint16_t value)
{
    return pca9557_update_output(0xFFFFU, value);
}

esp_err_t pca9557_read_output(uint16_t *value)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_i2c_paused) {
        return ESP_ERR_INVALID_STATE;
    }
    if (value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = pca9557_read_reg(PCA9557_REG_OUTPUT, value);
    if (err == ESP_OK) {
        s_output_cache = *value;
        s_output_cache_valid = true;
    }
    return err;
}

esp_err_t pca9557_read_input(uint16_t *value)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_i2c_paused) {
        return ESP_ERR_INVALID_STATE;
    }
    if (value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return pca9557_read_reg(PCA9557_REG_INPUT, value);
}

/* ---------- ???? ---------- */

esp_err_t pca9557_set_level(pca9557_pin_t pin, bool level)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_i2c_paused) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_FALSE(pca9557_pin_valid(pin), ESP_ERR_INVALID_ARG, TAG, "invalid pin");
    ESP_RETURN_ON_FALSE(pca9557_pin_is_output(pin), ESP_ERR_INVALID_ARG, TAG, "pin is input only");

    if (s_legacy && pin != PCA9557_PIN_INDICATOR && pin != PCA9557_PIN_BATTERY_PWR) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    uint16_t mask = (uint16_t)(1U << pin);
    return pca9557_update_output(mask, level ? mask : 0);
}

esp_err_t pca9557_get_level(pca9557_pin_t pin, bool *level)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_i2c_paused) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_FALSE(pca9557_pin_valid(pin), ESP_ERR_INVALID_ARG, TAG, "invalid pin");
    ESP_RETURN_ON_FALSE(level != NULL, ESP_ERR_INVALID_ARG, TAG, "level is NULL");

    uint16_t val;
    if (pca9557_pin_is_output(pin)) {
        ESP_RETURN_ON_ERROR(pca9557_read_output(&val), TAG, "read output");
    } else {
        ESP_RETURN_ON_ERROR(pca9557_read_input(&val), TAG, "read input");
    }
    *level = (val & (1U << pin)) != 0;
    return ESP_OK;
}

/* ---------- 板级便捷接口 ---------- */

esp_err_t pca9557_fill_light_set(bool on)
{
    /* 补光灯在 GPIO1 PWM，不再占用扩展口。 */
    (void)on;
    return ESP_OK;
}

esp_err_t pca9557_indicator_set(bool on)
{
    return pca9557_set_level(PCA9557_PIN_INDICATOR, on);
}

esp_err_t pca9557_amp_power_set(bool on)
{
    return pca9557_set_level(PCA9557_PIN_AMP_PWR, on);
}

esp_err_t pca9557_camera_power_set(bool on)
{
    return pca9557_set_level(PCA9557_PIN_CAMERA_PWR, on);
}

esp_err_t pca9557_lcd_reset(void)
{
    esp_err_t err = pca9557_set_level(PCA9557_PIN_LCD_RESET, false);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    err = pca9557_set_level(PCA9557_PIN_LCD_RESET, true);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    return ESP_OK;
}

esp_err_t pca9557_read_volume_keys(bool *vol_up_pressed, bool *vol_down_pressed)
{
    ESP_RETURN_ON_FALSE(vol_up_pressed && vol_down_pressed, ESP_ERR_INVALID_ARG, TAG, "null arg");
    if (s_i2c_paused) {
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t input;
    if (s_input_cache_valid) {
        input = s_input_cache;
    } else {
        esp_err_t err = pca9557_read_input(&input);
        if (err != ESP_OK) {
            return err;
        }
    }

    *vol_up_pressed   = (input & (1U << PCA9557_PIN_VOL_UP))   == 0;
    *vol_down_pressed = (input & (1U << PCA9557_PIN_VOL_DOWN)) == 0;
    return ESP_OK;
}

esp_err_t pca9557_read_led_key(bool *pressed)
{
    ESP_RETURN_ON_FALSE(pressed != NULL, ESP_ERR_INVALID_ARG, TAG, "pressed is NULL");
    if (s_i2c_paused) {
        return ESP_ERR_INVALID_STATE;
    }
    uint16_t input;
    if (s_input_cache_valid) {
        input = s_input_cache;
    } else {
        esp_err_t err = pca9557_read_input(&input);
        if (err != ESP_OK) {
            return err;
        }
    }
    *pressed = (input & (1U << PCA9557_PIN_LED_KEY)) == 0;
    return ESP_OK;
}

esp_err_t pca9557_read_power_key_pressed(bool *pressed)
{
    ESP_RETURN_ON_FALSE(pressed != NULL, ESP_ERR_INVALID_ARG, TAG, "pressed is NULL");
    if (s_i2c_paused) {
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t input = 0;
    esp_err_t err = pca9557_read_input(&input);
    if (err != ESP_OK) {
        return err;
    }
    *pressed = (input & (1U << PCA9557_PIN_POWER_KEY)) == 0;
    return ESP_OK;
}

esp_err_t pca9557_set_boot_outputs(bool battery_on, bool indicator_on)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint16_t mask =
        (1U << PCA9557_PIN_BATTERY_PWR) | (1U << PCA9557_PIN_INDICATOR);
    uint16_t bits = 0;
    if (battery_on) bits |= (1U << PCA9557_PIN_BATTERY_PWR);
    if (indicator_on) bits |= (1U << PCA9557_PIN_INDICATOR);
    ESP_RETURN_ON_ERROR(pca9557_update_output(mask, bits), TAG, "update boot outputs");
    const uint16_t out = s_output_cache;
    if (!s_boot_output_last_log_valid || s_boot_output_last_log != out || !battery_on) {
        ESP_LOGI(TAG, "boot OUT=0x%04X (POWERENB=%s LED_P=%s)",
                 out,
                 battery_on ? "HIGH" : "LOW",
                 indicator_on ? "HIGH" : "LOW");
        s_boot_output_last_log = out;
        s_boot_output_last_log_valid = true;
    }
    return ESP_OK;
}

esp_err_t pca9557_battery_power_set(bool enable)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t out = 0;
    ESP_RETURN_ON_ERROR(pca9557_read_output(&out), TAG, "read output");

    if (enable) {
        out |= (1U << PCA9557_PIN_BATTERY_PWR);
    } else {
        out &= (uint16_t)~(1U << PCA9557_PIN_BATTERY_PWR);
    }

    ESP_RETURN_ON_ERROR(pca9557_write_output(out), TAG, "write output");

    uint16_t cfg_reg = 0;
    uint16_t inp = 0;
    const unsigned io = PCA9557_PIN_BATTERY_PWR;
    pca9557_read_reg(PCA9557_REG_CONFIG, &cfg_reg);
    pca9557_read_input(&inp);
    ESP_LOGI(TAG, "battery %s (POWERENB HIGH): OUT=0x%04X CFG=0x%04X INP=0x%04X out=%d pin=%d",
             enable ? "ON" : "OFF", out, cfg_reg, inp,
             (int)((out >> io) & 1), (int)((inp >> io) & 1));
    if (enable && ((cfg_reg >> io) & 1)) {
        ESP_LOGE(TAG, "POWERENB is INPUT in CONFIG, cannot drive");
    }
    if (enable && ((out >> io) & 1) == 0) {
        ESP_LOGE(TAG, "POWERENB output bit still 0 after write");
    }
    return ESP_OK;
}

esp_err_t pca9557_battery_off_confirmed(int retries)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint16_t bit = (uint16_t)(1U << PCA9557_PIN_BATTERY_PWR);
    esp_err_t last = ESP_FAIL;
    for (int i = 0; i < retries; i++) {
        s_output_cache_valid = false;
        last = pca9557_update_output(bit, 0);
        uint16_t out = 0xFFFF;
        uint16_t cfg = 0xFFFF;
        uint16_t inp = 0xFFFF;
        const esp_err_t out_err = pca9557_read_reg(PCA9557_REG_OUTPUT, &out);
        const esp_err_t cfg_err = pca9557_read_reg(PCA9557_REG_CONFIG, &cfg);
        const esp_err_t inp_err = pca9557_read_reg(PCA9557_REG_INPUT, &inp);
        const bool out_low = out_err == ESP_OK && (out & bit) == 0;
        const bool is_output = cfg_err == ESP_OK && (cfg & bit) == 0;
        const bool pin_low = inp_err == ESP_OK && (inp & bit) == 0;
        ESP_LOGI(TAG, "P15 off check %d/%d: write=%s OUT=0x%04X CFG=0x%04X INP=0x%04X -> out=%d dir=%s pin=%d",
                 i + 1, retries, esp_err_to_name(last), out, cfg, inp,
                 out_low ? 0 : 1, is_output ? "out" : "in", pin_low ? 0 : 1);
        if (out_low && is_output && pin_low) {
            s_output_cache = out;
            s_output_cache_valid = true;
            return ESP_OK;
        }
        if (cfg_err == ESP_OK && !is_output) {
            pca9557_write_reg(PCA9557_REG_CONFIG, (uint16_t)(cfg & ~bit));
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ESP_LOGE(TAG, "P15 still not confirmed LOW after %d tries", retries);
    return last == ESP_OK ? ESP_ERR_INVALID_RESPONSE : last;
}

esp_err_t pca9557_verify_battery_pin(bool expect_on, bool *ok)
{
    ESP_RETURN_ON_FALSE(ok != NULL, ESP_ERR_INVALID_ARG, TAG, "ok is NULL");

    uint16_t out = 0;
    uint16_t inp = 0;
    const unsigned io = PCA9557_PIN_BATTERY_PWR;
    ESP_RETURN_ON_ERROR(pca9557_read_output(&out), TAG, "read output");
    ESP_RETURN_ON_ERROR(pca9557_read_input(&inp), TAG, "read input");

    bool out_bit  = (out >> io) & 1;
    bool pin_high = (inp >> io) & 1;
    /* 锁存看输出寄存器。输入回读只作参考，避免误判后把 P15 拉低。 */
    *ok = expect_on ? out_bit : !out_bit;

    if (expect_on && out_bit && !pin_high) {
        ESP_LOGW(TAG, "POWERENB output HIGH but pin read LOW");
    } else if (!*ok) {
        ESP_LOGW(TAG, "POWERENB verify expect HIGH=%d: OUT_bit=%d INP_pin=%s -> FAIL",
                 expect_on, out_bit, pin_high ? "HIGH" : "LOW");
    }
    return ESP_OK;
}

/* ---------- ?????---------- */

uint16_t pca9557_get_input_cached(void)
{
    return s_input_cache;
}

bool pca9557_input_cache_valid(void)
{
    return s_input_cache_valid;
}

bool pca9557_io7_saw_high(void)
{
    return s_io7_saw_high;
}

void pca9557_dump_status(const char *stage)
{
    const char *label = (stage != NULL) ? stage : "?";

    if (!s_initialized) {
        ESP_LOGW(TAG, "[%s] PCA9557 not initialized", label);
        return;
    }

    uint16_t input  = 0;
    uint16_t output = 0;
    uint16_t config = 0;
    esp_err_t e_in  = pca9557_read_reg(PCA9557_REG_INPUT,  &input);
    esp_err_t e_out = pca9557_read_reg(PCA9557_REG_OUTPUT, &output);
    esp_err_t e_cfg = pca9557_read_reg(PCA9557_REG_CONFIG, &config);

    ESP_LOGI(TAG, "[%s] reg read: input=%s output=%s config=%s",
             label, esp_err_to_name(e_in), esp_err_to_name(e_out), esp_err_to_name(e_cfg));
    if (e_in != ESP_OK || e_out != ESP_OK || e_cfg != ESP_OK) {
        return;
    }

    ESP_LOGI(TAG, "[%s] INPUT=0x%04X OUTPUT=0x%04X CONFIG=0x%04X (expect CONFIG=0x%04X)",
             label, input, output, config, PCA9557_REG_CONFIG_INIT);
    ESP_LOGI(TAG, "  LED_P=%d AMP=%d LCD_RST=%d CAM=%d POWERENB=%d",
             (int)((output >> PCA9557_PIN_INDICATOR) & 1),
             (int)((output >> PCA9557_PIN_AMP_PWR) & 1),
             (int)((output >> PCA9557_PIN_LCD_RESET) & 1),
             (int)((output >> PCA9557_PIN_CAMERA_PWR) & 1),
             (int)((output >> PCA9557_PIN_BATTERY_PWR) & 1));
    ESP_LOGI(TAG, "  vol+=%s vol-=%s led_key=%s pwr=%s chg=%s full=%s jack=%s",
             ((input >> PCA9557_PIN_VOL_UP) & 1) ? "H" : "L",
             ((input >> PCA9557_PIN_VOL_DOWN) & 1) ? "H" : "L",
             ((input >> PCA9557_PIN_LED_KEY) & 1) ? "H" : "L",
             ((input >> PCA9557_PIN_POWER_KEY) & 1) ? "H" : "L",
             ((input >> PCA9557_PIN_CHARGING) & 1) ? "H" : "L",
             ((input >> PCA9557_PIN_PGOOD) & 1) ? "H" : "L",
             ((input >> PCA9557_PIN_JACK_DET) & 1) ? "H" : "L");
}

/* ---------- GPIO ???????? ---------- */

void pca9557_pin_selftest(int seconds)
{
    const gpio_num_t scl = (gpio_num_t)PCA9557_I2C_SCL_GPIO;
    const gpio_num_t sda = (gpio_num_t)PCA9557_I2C_SDA_GPIO;

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << scl) | (1ULL << sda),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) != ESP_OK) {
        ESP_LOGE(TAG, "selftest: gpio_config failed");
        return;
    }

    ESP_LOGW(TAG, "selftest: push-pull 1kHz on SCL=GPIO%d SDA=GPIO%d for %ds",
             PCA9557_I2C_SCL_GPIO, PCA9557_I2C_SDA_GPIO, seconds);
    ESP_LOGW(TAG, "  measure at PCA9557 SCL/SDA pin: expect clean 0V<->3.3V square wave");

    int64_t end_us = esp_timer_get_time() + (int64_t)seconds * 1000000;
    int level = 0;
    while (esp_timer_get_time() < end_us) {
        level ^= 1;
        gpio_set_level(scl, level);
        gpio_set_level(sda, level);
        esp_rom_delay_us(500);
    }

    gpio_reset_pin(scl);
    gpio_reset_pin(sda);
    ESP_LOGW(TAG, "selftest done, pins released");
}

#else /* !ENABLE_PCA9557?????????????????????????????? */

#include "pca9557.h"

esp_err_t pca9557_init(const pca9557_config_t *cfg) { (void)cfg; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_init_with_bus(i2c_master_bus_handle_t bus, const pca9557_config_t *cfg) { (void)bus; (void)cfg; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_start_input_poll(void) { return ESP_ERR_NOT_SUPPORTED; }
void pca9557_set_input_callback(pca9557_input_callback_t callback, void *arg) { (void)callback; (void)arg; }
void pca9557_set_i2c_paused(bool paused) { (void)paused; }
bool pca9557_is_i2c_paused(void) { return false; }
void pca9557_set_poll_quiet(bool quiet) { (void)quiet; }
bool pca9557_is_poll_quiet(void) { return false; }
bool pca9557_is_initialized(void) { return false; }
bool pca9557_has_fca9555(void) { return false; }
esp_err_t pca9557_deinit(void) { return ESP_OK; }
esp_err_t pca9557_set_level(pca9557_pin_t pin, bool level) { (void)pin; (void)level; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_get_level(pca9557_pin_t pin, bool *level) { (void)pin; if (level) *level = false; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_write_output(uint16_t value) { (void)value; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_read_output(uint16_t *value) { if (value) *value = 0; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_read_input(uint16_t *value) { if (value) *value = 0; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_fill_light_set(bool on) { (void)on; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_indicator_set(bool on) { (void)on; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_amp_power_set(bool on) { (void)on; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_camera_power_set(bool on) { (void)on; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_lcd_reset(void) { return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_read_volume_keys(bool *vol_up_pressed, bool *vol_down_pressed) {
    if (vol_up_pressed) *vol_up_pressed = false;
    if (vol_down_pressed) *vol_down_pressed = false;
    return ESP_ERR_NOT_SUPPORTED;
}
esp_err_t pca9557_read_led_key(bool *pressed) { if (pressed) *pressed = false; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_read_power_key_pressed(bool *pressed) { if (pressed) *pressed = false; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_set_boot_outputs(bool battery_on, bool indicator_on) { (void)battery_on; (void)indicator_on; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_battery_off_confirmed(int retries) { (void)retries; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_battery_power_set(bool enable) { (void)enable; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t pca9557_verify_battery_pin(bool expect_on, bool *ok) { (void)expect_on; if (ok) *ok = false; return ESP_ERR_NOT_SUPPORTED; }
bool pca9557_io7_saw_high(void) { return false; }
uint16_t pca9557_get_input_cached(void) { return 0; }
bool pca9557_input_cache_valid(void) { return false; }
void pca9557_dump_status(const char *stage) { (void)stage; }
void pca9557_pin_selftest(int seconds) { (void)seconds; }

#endif /* ENABLE_PCA9557 */