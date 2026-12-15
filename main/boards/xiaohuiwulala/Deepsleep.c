#include "Deepsleep.h"
#include "esp_timer.h"

#if !XIAOHUI_ENABLE_LOW_POWER_STANDBY

static int64_t s_last_activity_us;

void deepsleep_init(void)
{
    deepsleep_note_activity();
}

void deepsleep_note_activity(void)
{
    s_last_activity_us = esp_timer_get_time();
}

int deepsleep_idle_seconds(void)
{
    int64_t elapsed_us = esp_timer_get_time() - s_last_activity_us;
    if (elapsed_us < 0) {
        return 0;
    }
    return (int)(elapsed_us / 1000000);
}

bool deepsleep_idle_timeout_reached(void)
{
    return false;
}

void deepsleep_set_tick_callback(deepsleep_tick_cb_t cb)
{
    (void)cb;
}

void deepsleep_set_standby_hook(deepsleep_standby_hook_t hook)
{
    (void)hook;
}

esp_err_t deepsleep_enter_standby(void)
{
    return ESP_OK;
}

deepsleep_wake_reason_t deepsleep_last_wake_reason(void)
{
    return DEEPSLEEP_WAKE_REASON_UNKNOWN;
}

void deepsleep_note_pulse_isr(void)
{
}

uint32_t deepsleep_pulse_generation(void)
{
    return 0;
}

void deepsleep_confirm_pulse_wake(uint32_t generation)
{
    (void)generation;
}

void deepsleep_reject_pulse_wake(uint32_t generation)
{
    (void)generation;
}

bool deepsleep_wake_gpios_armed(void)
{
    return false;
}

void deepsleep_take_last_session(deepsleep_session_info_t *out)
{
    *out = (deepsleep_session_info_t){0};
}

const char *deepsleep_stage_name(uint32_t stage)
{
    (void)stage;
    return "-";
}

#else

#include "config.h"
#if ENABLE_PCA9557
#include "pca9557.h"
#endif

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_sleep.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "Deepsleep";

#define DEEPSLEEP_IDLE_TIMEOUT_S       30
/* 定时醒来（同步/提醒）处理完后，比用户唤醒更早回去睡。 */
#define DEEPSLEEP_RESLEEP_AFTER_TIMER_S 15
#define DEEPSLEEP_RXD0_GPIO            GPIO_NUM_44
#define DEEPSLEEP_RXD0_LOW_MS          30
/* UART0 RX 接 ML307R 时禁止把 GPIO44 配成唤醒脚，否则模块数据会误唤醒。 */
#if ENABLE_ML307_4G
#define DEEPSLEEP_USE_RXD0_WAKE        0
#else
#define DEEPSLEEP_USE_RXD0_WAKE        1
#endif
#if ENABLE_PULSE_WAKE
#define DEEPSLEEP_USE_PULSE_WAKE       1
#define DEEPSLEEP_PULSE_GPIO           PULSE_WAKE_GPIO
#else
#define DEEPSLEEP_USE_PULSE_WAKE       0
#endif
/* 扩展键没有中断线，只能定时醒来扫；时钟刷新、提醒检查也挂在这一拍上。 */
#define DEEPSLEEP_TICK_MS              200
#define DEEPSLEEP_TICK_US              (DEEPSLEEP_TICK_MS * 1000ULL)

#if ENABLE_PCA9557
#define DEEPSLEEP_KEY_MASK    ((1U << PCA9557_PIN_VOL_UP) | (1U << PCA9557_PIN_VOL_DOWN) | \
                               (1U << PCA9557_PIN_LED_KEY) | (1U << PCA9557_PIN_POWER_KEY))
#define DEEPSLEEP_POWER_MASK  ((1U << PCA9557_PIN_CHARGING) | (1U << PCA9557_PIN_PGOOD))
#endif

static int64_t s_last_activity_us;
static deepsleep_wake_reason_t s_last_wake_reason = DEEPSLEEP_WAKE_REASON_UNKNOWN;
static deepsleep_tick_cb_t s_tick_cb;
static deepsleep_standby_hook_t s_standby_hook;
static bool s_wake_gpios_armed;
static bool s_pulse_wakeup_muted;
/* 0 没有结果，1 脉宽够，2 脉宽不够。和 s_pulse_gen 配成一对，避免上一次的结果套到下一次。 */
static volatile int s_pulse_result;
static volatile uint32_t s_pulse_gen;
static volatile uint32_t s_pulse_done_gen;
static volatile bool s_pulse_isr_seen;

#define DEEPSLEEP_DIAG_MAGIC 0x5354424EU
#define DIAG_STAGE_AWAKE     DEEPSLEEP_STAGE_AWAKE
#define DIAG_STAGE_SLEEPING  DEEPSLEEP_STAGE_SLEEPING
#define DIAG_STAGE_SCAN_KEYS DEEPSLEEP_STAGE_SCAN_KEYS
#define DIAG_STAGE_TICK_CB   DEEPSLEEP_STAGE_TICK_CB
#define DIAG_STAGE_EXITING   DEEPSLEEP_STAGE_EXITING
static RTC_NOINIT_ATTR uint32_t s_diag_magic;
static RTC_NOINIT_ATTR uint32_t s_diag_stage;
static RTC_NOINIT_ATTR uint32_t s_diag_wakes;
static RTC_NOINIT_ATTR uint32_t s_diag_sessions;
static RTC_NOINIT_ATTR uint32_t s_diag_uptime_s;

static void diag_ensure_init(void)
{
    if (s_diag_magic != DEEPSLEEP_DIAG_MAGIC) {
        s_diag_magic = DEEPSLEEP_DIAG_MAGIC;
        s_diag_stage = DIAG_STAGE_AWAKE;
        s_diag_wakes = 0;
        s_diag_sessions = 0;
        s_diag_uptime_s = 0;
    }
}

/* 本次开机的记录要等上次的记录被取走后才能写，否则会覆盖掉。 */
static bool s_diag_taken;

static inline void diag_stage(uint32_t stage)
{
    if (!s_diag_taken) {
        return;
    }
    s_diag_stage = stage;
    s_diag_uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
}

#if DEEPSLEEP_USE_PULSE_WAKE
static bool pulse_is_active(void)
{
    return gpio_get_level(DEEPSLEEP_PULSE_GPIO) == PULSE_WAKE_ACTIVE_LEVEL;
}
#endif

void deepsleep_note_pulse_isr(void)
{
    s_pulse_isr_seen = true;
    s_pulse_gen++;
    __sync_synchronize();
}

uint32_t deepsleep_pulse_generation(void)
{
    __sync_synchronize();
    return s_pulse_gen;
}

void deepsleep_confirm_pulse_wake(uint32_t generation)
{
    s_pulse_result = 1;
    __sync_synchronize();
    s_pulse_done_gen = generation;
    __sync_synchronize();
}

void deepsleep_reject_pulse_wake(uint32_t generation)
{
    if (s_pulse_result != 1 || s_pulse_done_gen != generation) {
        s_pulse_result = 2;
    }
    __sync_synchronize();
    s_pulse_done_gen = generation;
    __sync_synchronize();
}

bool deepsleep_wake_gpios_armed(void)
{
    return s_wake_gpios_armed;
}

#if DEEPSLEEP_USE_PULSE_WAKE
/* 等脉冲任务做完 30ms 判定。任务优先级更低，这里必须让出 CPU。 */
static bool wait_pulse_confirmed(void)
{
    const uint32_t target = s_pulse_gen;
    const int64_t deadline = esp_timer_get_time() + 400 * 1000;
    while (esp_timer_get_time() < deadline) {
        __sync_synchronize();
        if (s_pulse_done_gen == target) {
            return s_pulse_result == 1;
        }
        vTaskDelay(1);
    }
    __sync_synchronize();
    return s_pulse_done_gen == target && s_pulse_result == 1;
}

/* 高电平没维持够就睡，电平唤醒会立刻返回，把这路先关掉，等脚回到空闲再打开。 */
static void mute_pulse_wakeup_if_held(void)
{
    if (!s_wake_gpios_armed || !pulse_is_active()) {
        return;
    }
    gpio_wakeup_disable(DEEPSLEEP_PULSE_GPIO);
    gpio_intr_disable(DEEPSLEEP_PULSE_GPIO);
    s_pulse_wakeup_muted = true;
}

static void restore_pulse_wakeup_if_idle(void)
{
    if (!s_pulse_wakeup_muted || pulse_is_active()) {
        return;
    }
    ESP_ERROR_CHECK(gpio_wakeup_enable(DEEPSLEEP_PULSE_GPIO, PULSE_WAKE_WAKEUP_INTR));
    ESP_ERROR_CHECK(gpio_intr_enable(DEEPSLEEP_PULSE_GPIO));
    s_pulse_wakeup_muted = false;
}
#endif

#if DEEPSLEEP_USE_RXD0_WAKE
static bool rxd0_is_low_for_30ms(void)
{
    if (gpio_get_level(DEEPSLEEP_RXD0_GPIO) != 0) {
        return false;
    }

    for (int i = 0; i < DEEPSLEEP_RXD0_LOW_MS; i++) {
        esp_rom_delay_us(1000);
        if (gpio_get_level(DEEPSLEEP_RXD0_GPIO) != 0) {
            return false;
        }
    }
    return true;
}
#endif

/*
 * 只在睡前打开唤醒、醒后立刻关掉。gpio_wakeup_enable 会把引脚中断改成电平触发，
 * 一直开着的话 IO9 运行期的边沿中断就失效了，按键驱动的配置也不能被这里覆盖。
 */
static void arm_wake_gpios(void)
{
    ESP_ERROR_CHECK(gpio_wakeup_enable(BOOT_BUTTON_GPIO, GPIO_INTR_LOW_LEVEL));
#if ENABLE_LED_BUTTON
    if (LED_BUTTON_GPIO != GPIO_NUM_NC) {
        ESP_ERROR_CHECK(gpio_wakeup_enable(LED_BUTTON_GPIO, GPIO_INTR_LOW_LEVEL));
    }
#endif
#if DEEPSLEEP_USE_RXD0_WAKE
    ESP_ERROR_CHECK(gpio_wakeup_enable(DEEPSLEEP_RXD0_GPIO, GPIO_INTR_LOW_LEVEL));
#endif
#if DEEPSLEEP_USE_PULSE_WAKE
    ESP_ERROR_CHECK(gpio_wakeup_enable(DEEPSLEEP_PULSE_GPIO, PULSE_WAKE_WAKEUP_INTR));
#endif
    ESP_ERROR_CHECK(esp_sleep_enable_gpio_wakeup());
    s_wake_gpios_armed = true;
}

static void disarm_wake_gpios(void)
{
    s_wake_gpios_armed = false;
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
    gpio_wakeup_disable(BOOT_BUTTON_GPIO);
    gpio_set_intr_type(BOOT_BUTTON_GPIO, GPIO_INTR_DISABLE);
#if ENABLE_LED_BUTTON
    if (LED_BUTTON_GPIO != GPIO_NUM_NC) {
        gpio_wakeup_disable(LED_BUTTON_GPIO);
        gpio_set_intr_type(LED_BUTTON_GPIO, GPIO_INTR_DISABLE);
    }
#endif
#if DEEPSLEEP_USE_RXD0_WAKE
    gpio_wakeup_disable(DEEPSLEEP_RXD0_GPIO);
    gpio_set_intr_type(DEEPSLEEP_RXD0_GPIO, GPIO_INTR_DISABLE);
#endif
#if DEEPSLEEP_USE_PULSE_WAKE
    /* 若这次是脉冲唤醒，ISR 已关掉中断并通知了 pulse_wake 任务，由它处理完再开。
     * 毛刺把电平唤醒临时关掉时，退出待机要恢复边沿中断，否则运行期不再响应。 */
    gpio_wakeup_disable(DEEPSLEEP_PULSE_GPIO);
    gpio_set_intr_type(DEEPSLEEP_PULSE_GPIO, PULSE_WAKE_EDGE_INTR);
    if (s_pulse_wakeup_muted) {
        gpio_intr_enable(DEEPSLEEP_PULSE_GPIO);
        s_pulse_wakeup_muted = false;
    }
#endif
}

static bool button_is_active(void)
{
    if (gpio_get_level(BOOT_BUTTON_GPIO) == 0) {
        return true;
    }
#if ENABLE_LED_BUTTON
    if (LED_BUTTON_GPIO != GPIO_NUM_NC && gpio_get_level(LED_BUTTON_GPIO) == 0) {
        return true;
    }
#endif
    return false;
}

static bool wake_gpio_level_active(void)
{
    if (button_is_active()) {
        return true;
    }
#if DEEPSLEEP_USE_RXD0_WAKE
    if (gpio_get_level(DEEPSLEEP_RXD0_GPIO) == 0) {
        return true;
    }
#endif
#if DEEPSLEEP_USE_PULSE_WAKE
    if (pulse_is_active()) {
        return true;
    }
#endif
    return false;
}

void deepsleep_init(void)
{
    deepsleep_note_activity();
}

void deepsleep_note_activity(void)
{
    s_last_activity_us = esp_timer_get_time();
    if (s_diag_taken) {
        s_diag_uptime_s = (uint32_t)(s_last_activity_us / 1000000);
    }
}

int deepsleep_idle_seconds(void)
{
    const int64_t now_us = esp_timer_get_time();
    if (s_diag_taken) {
        s_diag_uptime_s = (uint32_t)(now_us / 1000000);
    }
    int64_t elapsed_us = now_us - s_last_activity_us;
    if (elapsed_us < 0) {
        return 0;
    }
    return (int)(elapsed_us / 1000000);
}

bool deepsleep_idle_timeout_reached(void)
{
    return deepsleep_idle_seconds() >= DEEPSLEEP_IDLE_TIMEOUT_S;
}

void deepsleep_set_tick_callback(deepsleep_tick_cb_t cb)
{
    s_tick_cb = cb;
}

void deepsleep_set_standby_hook(deepsleep_standby_hook_t hook)
{
    s_standby_hook = hook;
}

esp_err_t deepsleep_enter_standby(void)
{
    s_last_wake_reason = DEEPSLEEP_WAKE_REASON_UNKNOWN;
    s_pulse_result = 0;
    s_pulse_gen = 0;
    s_pulse_done_gen = 0;
    s_pulse_isr_seen = false;

    esp_wifi_set_ps(WIFI_PS_MAX_MODEM);
#if ENABLE_PCA9557
    pca9557_fill_light_set(false);
#endif
    if (LIGHT_CONTROL_GPIO != GPIO_NUM_NC) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3);
        gpio_set_level(LIGHT_CONTROL_GPIO, 0);
    }
#if ENABLE_PCA9557
    uint16_t input = 0xFFFF;
    const bool input_ok = pca9557_read_input(&input) == ESP_OK;
    const uint16_t power_bits = input & DEEPSLEEP_POWER_MASK;
#endif

    /* 浅睡会关掉 USB-Serial-JTAG 的引脚，接着电脑时主机每 200ms 看到一次拔插，
     * 串口工具重新打开端口时拉 DTR/RTS 会把芯片复位。插着 USB 有外部供电，改为不睡只轮询。 */
    /* 连着 WiFi 时手动浅睡会让 RTC 安全看门狗（esp_light_sleep_start 里 1 秒）复位整机，
     * 而且睡着收不到 beacon 会掉线。WiFi 自己留在 modem sleep，主控只轮询不睡。 */
    wifi_ap_record_t ap_info;
    const bool wifi_connected = esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK;
    const bool usb_host = usb_serial_jtag_is_connected() || wifi_connected;
    const int64_t activity_at_entry = s_last_activity_us;

    if (s_standby_hook != NULL) {
        s_standby_hook(true);
    }
    if (!usb_host) {
        /* GPIO_RESET_WORKAROUND 开机就让所有脚在睡眠时隔离浮空：屏的 RST/CS/DC 浮空会把屏复位
         * （待机黑屏、醒来也不亮），ML307 的 TX 浮空会乱唤醒模组。待机要保持现有电平。 */
        esp_sleep_enable_gpio_switch(false);
        arm_wake_gpios();
    }
    ESP_LOGI(TAG, "enter standby (%s) after %ds idle, tick %dms",
             wifi_connected ? "wifi connected, polling" : usb_host ? "usb connected, polling" : "light sleep",
             deepsleep_idle_seconds(), DEEPSLEEP_TICK_MS);

    diag_ensure_init();
    s_diag_sessions++;
    s_diag_wakes = 0;

    esp_err_t result = ESP_OK;
    while (true) {
#if DEEPSLEEP_USE_PULSE_WAKE
        if (s_pulse_result == 1 && s_pulse_done_gen == s_pulse_gen) {
            s_pulse_result = 0;
            s_last_wake_reason = DEEPSLEEP_WAKE_REASON_PULSE_HIGH;
            break;
        }
        /* 睡前电平中断可能已经通知了脉冲任务。先等它判完再睡，否则中断一直关着。 */
        if (s_pulse_isr_seen) {
            s_pulse_isr_seen = false;
            if (wait_pulse_confirmed()) {
                s_last_wake_reason = DEEPSLEEP_WAKE_REASON_PULSE_HIGH;
                break;
            }
            mute_pulse_wakeup_if_held();
        }
        restore_pulse_wakeup_if_idle();
#endif
        esp_sleep_wakeup_cause_t cause;
        if (usb_host) {
            diag_stage(DIAG_STAGE_SLEEPING);
            vTaskDelay(pdMS_TO_TICKS(DEEPSLEEP_TICK_MS));
            s_diag_wakes++;
            diag_stage(DIAG_STAGE_SCAN_KEYS);
            /* 不睡时运行期中断照常工作，按键/IO9 的处理会记一次活动。 */
            if (s_last_activity_us != activity_at_entry) {
                s_last_wake_reason = DEEPSLEEP_WAKE_REASON_BUTTON;
                break;
            }
            if (!wifi_connected && !usb_serial_jtag_is_connected()) {
                /* 拔了 USB：先出来，空闲超时后按电池模式重新进浅睡。 */
                s_last_wake_reason = DEEPSLEEP_WAKE_REASON_TIMER;
                break;
            }
            cause = wake_gpio_level_active() ? ESP_SLEEP_WAKEUP_GPIO : ESP_SLEEP_WAKEUP_TIMER;
        } else {
            ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(DEEPSLEEP_TICK_US));
            diag_stage(DIAG_STAGE_SLEEPING);
            esp_err_t err = esp_light_sleep_start();
            s_diag_wakes++;
            diag_stage(DIAG_STAGE_SCAN_KEYS);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "light sleep failed: %s", esp_err_to_name(err));
                result = err;
                break;
            }
            cause = esp_sleep_get_wakeup_cause();
        }

        if (cause == ESP_SLEEP_WAKEUP_GPIO) {
            if (button_is_active()) {
                s_pulse_isr_seen = false;
                s_last_wake_reason = DEEPSLEEP_WAKE_REASON_BUTTON;
                break;
            }
#if DEEPSLEEP_USE_RXD0_WAKE
            if (rxd0_is_low_for_30ms()) {
                s_last_wake_reason = DEEPSLEEP_WAKE_REASON_RXD0_LOW;
                break;
            }
#endif
#if DEEPSLEEP_USE_PULSE_WAKE
            /* 毛刺也会以电平把轻睡眠叫醒。不够 30ms 就继续睡，不当成按键。 */
            if (s_pulse_isr_seen || pulse_is_active()) {
                const bool pending = s_pulse_isr_seen;
                s_pulse_isr_seen = false;
                if (pending || s_pulse_done_gen != s_pulse_gen) {
                    if (wait_pulse_confirmed()) {
                        s_last_wake_reason = DEEPSLEEP_WAKE_REASON_PULSE_HIGH;
                        break;
                    }
                }
                mute_pulse_wakeup_if_held();
                continue;
            }
#endif
            s_last_wake_reason = DEEPSLEEP_WAKE_REASON_BUTTON;
            break;
        }

        if (cause != ESP_SLEEP_WAKEUP_TIMER) {
            s_last_wake_reason = DEEPSLEEP_WAKE_REASON_UNKNOWN;
            break;
        }

#if ENABLE_PCA9557
        if (input_ok && pca9557_read_input(&input) == ESP_OK) {
            if ((input & DEEPSLEEP_KEY_MASK) != DEEPSLEEP_KEY_MASK) {
                s_last_wake_reason = DEEPSLEEP_WAKE_REASON_BUTTON;
                break;
            }
            if ((input & DEEPSLEEP_POWER_MASK) != power_bits) {
                s_last_wake_reason = DEEPSLEEP_WAKE_REASON_TIMER;
                break;
            }
        }
#endif
        diag_stage(DIAG_STAGE_TICK_CB);
        if (s_tick_cb != NULL && s_tick_cb()) {
            s_last_wake_reason = DEEPSLEEP_WAKE_REASON_TIMER;
            break;
        }
    }

    diag_stage(DIAG_STAGE_EXITING);
    if (!usb_host) {
        disarm_wake_gpios();
    }
    if (s_standby_hook != NULL) {
        s_standby_hook(false);
    }
    ESP_LOGI(TAG, "standby exit, reason=%d", s_last_wake_reason);

    deepsleep_note_activity();
    if (s_last_wake_reason == DEEPSLEEP_WAKE_REASON_TIMER) {
        s_last_activity_us -= (int64_t)(DEEPSLEEP_IDLE_TIMEOUT_S - DEEPSLEEP_RESLEEP_AFTER_TIMER_S) * 1000000;
    }
    diag_stage(DIAG_STAGE_AWAKE);
    return result;
}

deepsleep_wake_reason_t deepsleep_last_wake_reason(void)
{
    return s_last_wake_reason;
}

void deepsleep_take_last_session(deepsleep_session_info_t *out)
{
    *out = (deepsleep_session_info_t){0};
    if (s_diag_magic == DEEPSLEEP_DIAG_MAGIC) {
        out->valid = true;
        out->stage = s_diag_stage;
        out->wakes = s_diag_wakes;
        out->sessions = s_diag_sessions;
        out->uptime_s = s_diag_uptime_s;
    }
    s_diag_magic = 0;
    diag_ensure_init();
    s_diag_taken = true;
}

const char *deepsleep_stage_name(uint32_t stage)
{
    static const char *const kStages[] = {"awake", "sleeping", "scan_keys", "tick_cb", "exiting"};
    return stage < sizeof(kStages) / sizeof(kStages[0]) ? kStages[stage] : "?";
}

#endif
