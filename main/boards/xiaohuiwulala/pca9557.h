#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"  // for i2c_master_bus_handle_t (ESP-IDF v5.x new I2C driver)

#ifdef __cplusplus
extern "C" {
#endif

/** I2C 引脚：IO12=SCL, IO13=SDA（与 audio_codec 共用 I2C 总线） */
#define PCA9557_I2C_SCL_GPIO    12
#define PCA9557_I2C_SDA_GPIO    13
/** 100kHz */
#define PCA9557_I2C_FREQ_HZ     100000
/**
 * 输入变化由 GPIO14 下降沿通知，不再周期读 I2C。
 * 这个延时只留给开机消抖和掉线重试。
 */
#define PCA9557_INPUT_POLL_MS   10
/**
 * 轮询延时（tick）。当 CONFIG_FREERTOS_HZ=100 时 1 tick=10ms，
 * pdMS_TO_TICKS(5) 会整数除法得到 0，使 vTaskDelay 变成“不阻塞”，
 * 高优先级轮询任务会忙等 100% CPU 拖垮 IDLE 任务触发看门狗复位。
 * 这里强制至少 1 tick。需在已包含 FreeRTOS 头文件的 .c 中使用。
 */
#define PCA9557_POLL_DELAY_TICKS \
    (pdMS_TO_TICKS(PCA9557_INPUT_POLL_MS) < 1 ? 1 : pdMS_TO_TICKS(PCA9557_INPUT_POLL_MS))

/**
 * FCA9555Q，寄存器和地址与 PCA9555/TCA9555 相同（16 位，两端口）。
 * A2=A1=A0 都接地，7 位地址 0x20。INT# 开漏，接到 ESP32 GPIO14。
 */
#define PCA9557_I2C_ADDR_DEFAULT 0x20

/**
 * FCA9555 端口位。P00 是 bit0，P10 是 bit8。
 * 补光灯不在这颗芯片上，改由 ESP32 GPIO1 PWM 驱动。
 * P07 是电源键检测，按下为低。键本身还经二极管去锁存电源。
 */
typedef enum {
    PCA9557_PIN_VOL_UP      = 0,  /**< P00：音量+，按下为低 */
    PCA9557_PIN_VOL_DOWN    = 1,  /**< P01：音量-，按下为低 */
    PCA9557_PIN_INDICATOR   = 2,  /**< P02 / LED_P：指示灯，高电平亮 */
    PCA9557_PIN_JACK_DET    = 4,  /**< P04 / J_DET：耳机检测输入 */
    PCA9557_PIN_AMP_PWR     = 5,  /**< P05 / AMP_PWR_EN：功放 CTRL，平时低，出声前拉高 */
    PCA9557_PIN_POWER_KEY   = 7,  /**< P07：电源键检测，按下为低 */
    PCA9557_PIN_CHARGING    = 8,  /**< P10：TP4056 CHRG（网名 PGOOD），低电平=正在充电 */
    PCA9557_PIN_LCD_RESET   = 9,  /**< P11 / LCD_RESET：屏复位，低电平有效 */
    PCA9557_PIN_CAMERA_PWR  = 10, /**< P12 / COMS_PWR_EN：摄像头电源，待机低，打开前拉高 */
    PCA9557_PIN_LED_KEY     = 11, /**< P13 / LED_OF：灯键，按下为低 */
    PCA9557_PIN_PGOOD       = 12, /**< P14：TP4056 STDBY（网名 CHARGE），低电平=充满 */
    PCA9557_PIN_BATTERY_PWR = 13, /**< P15 / POWERENB：电池锁存，高电平保持供电 */
    PCA9557_PIN_ML307_RST   = 14, /**< P16：高电平把模块 RESET 拉低 */
    PCA9557_PIN_ML307_PWR   = 15, /**< P17：高电平把模块 PWRKEY 拉低 */
} pca9557_pin_t;

typedef struct {
    int scl_gpio;
    int sda_gpio;
    uint32_t i2c_freq_hz;
    uint8_t i2c_addr;
} pca9557_config_t;

/**
 * INPUT 快照变化回调。回调在 PCA9557 采样任务中执行，只允许做轻量处理或
 * 投递到其他任务队列，禁止阻塞。
 */
typedef void (*pca9557_input_callback_t)(uint16_t input, uint16_t changed_mask,
                                        bool initial, void *arg);

#define PCA9557_CONFIG_DEFAULT() { \
    .scl_gpio = PCA9557_I2C_SCL_GPIO, \
    .sda_gpio = PCA9557_I2C_SDA_GPIO, \
    .i2c_freq_hz = PCA9557_I2C_FREQ_HZ, \
    .i2c_addr = PCA9557_I2C_ADDR_DEFAULT, \
}

esp_err_t pca9557_init(const pca9557_config_t *cfg);
/**
 * 使用已有 I2C 总线初始化（推荐：复用 board 层已创建的总线，不新建/删除总线）
 * bus 必须是有效的 i2c_master_bus_handle_t
 */
esp_err_t pca9557_init_with_bus(i2c_master_bus_handle_t bus, const pca9557_config_t *cfg);
/** 开机序列完成后再挂上 INT#，避免与 boot 阶段争用 I2C */
esp_err_t pca9557_start_input_poll(void);
/** 注册唯一的 INPUT 快照消费者；注册时会立即投递一次当前快照。 */
void pca9557_set_input_callback(pca9557_input_callback_t callback, void *arg);
/** 临时暂停 PCA9557 I2C 访问；TF 卡 SPI 复用 GPIO12/13 时必须暂停。 */
void pca9557_set_i2c_paused(bool paused);
bool pca9557_is_i2c_paused(void);
/**
 * 探测 ML307 波特率期间少打输入日志，中断读口仍然保留。
 * 超过 PCA9557_POLL_QUIET_MAX_MS 会自动恢复日志。
 */
#ifndef PCA9557_POLL_QUIET_MAX_MS
#define PCA9557_POLL_QUIET_MAX_MS  12000
#endif
void pca9557_set_poll_quiet(bool quiet);
bool pca9557_is_poll_quiet(void);
bool pca9557_is_initialized(void);
bool pca9557_has_fca9555(void);
esp_err_t pca9557_deinit(void);

/** 设置单个输出引脚电平 */
esp_err_t pca9557_set_level(pca9557_pin_t pin, bool level);

/** 读取单个引脚实际电平（输入读端口，输出读输出寄存器） */
esp_err_t pca9557_get_level(pca9557_pin_t pin, bool *level);

/** 批量设置输出端口（仅影响已配置为输出的位） */
esp_err_t pca9557_write_output(uint16_t value);
esp_err_t pca9557_read_output(uint16_t *value);
esp_err_t pca9557_read_input(uint16_t *value);

/** 补光灯已改到 GPIO1 PWM。这里保留空实现，避免旧调用点报错。 */
esp_err_t pca9557_fill_light_set(bool on);
esp_err_t pca9557_indicator_set(bool on);
esp_err_t pca9557_amp_power_set(bool on);
esp_err_t pca9557_camera_power_set(bool on);
/** 屏复位脚低脉冲。LCD 初始化前调用。 */
esp_err_t pca9557_lcd_reset(void);
esp_err_t pca9557_read_volume_keys(bool *vol_up_pressed, bool *vol_down_pressed);
esp_err_t pca9557_read_led_key(bool *pressed);
/** P07 电源键，按下为低。 */
esp_err_t pca9557_read_power_key_pressed(bool *pressed);

/** 开机时同步设置 POWERENB 和指示灯 */
esp_err_t pca9557_set_boot_outputs(bool battery_on, bool indicator_on);
/** 把 P15 写低，并回读输出寄存器、方向寄存器和引脚，三者都为低/输出才返回 ESP_OK。 */
esp_err_t pca9557_battery_off_confirmed(int retries);
/** 控制 POWERENB 电池锁存 */
esp_err_t pca9557_battery_power_set(bool enable);
/** 验证 POWERENB 引脚实际电平 */
esp_err_t pca9557_verify_battery_pin(bool expect_on, bool *ok);
bool pca9557_io7_saw_high(void);

/** 最近一次轮询读到的 16 位 INPUT（port0 在低字节） */
uint16_t pca9557_get_input_cached(void);
bool pca9557_input_cache_valid(void);

/** 打印 PCA9557 寄存器与各 IO 状态（调试） */
void pca9557_dump_status(const char *stage);

/** GPIO 自测（示波器用，init 之前调用） */
void pca9557_pin_selftest(int seconds);

#ifdef __cplusplus
}
#endif
