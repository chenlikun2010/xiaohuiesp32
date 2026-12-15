#pragma once

#include <stdint.h>
#include <driver/gpio.h>
#include "esp_err.h"

/** 对话键 GPIO（与 config.h BOOT_BUTTON_GPIO 一致） */
#define POWER_CTRL_BOOT_BUTTON_GPIO GPIO_NUM_0

#ifdef __cplusplus
extern "C" {
#endif

/** 电源键在 FCA9555 P07，按下为低。长按 2 秒关机。 */
/** 关机长按时长：长按 Power 键 2s 才关机 */
#define POWER_KEY_HOLD_MS       2000
/** 开机完成后禁止关机的保护时间（避免开机长按误触发） */
#define POWER_BOOT_GRACE_MS     3000
/** IO4 使能电池后须保持 IO4 高电平的时长（外部 MOSFET 锁存建立时间） */
#define POWER_KEY_LATCH_MS      500

/**
 * 开机序列：P07 为低（电源键按下）时拉高 POWERENB 锁存电池供电，再点亮指示灯。
 * 软复位后若 POWERENB 已为高，则保留锁存。
 * 冷启动且电源键未按下时不锁存，交给充电界面。
 * 须先完成扩展芯片初始化。
 */
esp_err_t power_ctrl_init(void);

/**
 * 初始化无独立任务的 Power 键长按定时器。
 */
esp_err_t power_ctrl_start_monitor(void);
/** IO4 掉了就拉回高电平。不能只靠一次写寄存器。 */
esp_err_t power_ctrl_start_io4_hold(void);
/** 接收 PCA9557 统一采样任务投递的 INPUT 快照变化。 */
void power_ctrl_handle_input(uint16_t input, uint16_t changed_mask);
/** 仅标记正在关机，停止 IO4 维持；不走长按关机的 goodbye 回调。 */
void power_ctrl_mark_shutdown(void);
bool power_ctrl_is_shutting_down(void);
/** 板级关机提示和外设收尾完成后，最终拉低 IO4/IO2。 */
void power_ctrl_finish_shutdown(void);

/** 关闭补光灯、指示灯等外设（关机前调用） */
void power_ctrl_shutdown_peripherals(void);
/** 注册板级关机回调，用于关闭 LCD/背光等 C++ 侧外设。 */
void power_ctrl_set_shutdown_callback(void (*callback)(void *arg), void *arg);

/** 打印开关机相关状态（调试） */
void power_ctrl_dump_status(const char *stage);

/** 开机流程中是否因对话键请求了配网（读取并清除标志） */
bool power_ctrl_consume_wifi_config_request(void);

/** 开机电源序列是否已完成 */
bool power_ctrl_is_boot_done(void);

#ifdef __cplusplus
}
#endif
