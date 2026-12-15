#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/*
 * Master switch for the low-power standby path (light sleep while idle).
 */
#ifndef XIAOHUI_ENABLE_LOW_POWER_STANDBY
#define XIAOHUI_ENABLE_LOW_POWER_STANDBY 1
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DEEPSLEEP_WAKE_REASON_UNKNOWN = 0,
    DEEPSLEEP_WAKE_REASON_BUTTON,
    DEEPSLEEP_WAKE_REASON_RXD0_LOW,
    DEEPSLEEP_WAKE_REASON_PULSE_HIGH,
    /* 提醒到点、服务器同步、充电插拔：整机醒来处理完再睡，不点亮屏幕。 */
    DEEPSLEEP_WAKE_REASON_TIMER,
} deepsleep_wake_reason_t;

/*
 * 待机浅睡循环每次定时醒来都会调用（约 200ms 一次）。其余任务此时不会被调度，
 * 回调里要同步做完（例如刷新时钟），返回 true 表示需要整机醒来。
 */
typedef bool (*deepsleep_tick_cb_t)(void);

/*
 * 进待机前 entering=true、退出后 entering=false 调用。
 * esp_light_sleep_start 会冻住另一个核再去拿 rtc_spinlock（IDF-5257），另一个核若正持有它
 * （ADC 读取等）就会死锁、被中断看门狗复位。会周期性碰 ADC/RTC 外设的模块要在这里停掉。
 */
typedef void (*deepsleep_standby_hook_t)(bool entering);

void deepsleep_init(void);
void deepsleep_note_activity(void);
int deepsleep_idle_seconds(void);
bool deepsleep_idle_timeout_reached(void);
void deepsleep_set_tick_callback(deepsleep_tick_cb_t cb);
void deepsleep_set_standby_hook(deepsleep_standby_hook_t hook);
esp_err_t deepsleep_enter_standby(void);
deepsleep_wake_reason_t deepsleep_last_wake_reason(void);

/** GPIO9 上升沿 ISR 里调用。轻睡眠被这脚叫醒时，先等脉宽判定，不要立刻当按键唤醒。 */
void deepsleep_note_pulse_isr(void);
/** 当前这次脉冲的序号。任务开始量脉宽时读一次，结束时原样传回去。 */
uint32_t deepsleep_pulse_generation(void);
/** 这一代脉冲的高电平已连续保持够 PULSE_WAKE_MIN_HIGH_MS。 */
void deepsleep_confirm_pulse_wake(uint32_t generation);
/** 这一代脉冲没保持够。任务在重新打开中断、并且没有新脉冲之后调用。 */
void deepsleep_reject_pulse_wake(uint32_t generation);
/** 待机正在把 GPIO9 当作电平唤醒源。为真时这脚要维持电平触发，不能改回边沿。 */
bool deepsleep_wake_gpios_armed(void);
typedef enum {
    DEEPSLEEP_STAGE_AWAKE = 0,
    DEEPSLEEP_STAGE_SLEEPING,
    DEEPSLEEP_STAGE_SCAN_KEYS,
    DEEPSLEEP_STAGE_TICK_CB,
    DEEPSLEEP_STAGE_EXITING,
} deepsleep_stage_t;

typedef struct {
    bool valid;            /* false：上电复位，RTC 内存里没有记录 */
    uint32_t stage;        /* deepsleep_stage_t，复位那一刻待机循环在哪一步 */
    uint32_t wakes;        /* 最后一次待机里醒了多少拍 */
    uint32_t sessions;     /* 上次开机期间进了几次待机 */
    uint32_t uptime_s;     /* 上次开机最后记录到的运行时间 */
} deepsleep_session_info_t;

/** 取出上次复位前的待机记录（RTC 内存跨软复位/看门狗/掉压保留），取完清零。开机调用一次。 */
void deepsleep_take_last_session(deepsleep_session_info_t *out);
const char *deepsleep_stage_name(uint32_t stage);

#ifdef __cplusplus
}
#endif
