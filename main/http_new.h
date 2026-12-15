#ifndef _HTTP_NEW_H
#define _HTTP_NEW_H

#include <atomic>
#include <ctime>
#include <functional>
#include <mutex>
#include <string>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "board.h"
//#include <vector>

enum class HttpMethod{
    GET_TimerTask,
    POST_State,
};

struct Timer_Task {
    int reminder_id;
    std::string title;
    int event_type;
    int year;
    int month;
    int day;
    int hour;
    int minute;
    int origin_year, origin_month, origin_day, origin_hour, origin_minute;  // 原始提醒时间
    std::string next_play_time;
    bool is_replay;
    bool timeout_;
};

// The reminder task is written by the HTTP task and read by the main loop /
// deep-sleep tick. std::string must never be read while it is being assigned.
extern Timer_Task timer_tasks;
extern std::mutex timer_tasks_mutex;

//using TimerTaskContainer = std::vector<Timer_Task>;

class HTTP{
    public:
    HTTP();
    ~HTTP();
    void PostState();
    void AskTimerTask();
    
    void TimerInit();
    void set_timer_callback(std::function<void(Timer_Task timer)> callback);
    std::function<void(Timer_Task timer)> timer_slove_;

    /** 请求进行中不能浅睡：主控睡着时 4G 回包会丢。 */
    bool IsBusy() const { return busy_.load(); }
    /** 待机中轮询：提醒在 lead_seconds 内到点，或该做服务器同步了。 */
    bool NeedsWakeFromStandby(time_t now, int lead_seconds) const;
    
    private:
    std::atomic<bool> busy_{false};
    std::unique_ptr<Http> SetupHttp(HttpMethod method);
    static void ReminderTask(void* arg);
    TaskHandle_t reminder_task_handle_ = nullptr;
    time_t last_reminder_fetch_at_ = 0;
    time_t last_state_post_at_ = 0;
    int last_dispatched_reminder_id_ = 0;
    time_t last_dispatched_task_time_ = 0;
    bool JudgeTimerTask();
    time_t GetTimerTaskTime() const;
    void ParseTimerTask(const std::string& json);
};

#endif //
