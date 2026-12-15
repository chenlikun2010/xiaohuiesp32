#include "http_new.h"
#include "system_info.h"
#include "settings.h"
#include "assets/lang_config.h"
#include "reminder_scheduler.h"

#include <wifi_station.h>
#include <cJSON.h>
#include <esp_log.h>
#include <esp_partition.h>
#include <esp_ota_ops.h>
#include <esp_app_format.h>
#include <esp_efuse.h>
#include <esp_efuse_table.h>
#ifdef SOC_HMAC_SUPPORTED
#include <esp_hmac.h>
#endif

#include <cstring>
#include <vector>
#include <sstream>
#include <algorithm>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TAG "http"

namespace {
// 状态上报和提醒拉取都改为 5 分钟，缩短提醒发现与云端同步的等待。
constexpr time_t kStatePostIntervalSec = 5 * 60;
constexpr time_t kReminderFetchIntervalSec = 5 * 60;

std::string UserServiceUrl(const char* path) {
    return std::string(CONFIG_USER_SERVICE_URL) + path;
}

// 状态上报和提醒都走 CONFIG_USER_SERVICE_URL（生产/测试环境由 sdkconfig 决定），
// 避免代码里再硬编码测试 IP 和端口。
std::string UserStatusUpdateUrl() {
    return UserServiceUrl("/api/device/update-status");
}
}

HTTP::HTTP(){}
HTTP::~HTTP(){}


Timer_Task timer_tasks{};
std::mutex timer_tasks_mutex;

static time_t TimerTaskTime(const Timer_Task& task) {
    if (task.year == 0 || task.month == 0 || task.day == 0) {
        return static_cast<time_t>(-1);
    }
    struct tm task_tm = { 0 };
    task_tm.tm_year = task.year - 1900;
    task_tm.tm_mon = task.month - 1;
    task_tm.tm_mday = task.day;
    task_tm.tm_hour = task.hour;
    task_tm.tm_min = task.minute;
    return mktime(&task_tm);
}

static std::string GetIso8601Time(time_t t) {
    struct tm tm_val;
    localtime_r(&t, &tm_val);
    char buf[32];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &tm_val);
    return std::string(buf);
}

std::unique_ptr<Http> HTTP::SetupHttp(HttpMethod method){
    auto& board = Board::GetInstance();
    auto network = board.GetNetwork();
    auto http = network->CreateHttp(1);
    auto user_agent = SystemInfo::GetUserAgent();
    std::string deviceId = SystemInfo::GetMacAddress();
    ESP_LOGI(TAG, "设置Device-Id头: %s", deviceId.c_str());
    http->SetHeader("Device-Id", deviceId.c_str());
    
    std::string clientId = board.GetUuid();
    ESP_LOGI(TAG, "设置Client-Id头: %s", clientId.c_str());
    http->SetHeader("Client-Id", clientId.c_str());
    http->SetHeader("Accept", "application/json");
    http->SetHeader("access_token","6S543uYaM68jtfGDBF2z");
    if(method == HttpMethod::POST_State){
        http->SetHeader("Content-Type", "application/json");
    }else{
        http->SetHeader("Accept-Language", Lang::CODE);
    }
    return http;
    
}

void HTTP::PostState(){
    time_t now = time(NULL);
    struct tm tm_now_val;
    struct tm* tm_now = localtime_r(&now, &tm_now_val);
    // 构建 JSON 请求体
    cJSON* root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "device_id", SystemInfo::GetMacAddress().c_str());
    cJSON_AddNumberToObject(root, "online_status", 1);
    cJSON_AddStringToObject(root, "last_connected_at", GetIso8601Time(now).c_str());

    char* json_str = cJSON_PrintUnformatted(root);
    std::string payload(json_str);
    cJSON_free(json_str);
    cJSON_Delete(root);

    const bool via_4g = !WifiStation::GetInstance().IsConnected();
    ESP_LOGI(TAG, "device_status: via %s", via_4g ? "4G/HTTP" : "WiFi/HTTP");

    // 发送请求（带重试机制）
    const int max_retries = 2;
    for (int attempt = 0; attempt <= max_retries; attempt++) {
        if (attempt > 0) {
            ESP_LOGW(TAG, "device_status: retry attempt %d/%d", attempt, max_retries);
            vTaskDelay(pdMS_TO_TICKS(2000));  // 2秒后重试
        }

        auto http = SetupHttp(HttpMethod::POST_State);
        http->SetContent(std::string(payload));

        if (!http->Open("POST", UserStatusUpdateUrl())) {
            ESP_LOGE(TAG, "device_status: HTTP open failed (attempt %d)", attempt + 1);
            continue;  // 重试
        }

        int status = http->GetStatusCode();
        std::string response = http->ReadAll();
        http->Close();

        ESP_LOGI(TAG, "device_status: HTTP status=%d, response=%s", status, response.c_str());

        if (status == 200) {
            ESP_LOGI(TAG, "device_status: update successful");
            return;  // 成功，退出
        } else if (status == 403) {
            ESP_LOGE(TAG, "device_status: HTTP 403 Forbidden - check auth_token");
            return;  // 认证错误，不重试
        } else if (status == 404) {
            ESP_LOGE(TAG, "device_status: HTTP 404 Not Found - check URL");
            return;  // 端点不存在，不重试
        } else {
            ESP_LOGE(TAG, "device_status: HTTP error %d", status);
            // 其他错误，继续重试
        }
    }

    ESP_LOGE(TAG, "device_status: update failed after %d retries", max_retries);
}

void HTTP::AskTimerTask(){
    time_t now = time(NULL);
    struct tm tm_now_val;
    struct tm* tm_now = localtime_r(&now, &tm_now_val);
    if (tm_now->tm_year < 2025 - 1900) {
        ESP_LOGW(TAG, "reminder: system time not set, skip fetch");
        return;
    }

    char now_str[32];
    strftime(now_str, sizeof(now_str), "%Y-%m-%d %H:%M:%S", tm_now);
    //ESP_LOGI(TAG, "reminder: fetch start at %s", now_str);
    // 拼接请求 URL
    std::string req_url = UserServiceUrl("/api/reminders");
    
    req_url += (req_url.find('?') == std::string::npos ? "?" : "&");
    req_url += "device_id=" + SystemInfo::GetMacAddress();
    
    auto http = SetupHttp(HttpMethod::GET_TimerTask);
    // 8006 服务异常时不要阻塞开机：AskTimerTask() 在 Application::Start()
    // 里、MQTT 启动之前同步调用，默认 30 秒会把上线时间拖到 40 秒以上。
    http->SetTimeout(3000);
    if (!http->Open("GET", req_url)) {
    ESP_LOGE(TAG, "reminder: HTTP open failed");
    return;
    }
    int status = http->GetStatusCode();
    std::string body = http->ReadAll();
    http->Close();
    if (status != 200) {
        ESP_LOGE(TAG, "reminder: HTTP status=%d", status);
        return;
    }

    // 调用解析函数处理获取到的JSON数据
    ParseTimerTask(body);
}

void HTTP::ParseTimerTask(const std::string& json){
    ESP_LOGI(TAG, "Received timer task JSON: %s", json.c_str());
    cJSON* arr = cJSON_Parse(json.c_str());
    if (!arr) {
        ESP_LOGE(TAG, "reminder: invalid JSON");
        return;
    }
    
    if (!cJSON_IsArray(arr)) {
        ESP_LOGE(TAG, "reminder: JSON is not an array");
        cJSON_Delete(arr);
        return;
    }
    
    std::vector<Timer_Task> tasks;
    
    int size = cJSON_GetArraySize(arr);
    for (int i = 0; i < size; i++) {
        cJSON* item = cJSON_GetArrayItem(arr, i);
        if (!item || !cJSON_IsObject(item)) continue;
        
        Timer_Task task{};
        
        // 解析reminder_id
        cJSON* reminder_id = cJSON_GetObjectItem(item, "reminder_id");
        if (reminder_id && cJSON_IsNumber(reminder_id)) {
            task.reminder_id = reminder_id->valueint;
        } else {
            continue; // 跳过无效项
        }
        
        // 解析title
        cJSON* title = cJSON_GetObjectItem(item, "title");
        if (title && cJSON_IsString(title)) {
            task.title = title->valuestring;
        } else {
            task.title = "";
        }
        
        // 解析event_type
        cJSON* event_type = cJSON_GetObjectItem(item, "event_type");
        if (event_type && cJSON_IsNumber(event_type)) {
            task.event_type = event_type->valueint;
        } else {
            task.event_type = 0;
        }
        
                // 先尝试解析新的时间字段格式
        cJSON* year = cJSON_GetObjectItem(item, "year");
        cJSON* month = cJSON_GetObjectItem(item, "month");
        cJSON* day = cJSON_GetObjectItem(item, "day");
        cJSON* hour = cJSON_GetObjectItem(item, "hour");
        cJSON* minute = cJSON_GetObjectItem(item, "minute");
        
        if (year && cJSON_IsNumber(year) && month && cJSON_IsNumber(month) && 
            day && cJSON_IsNumber(day) && hour && cJSON_IsNumber(hour) && minute && cJSON_IsNumber(minute)) {
            // 新格式：直接使用各个时间字段
            task.year = year->valueint;
            task.month = month->valueint;
            task.day = day->valueint;
            task.hour = hour->valueint;
            task.minute = minute->valueint;
        } else {
            // 旧格式：从event_time字符串解析
            cJSON* event_time = cJSON_GetObjectItem(item, "event_time");
            if (event_time && cJSON_IsString(event_time)) {
                struct tm tm_task = {0};
                if (strptime(event_time->valuestring, "%Y-%m-%d %H:%M", &tm_task) != NULL) {
                    task.year = tm_task.tm_year + 1900;
                    task.month = tm_task.tm_mon + 1;
                    task.day = tm_task.tm_mday;
                    task.hour = tm_task.tm_hour;
                    task.minute = tm_task.tm_min;
                }
            }
        }
        
        // 解析next_play_time
        cJSON* next_play_time = cJSON_GetObjectItem(item, "next_play_time");
        if (next_play_time && cJSON_IsString(next_play_time)) {
            task.next_play_time = next_play_time->valuestring;
        } else {
            task.next_play_time = "";
        }
        
        // 解析is_replay
        cJSON* is_replay = cJSON_GetObjectItem(item, "is_replay");
        if (is_replay && cJSON_IsBool(is_replay)) {
            task.is_replay = cJSON_IsTrue(is_replay);
        } else {
            task.is_replay = false;
        }
        
        tasks.push_back(task);
    }
    
    cJSON_Delete(arr);
    
    // 如果没有任务，直接返回
    if (tasks.empty()) {
        ESP_LOGI(TAG, "reminder: no valid tasks found");
        {
            std::lock_guard<std::mutex> lock(timer_tasks_mutex);
            timer_tasks = {};
        }
        return;
    }
    
    // 获取当前时间
    time_t now = time(nullptr);
    
    // Replay tasks use the trigger time calculated by user_service. Keeping the
    // server authoritative prevents firmware and backend delays from diverging.
    for (auto& task : tasks) {
        if (task.is_replay && task.year != 0 && task.month != 0 && task.day != 0) {
            task.origin_year = task.year;
            task.origin_month = task.month;
            task.origin_day = task.day;
            task.origin_hour = task.hour;
            task.origin_minute = task.minute;

            struct tm tm_replay = {0};
            if (!task.next_play_time.empty() &&
                strptime(task.next_play_time.c_str(), "%Y-%m-%d %H:%M:%S", &tm_replay) != NULL) {
                task.year = tm_replay.tm_year + 1900;
                task.month = tm_replay.tm_mon + 1;
                task.day = tm_replay.tm_mday;
                task.hour = tm_replay.tm_hour;
                task.minute = tm_replay.tm_min;
                ESP_LOGI(TAG, "reminder: replay time from server - ID: %d, Time: %d-%d-%d %d:%d",
                         task.reminder_id, task.year, task.month, task.day,
                         task.hour, task.minute);
            } else {
                ESP_LOGW(TAG, "reminder: replay task missing valid next_play_time - ID: %d",
                         task.reminder_id);
            }
        }
    }
    
    // 过滤掉早于当前时间的任务
    tasks.erase(std::remove_if(tasks.begin(), tasks.end(), [now](const Timer_Task& task) {
        struct tm tm_task = {0};
        tm_task.tm_year = task.year - 1900;
        tm_task.tm_mon = task.month - 1;
        tm_task.tm_mday = task.day;
        tm_task.tm_hour = task.hour;
        tm_task.tm_min = task.minute;
        time_t task_time = mktime(&tm_task);
        
        if (task_time == -1) {
            ESP_LOGW(TAG, "reminder: failed to parse task time: %d-%d-%d %d:%d", 
                     task.year, task.month, task.day, task.hour, task.minute);
            return true; // 解析失败，移除该任务
        }
        
        bool is_expired = task_time < now;
        if (is_expired) {
            ESP_LOGI(TAG, "reminder: skipping expired task - ID: %d, Time: %d-%d-%d %d:%d", 
                     task.reminder_id, task.year, task.month, task.day, task.hour, task.minute);
        }
        return is_expired;
    }), tasks.end());
    
    // 如果没有有效的未来任务，直接返回
    if (tasks.empty()) {
        ESP_LOGI(TAG, "reminder: no future tasks found");
        {
            std::lock_guard<std::mutex> lock(timer_tasks_mutex);
            timer_tasks = {};
        }
        return;
    }
    
    // 按时间排序任务
    std::sort(tasks.begin(), tasks.end(), [](const Timer_Task& a, const Timer_Task& b) {
        // 将时间字段转换为time_t以便比较
        struct tm tm_a = {0}, tm_b = {0};
        
        // 设置时间字段
        tm_a.tm_year = a.year - 1900;
        tm_a.tm_mon = a.month - 1;
        tm_a.tm_mday = a.day;
        tm_a.tm_hour = a.hour;
        tm_a.tm_min = a.minute;
        
        tm_b.tm_year = b.year - 1900;
        tm_b.tm_mon = b.month - 1;
        tm_b.tm_mday = b.day;
        tm_b.tm_hour = b.hour;
        tm_b.tm_min = b.minute;
        
        time_t time_a = mktime(&tm_a);
        time_t time_b = mktime(&tm_b);
        
        // 如果时间解析失败，将其排在后面
        if (time_a == -1) return false;
        if (time_b == -1) return true;
        
        // Fresh reminders win timestamp collisions with old replay tasks. For
        // otherwise equal tasks, prefer the newest reminder deterministically.
        return ReminderTaskComesBefore(time_a, a.is_replay, a.reminder_id,
                                       time_b, b.is_replay, b.reminder_id);
    });
    
    // 找到最早的任务，复制成快照后再交给其它任务使用。
    Timer_Task selected = tasks.front();
    selected.timeout_ = selected.is_replay;
    {
        std::lock_guard<std::mutex> lock(timer_tasks_mutex);
        timer_tasks = selected;
    }

    ESP_LOGI(TAG, "reminder: earliest task saved - ID: %d, Title: %s, Time: %d-%d-%d %d:%d, type:%d, is_replay:%d, timeout_:%d", 
             selected.reminder_id, 
             selected.title.c_str(), 
             selected.year, selected.month, selected.day, selected.hour, selected.minute,
             selected.event_type,
             selected.is_replay,
             selected.timeout_);
}

void HTTP::TimerInit(){
    // 提醒/上报逻辑运行在独立任务中，避免 HTTPS(TLS) 请求阻塞 esp_timer
    // 低栈回调（之前曾导致 esp_timer 栈溢出重启）与阻塞开机 MQTT 连接。
    time_t now = time(nullptr);
    last_reminder_fetch_at_ = 0;  // 开机后立即异步拉一次提醒
    last_state_post_at_ = now;
    xTaskCreate(&HTTP::ReminderTask, "http_reminder", 8192, this, 5, &reminder_task_handle_);
}

void HTTP::ReminderTask(void* arg){
    HTTP *reminder=static_cast<HTTP*>(arg);

    while (true) {
        time_t now;
        time(&now);

        // 提醒触发判断（250ms 粒度足够，提醒精确到分钟）。
        // 只把一份快照交给主循环，绝不让主循环再去读正在被 HTTP 任务改写的
        // timer_tasks（尤其是其中的 std::string）。
        Timer_Task task_snapshot;
        bool dispatch = false;
        {
            std::lock_guard<std::mutex> lock(timer_tasks_mutex);
            task_snapshot = timer_tasks;
            const time_t task_time = TimerTaskTime(task_snapshot);
            if (ReminderTaskShouldDispatch(task_snapshot.reminder_id, task_time, now,
                                           reminder->last_dispatched_reminder_id_,
                                           reminder->last_dispatched_task_time_)) {
                reminder->last_dispatched_reminder_id_ = task_snapshot.reminder_id;
                reminder->last_dispatched_task_time_ = task_time;
                timer_tasks = {};
                dispatch = true;
            }
        }
        if (dispatch) {
            ESP_LOGI(TAG, "reminder: dispatch due task - ID: %d, scheduled: %lld, now: %lld",
                     task_snapshot.reminder_id,
                     static_cast<long long>(TimerTaskTime(task_snapshot)),
                     static_cast<long long>(now));
            if (reminder->timer_slove_) {
                reminder->timer_slove_(task_snapshot);
            }
        }

        bool post_state = false;
        bool fetch_reminders = false;
        {
            std::lock_guard<std::mutex> lock(timer_tasks_mutex);
            if (ReminderPeriodicActionDue(now, reminder->last_state_post_at_, kStatePostIntervalSec)) {
                reminder->last_state_post_at_ = now;
                post_state = true;
            }
            if (ReminderPeriodicActionDue(now, reminder->last_reminder_fetch_at_, kReminderFetchIntervalSec)) {
                reminder->last_reminder_fetch_at_ = now;
                fetch_reminders = true;
            }
        }
        if (post_state) {
            reminder->busy_.store(true);
            reminder->PostState();
        }
        if (fetch_reminders) {
            reminder->busy_.store(true);
            reminder->AskTimerTask();
        }
        reminder->busy_.store(false);

        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

bool HTTP::NeedsWakeFromStandby(time_t now, int lead_seconds) const {
    std::lock_guard<std::mutex> lock(timer_tasks_mutex);
    const time_t task_time = TimerTaskTime(timer_tasks);
    if (ReminderTaskShouldDispatch(timer_tasks.reminder_id, task_time, now + lead_seconds,
                                   last_dispatched_reminder_id_, last_dispatched_task_time_)) {
        return true;
    }
    return ReminderPeriodicActionDue(now, last_state_post_at_, kStatePostIntervalSec) ||
           ReminderPeriodicActionDue(now, last_reminder_fetch_at_, kReminderFetchIntervalSec);
}

void HTTP::set_timer_callback(std::function<void(Timer_Task timer)> callback){
    timer_slove_=callback;
}

time_t HTTP::GetTimerTaskTime() const {
    std::lock_guard<std::mutex> lock(timer_tasks_mutex);
    return TimerTaskTime(timer_tasks);
}

bool HTTP::JudgeTimerTask()
{
    Timer_Task task;
    {
        std::lock_guard<std::mutex> lock(timer_tasks_mutex);
        task = timer_tasks;
    }
    const time_t task_time = TimerTaskTime(task);
    if (task_time == -1) {
        ESP_LOGW(TAG, "任务时间无效，不判断");
        return false;
    }

    time_t now;
    time(&now);
    double diff = difftime(task_time, now);

    if (diff <= 0) {
        ESP_LOGI(TAG, "=====================================");
        ESP_LOGI(TAG, "定时任务时间到！ID: %d, 标题: %s",
                 task.reminder_id, task.title.c_str());
        ESP_LOGI(TAG, "任务时间: %d-%d-%d %d:%d", 
                 task.year, task.month, task.day, task.hour, task.minute);
        ESP_LOGI(TAG, "=====================================");
        return true;
    }

    // 时间未到
    ESP_LOGD(TAG, "任务未触发，剩余 %.0f 秒", diff);
    return false;
}
