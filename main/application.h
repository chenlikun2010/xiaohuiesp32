#ifndef _APPLICATION_H_
#define _APPLICATION_H_

#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <esp_timer.h>
#include <esp_pm.h>

#include <string>
#include <mutex>
#include <deque>
#include <memory>
#include <atomic>
#include <functional>
#include <vector>
#include <cstdint>

#include "protocol.h"
#include "ota.h"
#include "audio_service.h"
#include "device_state_event.h"


#define MAIN_EVENT_SCHEDULE (1 << 0)
#define MAIN_EVENT_SEND_AUDIO (1 << 1)
#define MAIN_EVENT_WAKE_WORD_DETECTED (1 << 2)
#define MAIN_EVENT_VAD_CHANGE (1 << 3)
#define MAIN_EVENT_ERROR (1 << 4)
#define MAIN_EVENT_CHECK_NEW_VERSION_DONE (1 << 5)
#define MAIN_EVENT_CLOCK_TICK (1 << 6)

class HTTP;
struct Timer_Task;


enum AecMode {
    kAecOff,
    kAecOnDeviceSide,
    kAecOnServerSide,
};

class Application {
public:
    static Application& GetInstance() {
        static Application instance;
        return instance;
    }
    // 删除拷贝构造函数和赋值运算符
    Application(const Application&) = delete;
    Application& operator=(const Application&) = delete;

    void Start();
    void MainEventLoop();
    DeviceState GetDeviceState() const { return device_state_; }
    bool IsVoiceDetected() const { return audio_service_.IsVoiceDetected(); }
    void Schedule(std::function<void()> callback);
    void SetDeviceState(DeviceState state);
    void Alert(const char* status, const char* message, const char* emotion = "", const std::string_view& sound = "");
    void DismissAlert();
    void AbortSpeaking(AbortReason reason);
    void ToggleChatState();
    void StartListening();
    void StopListening();
    void Reboot();
    bool HasProtocol() const { return protocol_ != nullptr; }
    /** 关掉当前 MQTT/UDP，不立刻再建连。切网关射频前调用。 */
    void ReleaseProtocolTransport();
    /** 按当前 GetNetwork() 重连业务通道，不重启。 */
    void ReconnectOnCurrentNetwork();
    void WakeWordInvoke(const std::string& wake_word);
    /** 外部芯片在播放中听到唤醒词：打断回到聆听，保持当前的实时模式。 */
    void BargeInFromExternalWake(int64_t detected_us);
    bool CanEnterSleepMode();
    /** 待机浅睡循环每拍调用：刷新时钟；返回 true 表示要整机醒来。 */
    bool OnStandbyTick();
    void SendMcpMessage(const std::string& payload);
    void SetAecMode(AecMode mode);
    AecMode GetAecMode() const { return aec_mode_; }
    void PlaySound(const std::string_view& sound);
    AudioService& GetAudioService() { return audio_service_; }

    // ---- Photo job: one active job, one owner, explicit cancel ----
    using PhotoReply = std::function<void(int, const std::string&)>;
    /** Start a photo job on its own task. Returns false if a job is active. */
    bool StartPhotoJob(int mcp_id, const std::string& question, PhotoReply reply);
    /** Invalidate the active job and clear the visible preview immediately. */
    bool CancelPhotoJob(const char* reason);
    /** Called from the photo task / TF worker; safe from any task. */
    void NotifyPhotoUploadDone(uint32_t generation, const std::string& result);
    void NotifyPhotoTfDone(uint32_t generation, bool success);
    void NotifyPhotoTfUnavailable(uint32_t generation);
    /** Start the wait music right after capture, before TF probe / cloud upload. */
    void NotifyPhotoCaptured(uint32_t generation);
    bool HasActivePhotoJob();
    void CheckAndResetMicrophone(const Timer_Task& task);
    void SendNotifyMessage(const std::string& text, bool interrupt) ;
    /** Start a chat and let the server synthesize the wake acknowledgement. */
    void StartVoiceChatWithServerAck(const std::string& text, int64_t detected_us);
    bool EnsureAudioChannelOpened();
private:
    Application();
    ~Application();

    std::mutex mutex_;
    std::deque<std::function<void()>> main_tasks_;
    std::unique_ptr<Protocol> protocol_;
    EventGroupHandle_t event_group_ = nullptr;
    esp_timer_handle_t clock_timer_handle_ = nullptr;
    volatile DeviceState device_state_ = kDeviceStateUnknown;
    ListeningMode listening_mode_ = kListeningModeAutoStop;
    AecMode aec_mode_ = kAecOff;
    std::mutex error_text_mutex_;
    std::string last_error_message_;
    AudioService audio_service_;

    bool has_server_time_ = false;
    std::atomic<bool> aborted_{false};
    std::atomic<bool> tts_stream_active_{false};
    std::atomic<bool> tts_waiting_for_drain_{false};
    std::atomic<bool> tts_segment_stopped_{false};
    std::atomic<bool> follow_on_open_{false};
    std::atomic<int64_t> accept_downlink_until_us_{0};
    std::atomic<int64_t> speaking_hold_until_us_{0};
    std::atomic<int64_t> listen_hold_until_us_{0};
    std::atomic<int64_t> last_downlink_us_{0};
    std::atomic<int64_t> follow_on_idle_us_{600 * 1000};
    // Suppress a stale TTS start that belongs to a photo turn we just cancelled.
    std::atomic<int64_t> suppress_tts_until_us_{0};
    // While a local wake ack plays, drop a cloud TTS whose first sentence is
    // another "在的/在呢" (server-generated duplicate), even if it arrives late.
    std::atomic<int64_t> local_ack_guard_until_us_{0};
    // This applies only to the first real STT. Never extend the TTS mute.
    std::atomic<uint32_t> pending_wake_stt_{0};
    std::atomic<int64_t> local_detected_us_{0};
    // Unified wake/ack ownership. Every accepted wake gets one epoch; only
    // the first source within the dedupe window owns the turn, and only that
    // epoch may play one local ack.
    std::atomic<uint32_t> wake_epoch_{0};
    std::atomic<uint32_t> ack_epoch_{0};
    std::atomic<int64_t> last_wake_source_us_{0};
    std::atomic<bool> ack_text_owner_{false};
    // After a local "在的", mute the server's duplicate ack TTS segment
    // (both sentence text and audio) until this deadline. A real STT clears
    // it immediately so the actual answer is not suppressed.
    std::atomic<int64_t> drop_tts_until_us_{0};

    struct PhotoJob {
        uint32_t generation = 0;
        int mcp_id = 0;
        std::string question;
        std::shared_ptr<std::vector<uint8_t>> jpeg;
        PhotoReply reply;
        std::atomic<bool> cancelled{false};
        bool upload_done = false;
        bool tf_done = false;
        bool reply_sent = false;
        std::string result;
    };
    struct PhotoTaskArg {
        Application* app = nullptr;
        std::shared_ptr<PhotoJob> job;
    };
    std::mutex photo_mutex_;
    std::shared_ptr<PhotoJob> photo_job_;
    std::atomic<uint32_t> photo_generation_{0};
    // Number of PhotoTaskEntry tasks still running. CancelPhotoJob() clears
    // photo_job_ immediately, so this is the only signal that a cancelled
    // capture/encode/upload is still touching the camera or network.
    std::atomic<int> photo_task_active_{0};
    std::atomic<bool> photo_display_active_{false};
    // Only prompt/abort playback once for a missing TF card. Reset when a card
    // is actually detected again.
    bool photo_tf_missing_notified_ = false;

    // Network sends must never run on the main event loop: a long 4G HTTP
    // upload holds the AT transaction lock and would otherwise freeze state.
    SemaphoreHandle_t uplink_sem_ = nullptr;
    TaskHandle_t uplink_task_handle_ = nullptr;
    std::mutex uplink_write_mutex_;
    uint32_t last_sent_turn_ = 0;
    uint32_t sent_frames_ = 0;
    void QueueListenStart(bool interrupt);
    void DrainUplink();
    std::mutex protocol_tx_mutex_;
    std::deque<std::function<void()>> protocol_tx_tasks_;
    SemaphoreHandle_t protocol_tx_sem_ = nullptr;
    TaskHandle_t protocol_tx_task_handle_ = nullptr;
    void EnqueueProtocolTask(std::function<void()> fn);
    static void UplinkTaskEntry(void* arg);
    static void ProtocolTaskEntry(void* arg);
    static void PhotoTaskEntry(void* arg);
    // Runs the photo job to completion with normal stack unwinding; the task
    // entry deletes itself only after this returns and job/result are gone.
    static void RunPhotoJob(Application* app, std::shared_ptr<PhotoJob> job);
    void MaybeReleasePhotoJobLocked();
    void OnPhotoUploadDone(uint32_t generation, const std::string& result);
    void OnPhotoTfDone(uint32_t generation, bool success);
    void OnPhotoTfUnavailable(uint32_t generation);
    /** Clear the current photo preview + chat text at the end of a photo turn. */
    void ClearPhotoDisplay();
    // 唤醒词打断后的那句短回复不要套用歌曲空档等待。
    std::atomic<bool> barge_in_quick_listen_{false};
    bool barge_in_pending_ = false;
    // Written by the protocol callback, read by the main loop.
    std::mutex tts_text_mutex_;
    std::string tts_sentence_a_;
    std::string tts_sentence_b_;
    struct SpeechCaption {
        std::string text;
        uint32_t start_ms = 0;
        uint32_t end_ms = 0;
    };
    std::mutex speech_caption_mutex_;
    std::deque<SpeechCaption> speech_captions_;
    uint32_t speech_caption_enqueued_ms_ = 0;
    std::atomic<bool> speech_caption_active_{false};
    size_t speech_caption_index_ = 0;
    int64_t speech_caption_show_us_ = 0;
    std::string speech_caption_shown_text_;
    size_t speech_caption_shown_chars_ = static_cast<size_t>(-1);
    esp_timer_handle_t speech_caption_timer_ = nullptr;
    bool pending_idle_ = false;
    int idle_grace_needed_ = 5;
    int idle_grace_count_ = 0;
    int clock_ticks_ = 0;
    std::atomic<bool> vad_speaking_{false};  //申请一个变量有判断是否在说话
    std::atomic<int64_t> vad_speech_started_us_{0};
    std::atomic<int64_t> last_local_vad_stop_us_{0};
    std::atomic<int> last_vad_speech_ms_{0};
    int last_interim_logged_turn_ = -1;
    // Local wait music: only for the cloud-processing window after the user
    // stops speaking. It is never started for wake/TTS/other prompts.
    std::atomic<bool> wait_cue_active_{false};
    std::atomic<int64_t> wait_cue_until_us_{0};
    std::atomic<bool> photo_answer_pending_{false};
    std::atomic<bool> drop_tts_segment_{false};
    int  idle_sleep_count_ = 0;// 记录Idle状态的持续时间
    // 用户刚唤醒后的这段时间里，连不上服务器也不许回到待机时钟和浅睡。
    int64_t user_wake_guard_until_us_ = 0;
    int wake_connect_attempts_ = 0;
    bool wake_ack_pending_ = false;
    std::atomic<bool> wake_retry_pending_{false};
    esp_pm_lock_handle_t cpu_full_lock_ = nullptr;  // 非待机时锁住 240MHz，AFE/编解码要满频
    bool cpu_full_held_ = false;
    HTTP* http_ = nullptr;
    time_t standby_shown_time_ = 0;
    void EnterStandby();
    void NoteUserWake();
    void CancelUserWakeGuard();
    bool UserWakeGuardActive() const;
    bool AcceptWakeSource(uint32_t& epoch, const char* source, int64_t detected_us);
    void PlayWakeAck(uint32_t epoch, const char* source);
    void RestartTurnFromWake(uint32_t epoch, const char* source);
    void TryFinishUserWake(uint32_t epoch = 0);
    void ScheduleWakeConnectRetry(uint32_t epoch);
    std::atomic<bool> listen_activity_pending_{false};
    int64_t listen_grace_deadline_us_ = 0;
    // The wake acknowledgement adds its own 20 s hold before silence counts.
    static constexpr int kInitialSilenceSeconds = 10;
    static constexpr int kFollowUpSilenceSeconds = 15;
    std::atomic<int> listen_silence_limit_{kInitialSilenceSeconds};
    int  listen_sleep_count_ = 0;
    int  listen_vad_pause_seconds_ = 0;
    int  stale_tts_seconds_ = 0;
    bool timer_task_processing_ = false;  // 定时任务防重入标志
    int  pending_reminder_type_ = 0;     // 闹钟播完后待发送的提醒类型
    TaskHandle_t check_new_version_task_handle_ = nullptr;
    TaskHandle_t main_event_loop_task_handle_ = nullptr;

    int time_sum_long = 0;
    int time_sum_short = 0;
    int time_count_short = 0;
    int time_count_long = 0;
    int time_delta = 0;
    int vad_true_time = 0;

    void OnWakeWordDetected();
    void MaybeStartWaitCue(int speech_ms);
    void StopWaitCue(const char* reason);
    void CheckNewVersion(Ota& ota);
    void ShowActivationCode(const std::string& code, const std::string& message);
    void SetListeningMode(ListeningMode mode);
    ListeningMode PrepareListeningModeForChat();
    void DisableAecOnStandby();
    void ReminderTypeChoice(const Timer_Task& task);
    bool IsTtsPlaybackActive();
    bool TtsTextContains(const char* needle);
    void CancelPendingIdle();
    void RequestEnterIdle(int grace_seconds = 5);
    void TryFinishPendingIdle();
    void ArmDownlinkGrace();
    void ResumePlaybackFromDownlink();
    bool SpeakingHoldActive() const;
    void MaybeReturnToListening();
    void ResetSpeechCaptions();
    void EnqueueSpeechCaption(const std::string& text);
    void NoteSpeechCaptionAudio(int frame_ms);
    void CloseSpeechCaptionAudio();
    void UpdateSpeechCaption();
};


class TaskPriorityReset {
public:
    TaskPriorityReset(BaseType_t priority) {
        original_priority_ = uxTaskPriorityGet(NULL);
        vTaskPrioritySet(NULL, priority);
    }
    ~TaskPriorityReset() {
        vTaskPrioritySet(NULL, original_priority_);
    }

private:
    BaseType_t original_priority_;
};

#endif // _APPLICATION_H_
