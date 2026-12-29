#ifndef AUDIO_SERVICE_H
#define AUDIO_SERVICE_H

#include <memory>
#include <deque>
#include <vector>
#include <condition_variable>
#include <chrono>
#include <mutex>
#include <atomic>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>
#include <esp_timer.h>

#include <opus_encoder.h>
#include <opus_decoder.h>
#include <opus_resampler.h>

#include "audio_codec.h"
#include "audio_processor.h"
#include "uplink_pre_roll.h"
#include "uplink_turn.h"
#include "wake_lookahead.h"
#include "processors/audio_debugger.h"
#include "wake_word.h"
#include "processors/wake_word_level.h"
#include "protocol.h"


/*
 * There are two types of audio data flow:
 * 1. (MIC) -> [Processors] -> {Encode Queue} -> [Opus Encoder] -> {Send Queue} -> (Server)
 * 2. (Server) -> {Decode Queue} -> [Opus Decoder] -> {Playback Queue} -> (Speaker)
 *
 * We use one task for MIC / Speaker / Processors, and one task for Opus Encoder / Opus Decoder.
 * 
 * Decode Queue and Send Queue are the main queues, because Opus packets are quite smaller than PCM packets.
 * 
 */

#define OPUS_FRAME_DURATION_MS 60
#define MAX_ENCODE_TASKS_IN_QUEUE 4
#define MAX_PLAYBACK_TASKS_IN_QUEUE 6 //默认是2,减少内存占用，6帧×60ms=360ms 配合大DMA足够
#define MAX_DECODE_PACKETS_IN_QUEUE (2400 / OPUS_FRAME_DURATION_MS)
#define MAX_SEND_PACKETS_IN_QUEUE (2400 / OPUS_FRAME_DURATION_MS + WakeLookahead::kWindow)
#define ENABLE_PLAYBACK_STARTUP_BUFFER_DELAY 1  // 1: 积累必要首包(默认240ms/4包)后平滑播放，避免抖动与破音
#define ENABLE_PLAYBACK_REBUFFER_DELAY 1        // 1: 播放欠载后重新轻量缓存，避免0-PCM硬切换杂音
#define DEFAULT_PLAYBACK_STARTUP_BUFFER_MS 720  // 12包×60ms，吸收4G 300～600ms抖动，减少播放断续
#define DEFAULT_PLAYBACK_REBUFFER_MS 480        // 欠载后攒 8 包再放，减少反复断
/* 连续出声这么久才当作放歌等长内容。普通回复几秒就结束，不受影响。 */
#define LONG_PLAYBACK_THRESHOLD_MS   8000
/* 长内容卡顿后的补缓冲。音乐/长回复的下行常按 1x 供给，实测
 * 2500ms 仍会在约 65s 后被缓慢抽干；提到 2000ms。普通短语音
 * 仍走 DEFAULT_PLAYBACK_*，不受影响。 */
#define LONG_PLAYBACK_STARTUP_MS     2000  // 首次起播：配合约 2.2s 提示音掩盖等待
#define LONG_PLAYBACK_REBUFFER_MS    4000  // 欠载后重缓冲：长新闻/歌曲需要更深的缓冲
/* 出声中断超过这么久，长内容计时清零。 */
#define LONG_PLAYBACK_RESET_GAP_MS   3000
/* 收到放歌指令后，这段时间内开播都按长内容缓冲。歌曲下载慢时也够用。 */
#define LONG_PLAYBACK_ARM_MS         30000
#define AUDIO_TESTING_MAX_DURATION_MS 10000
#define MAX_TIMESTAMPS_IN_QUEUE 3

/* 播放队列空了之后，下一次检查就要关掉功放。检查间隔 500ms，最坏不超过 1.5s。 */
#define AUDIO_POWER_TIMEOUT_MS 1000
#define AUDIO_POWER_CHECK_INTERVAL_MS 500

#define AUDIO_PRE_ROLL_MAX_DURATION_MS 1000
#define AUDIO_LISTEN_ARMING_PRE_ROLL_DURATION_MS 1500


#define AS_EVENT_AUDIO_TESTING_RUNNING      (1 << 0)
#define AS_EVENT_WAKE_WORD_RUNNING          (1 << 1)
#define AS_EVENT_AUDIO_PROCESSOR_RUNNING    (1 << 2)
#define AS_EVENT_PLAYBACK_NOT_EMPTY         (1 << 3)

struct AudioServiceCallbacks {
    std::function<void(void)> on_send_queue_available;
    std::function<void(const std::string&)> on_wake_word_detected;
    std::function<void(bool)> on_vad_change;
    std::function<void(void)> on_audio_testing_queue_full;
    std::function<void(void)> on_playback_drained;
};


enum AudioTaskType {
    kAudioTaskTypeEncodeToSendQueue,
    kAudioTaskTypeEncodeToTestingQueue,
    kAudioTaskTypeDecodeToPlaybackQueue,
};

struct AudioTask {
    AudioTaskType type;
    std::vector<int16_t> pcm;
    uint32_t timestamp = 0;
    uint32_t wake_epoch = 0;
    uint32_t generation = 0;
    bool pre_roll = false;
    bool vad_speech = false;
    bool local = false;
};

struct DebugStatistics {
    uint32_t input_count = 0;
    uint32_t decode_count = 0;
    uint32_t encode_count = 0;
    uint32_t playback_count = 0;
};

class AudioService {
public:
    AudioService();
    ~AudioService();

    void Initialize(AudioCodec* codec);
    void Start();
    void Stop();
    void EncodeWakeWord();
    std::unique_ptr<AudioStreamPacket> PopWakeWordPacket();
    const std::string& GetLastWakeWord() const;
    bool IsVoiceDetected() const { return voice_detected_; }
    int32_t LastOutputPeak() const { return last_output_peak_.load(std::memory_order_relaxed); }
    // AEC 消完后残差仍然很大，才算有人在说。喇叭回声的残差远小于咪头。
    bool NearEndAboveEcho() const { return near_end_.load(std::memory_order_relaxed); }
    bool ImpulseGuardActive() const;
    bool IsIdle();
    bool IsWakeWordRunning() const { return xEventGroupGetBits(event_group_) & AS_EVENT_WAKE_WORD_RUNNING; }
    bool IsAudioProcessorRunning() const { return xEventGroupGetBits(event_group_) & AS_EVENT_AUDIO_PROCESSOR_RUNNING; }

    void EnableWakeWordDetection(bool enable);
    /**
     * 播放中只把 AEC 之后的人声送给命令词。不占用咪头输入，语音处理继续跑。
     * 认出「小慧小慧」才回调唤醒，其它话不打断。
     */
    void EnableSpeakingCommand(bool enable, bool during_reply = false);
    /** 调音量会让回声突然变大。这段时间不要把残差当成「小慧小慧」。 */
    void IgnoreBargeInAfterVolumeChange();
    void EnableVoiceProcessing(bool enable, bool warmup = false);
    void EnableAudioTesting(bool enable);
    void EnableDeviceAec(bool enable);
    /** AFE 继续跑（AEC、唤醒词照常），只是不再编码上行。 */
    void SetUplinkMuted(bool muted) { uplink_muted_.store(muted, std::memory_order_relaxed); }
    // Hold the current listen turn while the local wake acknowledgement plays.
    // The server may already have received listen/start, but it must receive no
    // microphone PCM until the prompt has drained.
    void HoldUplinkForWakeAck();
    bool ReleaseUplinkAfterWakeAck();
    // Reset all pending audio at the accepted hardware / local detector time.
    void BeginWakeCapture(int64_t detected_us);
    void BeginListenPreRollCapture(int max_duration_ms = AUDIO_LISTEN_ARMING_PRE_ROLL_DURATION_MS);
    void CancelListenPreRollCapture();
    uint32_t BeginUplinkTurn(bool guard_wake);
    bool IsUplinkStarting(uint32_t id);
    bool CanSendUplink(uint32_t id);
    bool FinishUplinkStart(uint32_t id, bool sent);
    void CloseUplinkTurn();
    void DropFailedUplink(uint32_t id);

    /**
     * Temporarily stop feeding AFE/wake-word while a long CPU/SPI job runs
     * (camera JPEG encode, TF card on shared pins). Prevents
     * "Ringbuffer of AFE(FEED) is full" storms. Nested calls are counted.
     */
    void PauseInputFeeding();
    void ResumeInputFeeding();

    void SetCallbacks(AudioServiceCallbacks& callbacks);

    bool PushPacketToDecodeQueue(std::unique_ptr<AudioStreamPacket> packet,
                                 bool wait = false, bool local = false);
    void BeginPlaybackStream(int startup_buffer_ms = 480, bool reply_cue = false);
    /** 服务器要放歌等长内容。开播前就把缓冲门槛提到长内容档。 */
    void ArmLongPlayback();
    void EndPlaybackStream();
    /** tts stop 之后又来了音频：清掉结束标记，让后面的包继续播。 */
    void ContinuePlaybackStream();
    void AbortPlayback();
    std::unique_ptr<AudioStreamPacket> PopPacketFromSendQueue(uint32_t& turn);
    // frame_duration_ms: local OGG packet duration. Most prompts are 60 ms;
    // wait_music.ogg is 20 ms. Wrong values only skew buffer accounting.
    void PlaySound(const std::string_view& sound, int frame_duration_ms = 60, uint32_t wake_epoch = 0);
    /**
     * 只允许当前任务再送一次本地音（关机「再见」）。
     * 其它任务之后送来的语音直接丢掉。
     */
    void SealOutput();
    /** 关机：丢掉待播音频并关掉喇叭，之后不再重新打开。 */
    void CutOutput();
    bool ReadAudioData(std::vector<int16_t>& data, int sample_rate, int samples);
    void ResetDecoder();
    /** True when TTS/output queues are empty (encode/mic queues may still be busy). */
    bool IsPlaybackIdle();
    /** True after AbortPlayback/EndPlaybackStream until BeginPlaybackStream again. */
    bool IsPlaybackStreamEnded();
    bool IsLongPlaybackArmed() const { return esp_timer_get_time() < long_playback_armed_until_us_; }
    /** 本段播放已经送进喇叭的毫秒数。字幕用它跟上声音。 */
    uint32_t PlaybackOutputMs() const { return playback_output_ms_.load(std::memory_order_relaxed); }
    void ResetPlaybackClock() { playback_output_ms_.store(0, std::memory_order_relaxed); }

private:
    AudioCodec* codec_ = nullptr;
    AudioServiceCallbacks callbacks_;
    std::unique_ptr<AudioProcessor> audio_processor_;
    std::unique_ptr<WakeWord> wake_word_;
    std::unique_ptr<AudioDebugger> audio_debugger_;
    std::unique_ptr<OpusEncoderWrapper> opus_encoder_;
    std::unique_ptr<OpusDecoderWrapper> opus_decoder_;
    OpusResampler input_resampler_;
    OpusResampler reference_resampler_;
    OpusResampler output_resampler_;
    DebugStatistics debug_statistics_;

    EventGroupHandle_t event_group_;

    // Audio encode / decode
    TaskHandle_t audio_input_task_handle_ = nullptr;
    TaskHandle_t audio_output_task_handle_ = nullptr;
    TaskHandle_t opus_codec_task_handle_ = nullptr;
    // opus_codec task stack in PSRAM to save ~26KB SRAM
    StackType_t* opus_codec_task_stack_ = nullptr;
    StaticTask_t* opus_codec_task_buffer_ = nullptr;
    std::mutex audio_queue_mutex_;
    std::condition_variable audio_queue_cv_;
    std::deque<std::unique_ptr<AudioStreamPacket>> audio_decode_queue_;
    std::deque<std::unique_ptr<AudioStreamPacket>> audio_send_queue_;
    std::deque<std::unique_ptr<AudioStreamPacket>> audio_testing_queue_;
    std::deque<std::unique_ptr<AudioTask>> audio_encode_queue_;
    std::deque<std::unique_ptr<AudioTask>> audio_playback_queue_;
    // For server AEC
    std::deque<uint32_t> timestamp_queue_;

    // Pre-roll capture state (see BeginListenPreRollCapture)
    UplinkTurn uplink_turn_;
    WakeLookahead wake_lookahead_;
    UplinkPreRoll pre_roll_;
    size_t pending_pre_roll_ = 0;
    int64_t wake_cut_us_ = 0;
    bool handoff_pending_ = false;
    bool audio_pre_roll_armed_ = false;
    int audio_pre_roll_max_duration_ms_ = AUDIO_PRE_ROLL_MAX_DURATION_MS;

    struct OpusPacketMeta {
        uint32_t offset;
        uint32_t length;
        int sample_rate;
        int frame_duration;
        uint32_t timestamp;
        uint32_t wake_epoch;
        bool local;
    };
    static constexpr size_t kOpusPsramCapacity = 512 * 1024;
    static constexpr size_t kOpusMetaCapacity = 4096;
    uint8_t* opus_psram_buffer_ = nullptr;
    OpusPacketMeta* opus_packet_meta_ = nullptr;
    size_t opus_read_offset_ = 0;
    size_t opus_write_offset_ = 0;
    size_t opus_used_bytes_ = 0;
    size_t opus_meta_head_ = 0;
    size_t opus_meta_tail_ = 0;
    size_t opus_meta_count_ = 0;
    int opus_buffered_duration_ms_ = 0;
    int playback_startup_buffer_ms_ = 480;
    int playback_resume_buffer_ms_ = 720;
    // After a TTS start there can be a tool-call/LLM gap before the first
    // Opus packet. Do not treat that gap as an underrun and inflate it to the
    // 4 s rebuffer watermark; just keep waiting for the requested startup fill.
    int64_t playback_start_grace_until_us_ = 0;
    uint32_t long_playback_ms_ = 0;
    int64_t long_playback_last_us_ = 0;
    int64_t long_playback_armed_until_us_ = 0;
    bool LongPlaybackLocked(int64_t now_us) const;
    bool playback_stream_ended_ = true;
    bool playback_started_ = false;
    // Local PCM cursor, protected by audio_queue_mutex_. Never enters Opus FIFO.
    size_t cue_source_offset_ = 0;
    size_t cue_position_ = 0;
    size_t cue_end_ = 0;
    uint32_t playback_generation_ = 0;
    std::atomic<bool> output_cut_{false};
    std::atomic<bool> output_sealed_{false};
    TaskHandle_t output_seal_owner_ = nullptr;
    std::atomic<uint32_t> playback_output_ms_{0};

    bool wake_word_initialized_ = false;
    bool audio_processor_initialized_ = false;
    std::atomic<bool> speaking_command_{false};
    std::atomic<int64_t> barge_in_quiet_until_us_{0};
    std::atomic<bool> uplink_muted_{false};
    std::atomic<bool> uplink_held_for_ack_{false};
    // DSP changes run only on audio_input, between AFE feeds.
    std::atomic<bool> speaking_aec_{false};
    std::atomic<int64_t> ack_playback_until_us_{0};
    bool feed_aec_active_ = false;
    std::mutex command_feed_mutex_;
    std::condition_variable command_feed_cv_;
    std::deque<std::vector<int16_t>> command_feed_queue_;
    std::deque<std::vector<int16_t>> command_preroll_;
    bool command_was_hot_ = false;
    int64_t command_hot_until_us_ = 0;
    WakeWordLevel command_level_;
    uint32_t command_frames_ = 0;
    uint32_t command_drops_ = 0;
    TaskHandle_t command_feed_task_ = nullptr;
    StackType_t* command_feed_stack_ = nullptr;
    StaticTask_t* command_feed_task_buffer_ = nullptr;
    bool voice_detected_ = false;
    std::atomic<int32_t> last_output_peak_{0};
    std::atomic<bool> near_end_{false};
    bool service_stopped_ = true;
    bool audio_input_need_warmup_ = false;
    int input_feed_pause_count_ = 0;
    EventBits_t input_feed_paused_bits_ = 0;

    esp_timer_handle_t audio_power_timer_ = nullptr;
    std::chrono::steady_clock::time_point last_input_time_;
    std::chrono::steady_clock::time_point last_output_time_;

    void AudioInputTask();
    void AudioOutputTask();
    void OpusCodecTask();
    void SpeakingCommandTask();
    void EnsureSpeakingCommandTask();
    void QueueSpeakingCommand(const std::vector<int16_t>& pcm);
    /**
     * Queue PCM for Opus encode. Normally waits for encoder catch-up (no drops).
     * If the send queue is already full, returns false immediately instead of
     * blocking AFE fetch forever (avoids permanent AFE(FEED) full storms).
     */
    bool PushTaskToEncodeQueue(AudioTaskType type, std::vector<int16_t>&& pcm,
                               bool wait = true, int64_t captured_us = 0);
    void SetDecodeSampleRate(int sample_rate, int frame_duration);
    bool CanDecodeOpusLocked();
    std::unique_ptr<AudioStreamPacket> PopOpusPacketLocked();
    void ClearOpusBufferLocked();
    bool PlaybackIdleLocked() const;
    void CheckAndUpdateAudioPowerState();
    std::vector<int16_t> ExtractMono16k(const std::vector<int16_t>& data) const;
    void CapturePreRollPcm(std::vector<int16_t> mono, int64_t captured_us);
    void ClearUplinkLocked();
    void UpdateFeedAec(const std::vector<int16_t>& input);
    int ack_mic_peak_ = 0;
    int ack_ref_peak_ = 0;
    unsigned ack_blocks_ = 0;
    void PushAecReference(const int16_t* pcm, size_t samples);
    void FillAecReference(int16_t* interleaved, size_t frames);
    void ResetAecReference();
    void UpdateNearEnd(const int16_t* interleaved, size_t frames, int channels);
    std::mutex aec_ref_mutex_;
    std::vector<int16_t> aec_ref_ring_;
    uint32_t aec_ref_write_ = 0;
    uint32_t aec_ref_read_ = 0;
};

#endif
