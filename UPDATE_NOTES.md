# 更新说明

## 2026-12-15 v2.3.14（生产环境、拍照等待、音频播放与唤醒应答修复）

本次更新基于 `xiaohui-esp32-MYZH-2.3.14` 源码，主要解决以下问题：
1. 拍照前后等待时间长，等待音乐开始晚、时长短。
2. 拍照回复语音卡顿、波动，等待音乐结束后出现较长静音。
3. 云端唤醒应答只播放了后半段，前半段丢失。
4. 云端识别结果把本地唤醒应答“在的”和真实指令粘在一起。
5. 生产环境 HTTPS/OTA 地址配置及 4G 模组 TLS 兼容条件。

---

### 1. TF 卡探测移出拍照关键路径（缩短拍照等待）

**原问题：**
- 拍照任务每次都会调用 `ProbeTfCard()` 探测 TF 卡。
- 无卡时失败结果只缓存 60 秒；超过 60 秒后的下一张照片会再次探测。
- 探测 TF 卡时需要先 suspend 相机、释放 GPIO12/13 给 TF 卡 SPI、挂载失败后再重新初始化相机；
  日志实测这段耗时约 0.5～2 秒，且阻塞云端图片上传的开始。
- 没有插入 TF 卡时，这段耗时对用户没有任何收益。

**修改内容：**
- `Application::Start()` 中，在 `board.AfterNetworkReady()` 之后、系统启动阶段主动调用一次
  `board.ProbeTfCard()`。
  - 此时相机已经初始化后又挂起（`Camera deinit` 已完成），探测不需要再 suspend/恢复相机。
  - 开机日志实测：TF 卡挂载失败耗时约 0.26 秒（如 `11755 → 12015`）。
- `xiaohuiwulala.cc` 中，无卡失败缓存时间由 60 秒改为 30 分钟
  （`now + 30LL * 60 * 1000 * 1000` 微秒）。
- 拍照任务仍调用 `ProbeTfCard()`，但无卡命中缓存时立即返回 `false`，不会再操作相机和 TF 卡。

**修改后行为：**
- 开机后检测一次 TF 卡。
- 无卡时：30 分钟内所有拍照直接按“无卡”处理，不再 suspend/恢复相机，不再重复挂载 TF 卡。
- 30 分钟后如果再次拍照，会再探测一次 TF 卡；如果仍无卡，再缓存 30 分钟。
- 如果中途插入 TF 卡：需要重启设备，或等待 30 分钟后的下一次探测。
- 有卡时：拍照仍会把同一张 JPEG 排入 TF 卡保存队列，行为不变。

**涉及文件：**
- `main/application.cc`（启动时调用 `board.ProbeTfCard()`）
- `main/boards/xiaohuiwulala/xiaohuiwulala.cc`（无卡缓存 60 秒 → 30 分钟）

---

### 2. 拍照等待音乐提前播放并加长

**原问题：**
- 等待音乐原来在“抓拍完成 → TF 卡探测失败”之后才开始，拍照后约 2～3 秒才听到声音。
- `wait_music.ogg` 原始素材约 4 秒；等待超过 4 秒时需要循环，循环间存在短暂空隙。
- 当云端回复较慢时，音乐结束到语音开始之间有明显静音，用户感觉“出音很慢、音乐太短”。

**修改内容：**
- 新增 `Application::NotifyPhotoCaptured(uint32_t generation)`：
  - 在 `RunPhotoJob()` 中抓拍成功（`CaptureToJpeg` 完成且 JPEG 非空）后立即调度调用，
    位置在 TF 卡探测和云端 HTTP 上传之前。
  - 先检查该 generation 的拍照任务是否仍有效/未取消，再启动等待音乐：
    - `wait_cue_active_ = true`
    - `wait_cue_until_us_ = now + 20 秒`
    - `audio_service_.AbortPlayback()` 后播放 `OGG_WAIT_MUSIC`。
- `OnPhotoTfUnavailable()` 不再重复播放或打断等待音乐，只负责标记 TF 状态、释放任务。
- 等待音乐循环条件修改：
  - 原来 `on_playback_drained` 中只要 `tts_stream_active_` 或 `device_state_ == Speaking`
    就提前结束等待音乐，导致拍照前云端旧 TTS 流仍标记 active 时，等待音乐只播 4 秒就被清掉。
  - 现在只在达到 `wait_cue_until_us_` 超时，或被 `StopWaitCue()` 明确停止（唤醒/STT/TTS/状态切换）时结束；
    否则继续重新播放等待音乐。
- `wait_music.ogg` 由约 4 秒扩展为 **12 秒连续音频**：
  - 原 OGG 的 OpusHead/OpusTags 保留，音频页按顺序重复 3 遍，
    更新了 Ogg 页码、granule position 和 CRC，最后一个音频页设置 EOS。
  - 12 秒内不需要循环，避免 4 秒循环边界；超过 12 秒仍由原有循环逻辑继续，最长 20 秒超时。

**修改后行为：**
- 拍照命令 → 抓拍完成（约 1 秒）后立刻开始等待音乐，不再等 TF 探测和上传。
- 等待音乐持续播放至云端回复音频到达或 20 秒超时。
- 等待期间如果云端还残留拍照结果之前的旧音频包，会被丢弃，不混入等待音乐。
- 拍照结果发送后、第一包回复音频到达时停止等待音乐并开始播放 TTS 回复。

**涉及文件：**
- `main/application.cc`（`NotifyPhotoCaptured`、`NotifyPhotoTfUnavailable`、`on_playback_drained`、`Wait cue` 逻辑）
- `main/application.h`（新增 `NotifyPhotoCaptured` 声明）
- `main/assets/common/wait_music.ogg`（4 秒 → 12 秒连续音频）

---

### 3. 修复拍照回复语音卡顿、波动以及等待音乐后的长静音

**原问题（日志定位）：**
1. `PlaySound`/等待音乐结束时会调用 `EndPlaybackStream`，之后 `AbortPlayback` 会把底层播放流标记为 ended；
   云端拍照回复如果继续沿用原来的 TTS 流（没有新的 `tts start`），后续 Opus 包会因为
   `playback_stream_ended_ == true` 而逐包立即起播，日志表现为连续打印：
   `Opus FIFO primed: 60 ms ...`
   没有 720ms 启动缓冲，声音断断续续。
2. 等待音乐是本地提示音，但它也在 `AudioOutputTask` 中累计进 `long_playback_ms_`。
   当等待时间较长（等待音乐累计超过 8 秒阈值），拍照回复 TTS 启动时被误判为“长内容播放”：
   - `Playback stream begin, startup buffer=2000 ms`
   - `Opus FIFO primed: 2040 ms`
   即等待音乐结束后还要静音约 2 秒才出声；如果中途欠载还会触发 4000ms 重缓冲：
   `Playback underrun, rebuffering to 4000 ms (long playback)`。

**修改内容：**
- 本地提示音增加 `local` 标记，贯穿以下结构：
  - `AudioStreamPacket::local`
  - `AudioTask::local`
  - `OpusPacketMeta::local`
- `PushPacketToDecodeQueue()` 记录本地/云端标记，`PopOpusPacketLocked()` 与解码任务透传该标记。
- `AudioOutputTask()` 中只有非本地音频（云端 TTS）才累计 `long_playback_ms_` 和更新时间戳；
  本地提示音（等待音乐、唤醒应答等）不再影响长内容播放判定。
- `AbortPlayback()` 中排入的静音占位任务也标记为 `local = true`，不参与长播累计。
- 拍照回复音频处理（`OnIncomingAudio`）：
  - 使用 `photo_answer_pending_` 标记“拍照 MCP 结果已发送、等待回复音频”。
  - 拍照等待期间（`wait_cue_active_ == true` 且 `photo_answer_pending_ == false`）收到的旧音频包直接丢弃。
  - `photo_answer_pending_ == true` 后的第一包回复音频：
    1. `StopWaitCue("photo answer audio")` 停止等待音乐；
    2. `ResetDecoder()` 清除等待音乐残留；
    3. `BeginPlaybackStream(DEFAULT_PLAYBACK_STARTUP_BUFFER_MS)`（720ms）；
    4. 标记 `tts_stream_active_ = true`，并同步设备状态为 Speaking。
  - 如果等待音乐已经自然结束，但云端 TTS 流仍标记 active 且底层播放流 ended：
    重新 `ResetDecoder()` + `BeginPlaybackStream(720ms)`，恢复正常的启动缓冲。
- 新增 `AudioService::IsPlaybackStreamEnded()` 供上述状态判断使用。
- 结果：拍照回复使用正常 720ms 启动缓冲，不再被抬到 2000ms/4000ms；
  日志中只出现一次 `Opus FIFO primed: 720 ms`，不再出现逐包 60ms priming。

**修改后行为：**
- 拍照回复语音在等待音乐结束后约 720ms 内起播，不再有 2 秒静音。
- 等待音乐自身不会触发长内容缓冲策略。
- 长新闻/歌曲仍可通过原有 `ArmLongPlayback()` 路径使用深缓冲（显式触发，不受本地提示音影响）。

**涉及文件：**
- `main/protocols/protocol.h`
- `main/audio/audio_service.h`
- `main/audio/audio_service.cc`
- `main/application.cc`（`OnIncomingAudio`、`OnPhotoUploadDone` 等）
- `main/application.h`

---

### 4. 修复云端重复唤醒应答只播后半段

**原问题：**
- 设备唤醒时先本地播放“在的”；云端随后可能再下发一段“我在呢，您说吧，想聊点什么呢？”之类的应答。
- 该应答被判定为重复唤醒应答后，只设置了 `drop_tts_until_us_ = 当前 + 5 秒`。
- 如果这句云端应答超过 5 秒，5 秒后剩余的音频和后续状态切换会被放出来，
  用户听到的就是“前半段被吞掉、只播后半段”。

**修改内容：**
- 新增 `drop_tts_segment_` 原子标记。
- 当 `tts start` 满足重复唤醒应答条件时：
  - 设置 `drop_tts_segment_ = true`，立即返回，不启动 TTS 播放；
- 在 `drop_tts_segment_ == true` 期间：
  - `OnIncomingAudio()` 丢弃全部音频包；
  - `sentence_start` 丢弃对应文字，不显示半截字幕；
  - 直到收到该段 `tts stop`：
    - 清除 `drop_tts_segment_` 和 `drop_tts_until_us_`；
    - 记录 `Cloud wake ack TTS segment dropped`；
    - 不改变设备状态、不切 Speaking/Listening。
- 新的正常 `tts start` 到来前会清除残留的 `drop_tts_segment_`。

**修改后行为：**
- 该重复云端应答会整段丢弃（文字和语音都不播），不会再出现只播后半段的情况。
- 本地“在的”仍正常立即播放。
- 如果希望云端这句应答完整播放而不是丢弃，需要调整重复应答判定策略（当前实现选择去重，避免本地+云端两次应答）。

**涉及文件：**
- `main/application.h`
- `main/application.cc`

---

### 5. 识别文本去除本地唤醒应答前缀

**原问题：**
- 云端 ASR 可能把设备本地播放的“在的”和用户下一句识别成一条，
  例如将“拍照”识别成“在的拍照”或“在的，拍照”。
- 原 `StripLocalAckPrefix()` 只在“在的”后面有标点/空格时剥离；
  没有分隔符的“在的拍照”不会剥离，界面会显示“在的拍照”。

**修改内容：**
- `StripLocalAckPrefix()` 去掉“前缀后必须紧跟分隔符”的限制；
  在本地唤醒保护窗口内，即使没有标点分隔也剥离“我在呢/我在这儿/在的呢/在呢/在的”前缀。
- 例：`在的拍照` → `拍照`；`在的，帮我拍照` → `帮我拍照`；
  纯“在的”剥离后为空，仍按 ack-only 忽略。

**涉及文件：**
- `main/application.cc`

---

### 6. 生产环境与 4G HTTPS

- `sdkconfig` 配置为生产环境地址：
  - `CONFIG_OTA_URL="https://xiaohui.xueai.com.cn/xiaozhi/ota/"`
  - `CONFIG_USER_SERVICE_URL="https://xiaohui.xueai.com.cn"`
- 本次未修改 ML307 模组驱动/SSL 指令；生产 nginx 已添加 RSA 证书并设置
  `ssl_prefer_server_ciphers off;`，新板 4G 模组可按 TLS1.2 RSA 证书完成握手。
- 生产验证日志结果：
  - OTA HTTPS 返回 200，获取生产 MQTT 配置 `39.105.34.43:1884`；
  - 用户服务 HTTPS 返回 200；
  - `MQTT: Connected to endpoint 39.105.34.43:1884`；
  - 设备正常进入 idle。
- 注意：如果生产 nginx 重新开启 `ssl_prefer_server_ciphers on;` 或只保留 ECDSA 证书，
  新板 ML307 模组会再次出现 `SSL handshake failed (code=4)`。

---

### 7. 调试/验证与回退

- 已编译产物：
  - App：`xiaohui-suanfa-prod-v2314-loadcue-fastphoto4-prod.bin`
  - 全量 merged：`merged-v2314-loadcue-fastphoto4-prod.bin`
- 验证项目：
  - 开机 TF 卡探测一次，日志 `TF card probe failed` 位于启动网络就绪后；
  - 生产 OTA/用户服务/MQTT 正常；
  - 拍照流程：抓拍完成立即播放等待音乐；拍照结果回复音频到达后停音乐并以 720ms 缓冲起播；
  - 日志确认未再出现拍照回复的逐包 `Opus FIFO primed: 60 ms`，
    等待音乐后的长内容 `2000ms/4000ms` 缓冲不再触发。
- 可回退到更新前固件（保留在本地 firmware-92 目录）：
  - `xiaohui-suanfa-prod-v2314-loadcue-waitmusic-loop-prod.bin`
  - `xiaohui-suanfa-prod-v2314-loadcue-fastphoto3-prod.bin`
