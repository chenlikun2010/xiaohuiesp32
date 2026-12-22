## 2026-12-22 · v2.3.14 loadcue R3 · 延迟“在的”转写与应答 AEC 时序

本次更新基于 R2 提交 51033ef，只包含固件源码和本更新说明。版本号仍为 2.3.14，启动日志标识改为 [WAKEFIX] loadcue-r3 ack-echo cleanup, scheduled prompt AEC。

### 1. 修复延迟转写里的重复“在的”

**现象**

北京反馈仍会出现“在的”多出来的问题。日志显示本地唤醒应答只播放一次，但云端首条转写在本地应答之后延迟返回，例如：

    >> 在的，今天天气怎么样

R2 只在本地应答后的 5 秒保护窗口内剥离“在的”。4G 网络延迟较大时，首条转写会超过这个窗口，导致本地提示词混入用户指令。

**改动**

main/application.cc 在处理首条有效 STT 时，使用当前唤醒轮次 in_turn 作为 wake_echo::Command 的清理条件。当前唤醒轮次最长保留 20 秒，清理范围只限该轮首条有效转写。这样会去掉“在的，今天天气怎么样”里的“在的”，同时保留“我在北京看天气”这类真实位置句。工具回传和后续普通转写不受这条首条清理规则影响。

### 2. 按实际应答播放队列维持 AEC

**现象**

本地“在的”是多个 PCM 块。输出驱动可能在较短时间内接受多个块，但扬声器还没有播放完。R2 每个有声块只把回声保护延长 300 ms，最后一个写入块结束后，AEC 可能早于实际播放结束关闭。

**改动**

main/audio/processors/wake_ack.h 新增 SchedulePlaybackEnd 和 EchoWindowActive。应答 PCM 每次提交时按采样数和采样率累加播放截止时间，并在整段应答后再保留 300 ms 声学尾音。main/audio/audio_service.cc 将这个播放截止时间用于：

- AEC 的启停判断
- 唤醒后录音的回声过滤
- 多个排队应答块的连续时间计算

普通播报和无唤醒标记的本地提示音不会延长这条应答窗口。

### 3. 验证结果

- 使用 ESP-IDF v6.1.0 对 ESP32-S3 完整编译通过。
- 应用镜像大小为 5,057,552 字节，SHA-256 为 c55995923fefaeee493c6d2e317638e7e1ff101ad851066391992cb5df0708dc。
- 全量镜像大小为 16,312,839 字节，SHA-256 为 ec403f90fcedca6a024af3031706a08646df15159a96296a0200c73068414603。
- 分区表和语音模型保持原版本，模型 SHA-256 为 d4c9d15528e1e6046b23fce98f4f6258e922f9e4984732e5c961aca04781e0db。
- 上行状态、延迟首条 STT、提示音解码和 AEC 时序回归检查通过。
- COM40 实机全量写入后，esptool 报告整片传输校验通过，应用区身份复核通过。

本次修复解决的是“首条转写混入在的”和提示音回声保护过早结束。真实唤醒率、不同距离和不同音量下的重复应答次数仍需在北京现场继续统计。

### 4. 回退

源码回退点为 R2 提交 51033efb856ef378ce3e180451658c8b25abe9c9。R3 没有改变分区布局、4G 模组驱动、生产服务地址或语音模型。

# 更新说明

## 2026-12-21 · v2.3.14 loadcue R2 · 连续唤醒、指令开头与本地应答

适用小慧 ESP32-S3 16 MB 量产配置。上次交付基线为 `981d2fe`（fastphoto4）。本次保留版本号 `2.3.14`，可通过启动日志中的 `[WAKEFIX] loadcue-r2` 区分。拍照等待音乐、4G 模组驱动、生产服务地址、分区布局、唤醒模型和识别阈值均沿用上一版。

### 1. 同一次唤醒只处理一次，聆听时还能再次唤醒

**现象**　外部语音芯片的 GPIO9 脉冲和本地 MultiNet 可能先后报告同一声“小慧小慧”。本地识别器命中后会暂停，设备已处于聆听状态时，再次唤醒不会触发一次完整的状态切换，后面的呼叫可能没有应答。

**改动**　两个入口分别记录检测时刻，统一交给 `AcceptWakeSource`。相隔不足 1,500 ms 的重复触发沿用同一轮，按检测时刻判断，避免主循环调度延迟改变去重结果。每次接受唤醒时生成新的 `epoch`，本地“在的”只允许当前轮播放一次。聆听中重新唤醒会停止旧播放、重启对话并重新启用命令词识别。忽略重复命中时也会按当前状态恢复本地识别器。

**验证**　模拟 GPIO9 和本地检测交替唤醒 100 轮，每轮加入重复触发。另模拟聆听中再次唤醒 100 轮，检查唤醒轮次、旧音频隔离和新指令顺序。实机复测时，区分同一声产生的双触发与间隔超过 1.5 秒的独立呼叫。

**文件**　`main/application.cc`、`main/application.h`、`main/boards/xiaohuiwulala/xiaohuiwulala.cc`。

### 2. 保留唤醒后紧接着说的第一个字

**现象**　唤醒回调、主循环、音频通道连接和编码任务运行在不同时间。处理事件时整段清空录音，可能一起丢掉已经说出的指令开头。播放结束后补送旧录音，又可能把喇叭声带进新一轮。

**改动**　以检测时刻为分界，对跨界 PCM 块按 16 kHz 采样位置裁剪。连接期间保留最近最多 1,500 ms 的音频，按每帧 960 个采样点重新组帧，首帧不足时在前端补零。切换时已在读取的最后一块待机音频优先于实时帧进入编码队列。正常播报结束回到聆听时，不再回填之前的 4 秒播放重叠录音。

**验证**　覆盖 512 点输入与 960 点编码帧的拼接、跨块裁剪、首帧补零、通道连接重试，以及正常播报结束后不重发旧音频。实机可连说“小慧小慧，播放天气预报”，核对云端返回的句首和后续动作。

**文件**　`main/audio/uplink_pre_roll.h`、`main/audio/audio_service.cc`、`main/audio/audio_service.h`。

### 3. 先发聆听控制，再按轮次发送语音

**现象**　控制消息和音频分别由不同任务发送，旧轮次正在编码或发送的帧可能与下一轮交叉。原先的 `SendStartListening` 没有向调用方返回发布结果，控制发送失败时仍可能继续发送语音。

**改动**

- 使用 `UplinkTurn` 管理关闭、启动中、可发送三个状态。启动期间允许缓存，只有当前轮的 `listen/start` 在本地发布成功后才放行音频。发布失败时清理该轮待发数据并报告错误。该返回值只表示本地发送结果，无法证明云端已收到或识别。
- 聆听中复唤醒时，先等正在写入的音频退出，再依次发中断和新一轮开始消息。控制任务、编码完成和实际发送前都核对轮次，避免迟到的任务放行错误的语音。新轮次重置 Opus 编码器状态。
- 发送线程与备用主循环共用 `DrainUplink`。发送失败只清理对应轮次的积压数据。音频通道关闭时结束上行，聆听期间恢复连接时重新发起开始消息。轮次标记只在设备内使用，云端消息格式保持不变。

**验证**　模拟控制发布失败、旧控制回调迟到、编码中途取消、写入阻塞时再次唤醒、发送失败后恢复，以及启动积压时的队列上限。观察 `[WAKEFIX] listen turn`、`listen control` 和 `tx turn` 的轮次与先后关系。

**文件**　`main/audio/uplink_turn.h`、`main/application.*`、`main/audio/audio_service.*`、`main/protocols/protocol.*`、`main/protocols/mqtt_protocol.*`。

### 4. 给本地识别留出时间，减少第二次唤醒词进入云端

**现象**　设备已经在聆听时，用户再次喊“小慧小慧”。如果语音立即上传，本地识别器命中前，唤醒词可能已经被上一轮当作指令。

**改动**　自动聆听和实时模式在发送前暂存队尾最多 24 个 Opus 包，每包 60 ms，保护窗口最长 1,440 ms。再次命中时可丢弃尚未发送的旧轮次片段。检测到至少 3 个语音包后又连续出现 2 个非语音包，短时间将保留量收缩到 5 包（300 ms），让短指令提前发出。手动停止模式不启用这一窗口。发送队列容量由 40 包增加至 64 包，为暂存音频保留空间。

**时延取舍**　轻声未触发语音活动检测（VAD）时，音频仍随滚动窗口按顺序发送，可能增加约 1.44 秒的排队时间。该数值只描述保护窗口，网络等待和云端处理时间另计。已经发出的音频无法撤回。

**验证**　模拟 1,000 个未触发 VAD 的连续音频包，补入后续帧让队尾释放，核对前 1,000 包的完整性和顺序。另测短指令提前放行及下一次唤醒前恢复保护。实机需分别记录轻声、普通音量和播报打断后的首包耗时。

**文件**　`main/audio/wake_lookahead.h`、`main/audio/audio_service.*`。

### 5. “在的”播放期间保留近端说话声

**现象**　提示音入队到实际出声有延迟。按固定时间屏蔽麦克风容易吞掉用户抢着说的内容，直接上传又可能混入扬声器的“在的”。

**改动**　应答音携带唤醒轮次标记，经过播放缓存和解码，直到写出实际有声的 PCM 才延长回声消除（AEC）窗口，每个有声块续期 300 ms。仅在有参考输入时启用，音频输入任务在送入 AFE 前切换 AEC，并保留已建立的 VAD 状态。音量超过 30 时按当前档位衰减本地应答音，媒体音量、麦克风增益和其他提示音保持原设置。移除按固定时间丢弃实时上行的逻辑。

**验证**　用项目内的定点 Opus 解码器解码 `zaide.ogg`，共 21 帧，峰值超过 64 的是第 4 至 11 帧。测试覆盖音量 0 至 100 的处理函数、静音尾部、应答标记传递和云端播报接续。实机可结合 `ack submitted`、`prompt blocks` 的麦克风与参考峰值、`AEC=` 日志检查。音量遍历属于软件测试，尚未逐档测量真实扬声器回声。

**文件**　`main/audio/processors/wake_ack.h`、`main/audio/audio_processor.h`、`main/audio/processors/afe_audio_processor.*`、`main/audio/audio_service.*`。

### 6. 处理首条转写里的唤醒词和应答前缀

**现象**　云端可能返回“小慧小，放一下今天的天气预报”“小惠小惠，在的，拍照”等文本。直接去掉所有“我在”还会破坏“我在北京看天气”这类真实句子。

**改动**　识别只含唤醒词的回传。当前轮首次有效转写在唤醒后 20 秒内可清理明确的唤醒前缀，单独的应答前缀只在较短的 5 秒应答保护期内处理。保留位置句和普通人名，跳过以 `%` 开头的工具回传，避免它提前用掉本轮的首句处理机会。收到有效用户文本后及时解除重复应答保护。此处处理设备收到的转写文本，云端识别模型保持不变。

**验证**　回归用例覆盖同音字、中文标点、重复或截短唤醒词、应答与命令连写，以及“我在北京看天气”“小慧小朋友在家吗”等应保留的句子。

**文件**　`main/wake_echo.h`、`main/application.cc`、`main/application.h`。

### 7. 验证记录和复测步骤

**构建与样机核对**

- 通过 ESP-IDF v6.1.0（ESP32-S3）完整构建。应用大小为 5,057,456 字节，6 MiB 应用分区余量 1,234,000 字节。使用原有 `sdkconfig`、`dependencies.lock` 和开发环境中的语言生成工具，启用 IDF 组件管理器。构建日志仍有原有代码及第三方组件的弃用接口、未使用变量告警。
- 有效启动槽为 `ota_0`，偏移 `0x100000`。实机只读校验了引导区、分区表、应用全长和语音模型有效长度，均与原 R2 全量包匹配。设备配置、OTA 状态等运行数据不属于镜像比对范围。
- 比较原 R2 和独立构建结果，代码段、只读数据、分区表和语音模型一致。应用镜像的差异仅在编译时间、ELF 标识和镜像尾部校验，引导镜像的差异仅在编译时间和尾部校验。
- 本次只更新固件源码和本文档。与基线相同，`main/CMakeLists.txt` 依赖开发环境的 `scripts/gen_lang.py`。从 GitHub 新检出时需沿用该工具，再运行 `idf.py build`。生成的简体中文头文件已与原构建逐字节比对。

| 样机原构建 | SHA-256 |
| --- | --- |
| 应用镜像 | `e71af0d363f266d5e7a797a8fb008ecb79a9584722a560eb517aa2707dff2b6f` |
| 应用 ELF | `245a3bb944c0933fe9e9b99d69ddac1df995ac912a1d0b9366e8909f1e92a6f7` |
| 全量镜像 | `c579b2406630ef211cf2242086183411427b7ce17900f7824175ccf256217219` |

**回归和实机验收**

本地 15 组模拟传输及状态测试、3 组提示音和调用顺序检查均通过。前者使用工程内实际队列与控制逻辑，启用 AddressSanitizer 和 UndefinedBehaviorSanitizer。以下实机听感和云端指标仍需按相同网络、距离和音量对比，模拟用例通过次数不能用于计算真实唤醒率。

| 场景 | 操作 | 检查点 |
| --- | --- | --- |
| 待机和连续呼叫 | 从待机喊“小慧小慧”，进入聆听后间隔 2 秒再喊 | 每个已接收的独立唤醒应有一个新 `epoch` 和一次“在的”。同次双触发不重复应答 |
| 唤醒后立即说话 | 连说“小慧小慧，播放天气预报”，再试“我在北京看天气” | 转写保留首字及位置句，提示音不重复显示 |
| 播报打断 | 在新闻或音乐播放中用相同距离、不同档位发出唤醒词和指令 | 核对旧播报停止、新一轮首帧及实际动作，记录首次打断成功率 |
| 弱声和重连 | 对比正常音量、轻声、背景噪声和连接恢复后的指令 | 对齐 `listen control`、`tx turn` 和云端转写时间，分别记录排队和网络耗时 |

### 8. 回退与复核

1. **源码回退**　基线为 `981d2fe114eccb4cc24adba577d261944b91c9d1`（fastphoto4）。在独立目录检出该版本，沿用原有构建环境和语言生成工具。如果主分支后续已有其他交付，可在新分支中仅对本次 R2 功能提交创建反向提交，检查差异后再合入，保留公共分支历史。
2. **设备回退**　先保留当前设备配置和可恢复镜像，核对芯片、分区表与目标应用槽。按已有应用升级流程使用验证过的 fastphoto4 应用，保留 NVS 和校准数据。
3. **复核**　两版均显示 `2.3.14`。原交付包的应用 ELF 标识前八位为 `34a6a7a3`，样机原 R2 为 `245a3bb9`。重新编译时以对应构建记录为准。确认启动槽、应用标识、唤醒应答、联网、播放和拍照均符合目标版本。

---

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
