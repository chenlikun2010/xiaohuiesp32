#include "mqtt_protocol.h"
#include "board.h"
#include "application.h"
#include "settings.h"

#include <esp_log.h>
#include <cstring>
#include <cstdlib>
#include <arpa/inet.h>
#include "assets/lang_config.h"
#include "system_info.h"

#define TAG "MQTT"

namespace {
constexpr uint8_t kUdpPacketTypeAudio = 1;
constexpr uint8_t kUdpPacketTypeProbe = 2;
constexpr size_t kNativeUdpHeaderSize = 16;
constexpr size_t kNativeUdpMaxPacketSize = 1500;

inline bool UseNativeUdpHeader(int protocol_version, uint32_t session_id_hash) {
    return protocol_version >= 2 && session_id_hash != 0;
}

inline int ParsePort(const std::string& value, int default_port) {
    if (value.empty()) {
        return default_port;
    }
    int port = std::atoi(value.c_str());
    return port > 0 && port <= 65535 ? port : default_port;
}

inline void AppendUint16BE(std::string& out, uint16_t value) {
    out.push_back(static_cast<char>((value >> 8) & 0xFF));
    out.push_back(static_cast<char>(value & 0xFF));
}

inline void AppendUint32BE(std::string& out, uint32_t value) {
    out.push_back(static_cast<char>((value >> 24) & 0xFF));
    out.push_back(static_cast<char>((value >> 16) & 0xFF));
    out.push_back(static_cast<char>((value >> 8) & 0xFF));
    out.push_back(static_cast<char>(value & 0xFF));
}

inline uint16_t ReadUint16BE(const char* data) {
    const auto* bytes = reinterpret_cast<const uint8_t*>(data);
    return (static_cast<uint16_t>(bytes[0]) << 8) | static_cast<uint16_t>(bytes[1]);
}

inline uint32_t ReadUint32BE(const char* data) {
    const auto* bytes = reinterpret_cast<const uint8_t*>(data);
    return (static_cast<uint32_t>(bytes[0]) << 24) |
           (static_cast<uint32_t>(bytes[1]) << 16) |
           (static_cast<uint32_t>(bytes[2]) << 8) |
           static_cast<uint32_t>(bytes[3]);
}
}  // namespace

MqttProtocol::MqttProtocol() {
    event_group_handle_ = xEventGroupCreate();

    // Initialize reconnect timer
    esp_timer_create_args_t reconnect_timer_args = {
        .callback = [](void* arg) {
            MqttProtocol* protocol = (MqttProtocol*)arg;
            auto& app = Application::GetInstance();
            auto state = app.GetDeviceState();
            // Idle 或 Connecting（等待服务器 hello 卡住时）都允许自动重连，
            // 避免网络恢复后设备一直停在 Connecting 无法恢复。
            if (state == kDeviceStateIdle || state == kDeviceStateConnecting) {
                ESP_LOGI(TAG, "Reconnecting to MQTT server");
                auto alive = protocol->alive_;  // Capture alive flag
                app.Schedule([protocol, alive]() {
                    if (*alive) {
                        protocol->StartMqttClient(false);
                    }
                });
            }
        },
        .arg = this,
    };
    esp_timer_create(&reconnect_timer_args, &reconnect_timer_);
}

MqttProtocol::~MqttProtocol() {
    ESP_LOGI(TAG, "MqttProtocol deinit");
    
    // Mark as dead first to prevent any pending scheduled tasks from executing
    *alive_ = false;

    if (aes_key_ != 0) {
        psa_destroy_key(aes_key_);
        aes_key_ = 0;
    }
    
    if (reconnect_timer_ != nullptr) {
        esp_timer_stop(reconnect_timer_);
        esp_timer_delete(reconnect_timer_);
    }

    udp_.reset();
    mqtt_.reset();
    
    if (event_group_handle_ != nullptr) {
        vEventGroupDelete(event_group_handle_);
    }
}

bool MqttProtocol::Start() {
    return StartMqttClient(false);
}

void MqttProtocol::ReleaseTransport() {
    if (reconnect_timer_ != nullptr) {
        esp_timer_stop(reconnect_timer_);
    }
    if (IsAudioChannelOpened()) {
        CloseAudioChannel(false);
    }
    {
        std::lock_guard<std::mutex> lock(channel_mutex_);
        udp_.reset();
    }
    // ML307 的 MQTT 跑在模组里，析构不会断开，不发 DISC 模组会继续保活、推消息。
    if (mqtt_ != nullptr && mqtt_->IsConnected()) {
        mqtt_->Disconnect();
    }
    mqtt_.reset();
    // 断开回调可能抢在 reset 之前到达，又排了一次重连。
    if (reconnect_timer_ != nullptr) {
        esp_timer_stop(reconnect_timer_);
    }
}

bool MqttProtocol::StartMqttClient(bool report_error) {
    if (mqtt_ != nullptr) {
        ESP_LOGW(TAG, "Mqtt client already started");
        mqtt_.reset();
    }

    Settings settings("mqtt", false);
    auto endpoint = settings.GetString("endpoint");

    auto client_id = settings.GetString("client_id");
    auto username = settings.GetString("username");
    auto password = settings.GetString("password");
    int keepalive_interval = settings.GetInt("keepalive", 240);
    bool native_config = settings.GetBool("native", false);
    auto mqtt_port = settings.GetString("mqtt_port");
    publish_topic_ = settings.GetString("publish_topic");
    subscribe_topic_= settings.GetString("subscribe_topic");
    if (endpoint.empty()) {
        ESP_LOGW(TAG, "MQTT endpoint is not specified");
        if (report_error) {
            SetError(Lang::Strings::SERVER_NOT_FOUND);
        }
        return false;
    }

    auto network = Board::GetInstance().GetNetwork();
    mqtt_ = network->CreateMqtt(0);
    if (mqtt_ == nullptr) {
        // 4G 模式但 ML307 尚未就绪：不要创建 WiFi MQTT，否则会在 WiFi 栈
        // 关闭时用 lwIP 重连并触发 tcpip_send_msg_wait_sem assert。
        ESP_LOGE(TAG, "No MQTT transport available (4G modem not ready?), retry later");
        if (report_error) {
            SetError(Lang::Strings::SERVER_NOT_FOUND);
        }
        if (reconnect_timer_ != nullptr) {
            esp_timer_stop(reconnect_timer_);
            esp_timer_start_once(reconnect_timer_, MQTT_RECONNECT_INTERVAL_MS * 1000);
        }
        return false;
    }
    mqtt_->SetKeepAlive(keepalive_interval);

    mqtt_->OnDisconnected([this]() {
        if (on_disconnected_ != nullptr) {
            on_disconnected_();
        }
        ESP_LOGI(TAG, "MQTT disconnected, schedule reconnect in %d seconds", MQTT_RECONNECT_INTERVAL_MS / 1000);
        esp_timer_start_once(reconnect_timer_, MQTT_RECONNECT_INTERVAL_MS * 1000);
    });

    mqtt_->OnConnected([this]() {
        if (on_connected_ != nullptr) {
            on_connected_();
        }
        esp_timer_stop(reconnect_timer_);
    });

    mqtt_->OnMessage([this](const std::string& topic, const std::string& payload) {
        cJSON* root = cJSON_Parse(payload.c_str());
        //ESP_LOGE(TAG, "Failed to parse json message %s", payload.c_str());
        if (root == nullptr) {
            ESP_LOGE(TAG, "Failed to parse json message %s", payload.c_str());
            return;
        }
        cJSON* type = cJSON_GetObjectItem(root, "type");
        if (!cJSON_IsString(type)) {
            ESP_LOGE(TAG, "Message type is invalid");
            cJSON_Delete(root);
            return;
        }

        if (strcmp(type->valuestring, "hello") == 0) {
            ParseServerHello(root);
        } else if (strcmp(type->valuestring, "goodbye") == 0) {
            auto session_id = cJSON_GetObjectItem(root, "session_id");
            ESP_LOGI(TAG, "Received goodbye message, session_id: %s", session_id ? session_id->valuestring : "null");
            if (session_id == nullptr || session_id_ == session_id->valuestring) {
                auto alive = alive_;  // Capture alive flag
                Application::GetInstance().Schedule([this, alive]() {
                    if (*alive) {
                        // Server initiated goodbye, don't send goodbye back to avoid ping-pong
                        CloseAudioChannel(false);
                    }
                });
            }
        } else if (on_incoming_json_ != nullptr) {
            on_incoming_json_(root);
        }
        cJSON_Delete(root);
        last_incoming_time_ = std::chrono::steady_clock::now();
    });

    ESP_LOGI(TAG, "Connecting to endpoint %s, native=%d", endpoint.c_str(), native_config ? 1 : 0);
    std::string broker_address;
    int broker_port = settings.GetInt("port", 1883);
    size_t pos = endpoint.find(':');
    if (pos != std::string::npos) {
        broker_address = endpoint.substr(0, pos);
        broker_port = ParsePort(endpoint.substr(pos + 1), broker_port);
    } else {
        broker_address = endpoint;
        broker_port = ParsePort(mqtt_port, broker_port);
    }
    if (!mqtt_->Connect(broker_address, broker_port, client_id, username, password)) {
        // esp-ml307 的 Mqtt 无 GetLastError 接口
        ESP_LOGE(TAG, "Failed to connect to endpoint");
        SetError(Lang::Strings::SERVER_NOT_CONNECTED);
        return false;
    }
    mqtt_->Subscribe(subscribe_topic_.c_str(), 0);
    ESP_LOGI(TAG, "Connected to endpoint");
    return true;
}

bool MqttProtocol::SendText(const std::string& text) {

    if (publish_topic_.empty()) {
        return false;
    }
    // 待机时会主动断开 MQTT，醒来后第一条消息负责重连。
    if (mqtt_ == nullptr || !mqtt_->IsConnected()) {
        if (!StartMqttClient(false)) {
            return false;
        }
    }

    std::string device_id = SystemInfo::GetMacAddress();
    std::string payload;
    if (text.back() == '}') {
        payload = text.substr(0, text.size() - 1) + 
                 ",\"device_id\":\"" + device_id + "\"}";
    } else{
        payload = text;
    }


    if (!mqtt_->Publish(publish_topic_, payload)) {
        ESP_LOGE(TAG, "Failed to publish message");
        if (on_network_error_ != nullptr) {
            on_network_error_(Lang::Strings::SERVER_ERROR);
        }
        return false;
    }

        ESP_LOGI(TAG, "申请消息通道 topic %s  payload %s",publish_topic_.c_str(),payload.c_str());

    return true;
  
}

bool MqttProtocol::SendAudio(std::unique_ptr<AudioStreamPacket> packet) {
    std::lock_guard<std::mutex> lock(channel_mutex_);
    if (udp_ == nullptr) {
        return false;
    }
    if (packet == nullptr || packet->payload.empty()) {
        return true;
    }

    udp_send_buf_.clear();
    if (UseNativeUdpHeader(udp_protocol_version_, udp_session_id_hash_)) {
        if (packet->payload.size() > UINT16_MAX) {
            ESP_LOGW(TAG, "UDP audio payload too large: %u", (unsigned)packet->payload.size());
            return true;
        }
        if (packet->payload.size() + kNativeUdpHeaderSize > kNativeUdpMaxPacketSize) {
            ESP_LOGW(TAG, "UDP audio packet exceeds MTU guard: payload=%u", (unsigned)packet->payload.size());
            return true;
        }
        uint32_t timestamp = packet->timestamp;
        if (timestamp == 0) {
            timestamp = static_cast<uint32_t>((esp_timer_get_time() / 1000) & 0xFFFFFFFF);
        }
        const uint32_t sequence = ++local_sequence_;

        if (udp_send_buf_.capacity() < kNativeUdpMaxPacketSize) {
            udp_send_buf_.reserve(kNativeUdpMaxPacketSize);
        }
        udp_send_buf_.push_back(static_cast<char>(kUdpPacketTypeAudio));
        udp_send_buf_.push_back(static_cast<char>(0));
        AppendUint16BE(udp_send_buf_, static_cast<uint16_t>(packet->payload.size()));
        AppendUint32BE(udp_send_buf_, udp_session_id_hash_);
        AppendUint32BE(udp_send_buf_, timestamp);
        AppendUint32BE(udp_send_buf_, sequence);
        udp_send_buf_.append(reinterpret_cast<const char*>(packet->payload.data()),
                             packet->payload.size());
    } else {
        // 阶段一协议：AES-128-CTR 加密。
        // 包 = 16 字节 nonce（内嵌 type/len/timestamp/sequence）+ AES-CTR(payload)。
        // 服务器 hello 下发 encryption/key/nonce 时走此路径。
        if (aes_key_ == 0 || aes_nonce_.size() != kNativeUdpHeaderSize) {
            ESP_LOGW(TAG, "AES key not ready, drop audio frame");
            return false;
        }
        std::string nonce(aes_nonce_);
        nonce[0] = static_cast<char>(kUdpPacketTypeAudio);
        nonce[1] = 0;
        *(uint16_t*)&nonce[2] = htons(static_cast<uint16_t>(packet->payload.size()));
        *(uint32_t*)&nonce[8] = htonl(packet->timestamp);
        *(uint32_t*)&nonce[12] = htonl(++local_sequence_);

        if (udp_send_buf_.capacity() < kNativeUdpMaxPacketSize) {
            udp_send_buf_.reserve(kNativeUdpMaxPacketSize);
        }
        udp_send_buf_.resize(kNativeUdpHeaderSize + packet->payload.size());
        memcpy(&udp_send_buf_[0], nonce.data(), kNativeUdpHeaderSize);
        if (!CryptCtr(reinterpret_cast<const uint8_t*>(nonce.data()),
                      reinterpret_cast<const uint8_t*>(packet->payload.data()),
                      packet->payload.size(),
                      reinterpret_cast<uint8_t*>(&udp_send_buf_[kNativeUdpHeaderSize]))) {
            ESP_LOGE(TAG, "Failed to encrypt audio data");
            return false;
        }
    }

    int sent = udp_->Send(udp_send_buf_);
    if (sent <= 0) {
        // UDP 层已经短暂重试。这里返回 false，让主循环停止本次排空，
        // 等下一次录音事件再继续，避免 ENOMEM 时把整轮语音快速丢光。
        return false;
    }
    return true;
}


bool MqttProtocol::SendStartListening(ListeningMode mode) {
    {
        std::lock_guard<std::mutex> lock(channel_mutex_);
        local_sequence_ = 0;
        remote_sequence_ = 0;
        has_downlink_sequence_ = false;
    }
    return Protocol::SendStartListening(mode);
}

void MqttProtocol::CloseAudioChannel(bool send_goodbye) {
    {
        std::lock_guard<std::mutex> lock(channel_mutex_);
        udp_.reset();
    }

    ESP_LOGI(TAG, "Closing audio channel, send_goodbye: %d", send_goodbye);

    // Only send goodbye when client initiates the close
    // Don't send if server already sent goodbye (to avoid ping-pong)
    if (send_goodbye) {
        std::string message = "{";
        message += "\"session_id\":\"" + session_id_ + "\",";
        message += "\"type\":\"goodbye\"";
        message += "}";
        SendText(message);
    }

    if (on_audio_channel_closed_ != nullptr) {
        on_audio_channel_closed_();
    }
}

bool MqttProtocol::OpenAudioChannel() {
    // 4G 下开通道每一步都要走 AT，慢在哪一步只能靠计时看出来。
    const int64_t open_start_us = esp_timer_get_time();
    auto elapsed_ms = [open_start_us]() {
        return static_cast<int>((esp_timer_get_time() - open_start_us) / 1000);
    };

    if (mqtt_ == nullptr || !mqtt_->IsConnected()) {
    ESP_LOGI(TAG, "MQTT is not connected, try to connect now");
    if (!StartMqttClient(true)) {
        return false;
    }
    ESP_LOGI(TAG, "OpenAudioChannel: MQTT reconnected at %d ms", elapsed_ms());
    }

    error_occurred_ = false;
    session_id_ = "";
    xEventGroupClearBits(event_group_handle_, MQTT_PROTOCOL_SERVER_HELLO_EVENT);

    auto message = GetHelloMessage();
    if (!SendText(message)) {
        return false;
    }
    ESP_LOGI(TAG, "OpenAudioChannel: hello published at %d ms", elapsed_ms());

    // 等待服务器响应（网络差时缩短等待，尽快反馈，避免主线程长时间卡死）
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, MQTT_PROTOCOL_SERVER_HELLO_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(3000));
    if (!(bits & MQTT_PROTOCOL_SERVER_HELLO_EVENT)) {
        ESP_LOGE(TAG, "Failed to receive server hello after %d ms", elapsed_ms());
        SetError(Lang::Strings::SERVER_TIMEOUT);
        return false;
    }
    ESP_LOGI(TAG, "OpenAudioChannel: server hello at %d ms", elapsed_ms());

    std::lock_guard<std::mutex> lock(channel_mutex_);
    auto network = Board::GetInstance().GetNetwork();
    udp_ = network->CreateUdp(2);
    
    udp_->OnMessage([this](const std::string& data) {
        // 数据包大小校验
        if (data.size() < kNativeUdpHeaderSize) {
            return;
        }

        uint32_t timestamp = 0;
        uint32_t sequence = 0;
        uint32_t sample_rate = server_sample_rate_;
        uint32_t frame_duration = server_frame_duration_;
        size_t payload_offset = kNativeUdpHeaderSize;
        if (UseNativeUdpHeader(udp_protocol_version_, udp_session_id_hash_)) {
            uint8_t packet_type = static_cast<uint8_t>(data[0]);
            uint16_t payload_len = ReadUint16BE(data.data() + 2);
            uint32_t session_id_hash = ReadUint32BE(data.data() + 4);
            timestamp = ReadUint32BE(data.data() + 8);
            sequence = ReadUint32BE(data.data() + 12);

            if (packet_type != kUdpPacketTypeAudio) {
                ESP_LOGW(TAG, "Drop UDP packet with unsupported type: %u", packet_type);
                return;
            }
            if (session_id_hash != udp_session_id_hash_) {
                ESP_LOGW(TAG, "Drop UDP packet with mismatched session hash: %lu", (unsigned long)session_id_hash);
                return;
            }
            if (payload_len != data.size() - kNativeUdpHeaderSize) {
                ESP_LOGW(TAG, "Drop UDP packet with payload length mismatch: header=%u actual=%u",
                         payload_len, (unsigned)(data.size() - kNativeUdpHeaderSize));
                return;
            }
            if (has_downlink_sequence_ && sequence <= remote_sequence_) {
                ESP_LOGW(TAG, "Drop duplicate/outdated UDP packet: sequence=%lu last=%lu",
                         (unsigned long)sequence, (unsigned long)remote_sequence_);
                return;
            }
            if (has_downlink_sequence_ && sequence > remote_sequence_ + 1) {
                // 服务器下行序号偶尔跳变（非音频控制包或 WiFi 丢帧），
                // 60ms/帧丢 1-2 帧人耳不可感知，仅记录不丢包。
                ESP_LOGD(TAG, "UDP downlink sequence gap: last=%lu current=%lu",
                         (unsigned long)remote_sequence_, (unsigned long)sequence);
            }
        } else {
            // 阶段一协议：前 16 字节是 nonce（内嵌 type/flags/len/ssrc/timestamp/sequence），
            // 后续为 AES-128-CTR 密文。先取 timestamp/sequence 用于乱序检测。
            if (aes_key_ == 0) {
                ESP_LOGW(TAG, "AES key not ready, drop downlink packet");
                return;
            }
            timestamp = ReadUint32BE(data.data() + 8);
            sequence = ReadUint32BE(data.data() + 12);
        }
        
        // 创建数据包
        auto packet = std::make_unique<AudioStreamPacket>();
        packet->sample_rate = sample_rate;
        packet->frame_duration = frame_duration;
        packet->timestamp = timestamp;
        if (UseNativeUdpHeader(udp_protocol_version_, udp_session_id_hash_)) {
            // 提取payload（跳过16字节包头）
            packet->payload.assign(data.begin() + payload_offset, data.end());
        } else {
            // AES-128-CTR 解密下行音频
            if (data.size() <= kNativeUdpHeaderSize) {
                return;
            }
            const size_t payload_size = data.size() - kNativeUdpHeaderSize;
            packet->payload.resize(payload_size);
            if (!CryptCtr(reinterpret_cast<const uint8_t*>(data.data()),
                          reinterpret_cast<const uint8_t*>(data.data() + kNativeUdpHeaderSize),
                          payload_size,
                          reinterpret_cast<uint8_t*>(packet->payload.data()))) {
                ESP_LOGE(TAG, "Failed to decrypt audio data");
                return;
            }
        }
        
        // 空payload检查
        if (packet->payload.empty()) {
            return;
        }
        
        // 调用回调
        if (on_incoming_audio_ != nullptr) {
            on_incoming_audio_(std::move(packet));
        }
        
        // 更新状态
        remote_sequence_ = sequence;
        has_downlink_sequence_ = true;
        last_incoming_time_ = std::chrono::steady_clock::now();
    });


    udp_->Connect(udp_server_, udp_port_);
    udp_send_buf_.clear();
    udp_send_buf_.reserve(kNativeUdpMaxPacketSize);

    // Native downlink needs the device's UDP endpoint before any microphone
    // audio exists (for example, a proactive medication reminder).
    if (UseNativeUdpHeader(udp_protocol_version_, udp_session_id_hash_)) {
        udp_send_buf_.push_back(static_cast<char>(kUdpPacketTypeProbe));
        udp_send_buf_.push_back(static_cast<char>(0));
        AppendUint16BE(udp_send_buf_, 0);
        AppendUint32BE(udp_send_buf_, udp_session_id_hash_);
        AppendUint32BE(
            udp_send_buf_,
            static_cast<uint32_t>((esp_timer_get_time() / 1000) & 0xFFFFFFFF));
        AppendUint32BE(udp_send_buf_, 0);
        int sent = udp_->Send(udp_send_buf_);
        if (sent <= 0) {
            ESP_LOGW(TAG, "Failed to send native UDP registration probe");
        } else {
            ESP_LOGI(TAG, "Native UDP registration probe sent");
        }
        udp_send_buf_.clear();
    }

    ESP_LOGI(TAG, "OpenAudioChannel: udp ready at %d ms", elapsed_ms());
    if (on_audio_channel_opened_ != nullptr) {
        on_audio_channel_opened_();
    }
    return true;
}

std::string MqttProtocol::GetHelloMessage() {
    // 发送 hello 消息申请 UDP 通道
    cJSON* root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "type", "hello");
    cJSON_AddNumberToObject(root, "version", 3);
    cJSON_AddStringToObject(root, "transport", "udp");
    // device_id 由 SendText() 统一追加，避免重复字段
    cJSON* features = cJSON_CreateObject();
#if CONFIG_USE_SERVER_AEC
    cJSON_AddBoolToObject(features, "aec", true);
#endif
    cJSON_AddBoolToObject(features, "mcp", true);
#if CONFIG_BOARD_TYPE_XIAOHUI_DEV
    cJSON_AddBoolToObject(features, "local_reply_cue", true);
#endif
    cJSON_AddItemToObject(root, "features", features);
    cJSON* audio_params = cJSON_CreateObject();
    cJSON_AddStringToObject(audio_params, "format", "opus");
    cJSON_AddNumberToObject(audio_params, "sample_rate", 16000);
    cJSON_AddNumberToObject(audio_params, "channels", 1);
    cJSON_AddNumberToObject(audio_params, "frame_duration", OPUS_FRAME_DURATION_MS);
    cJSON_AddItemToObject(root, "audio_params", audio_params);
    const std::string location_json = Board::GetInstance().GetLocationJson();
    if (!location_json.empty()) {
        cJSON* location = cJSON_Parse(location_json.c_str());
        if (cJSON_IsObject(location)) {
            cJSON_AddItemToObject(root, "location", location);
        } else {
            cJSON_Delete(location);
            ESP_LOGW(TAG, "Ignore invalid cached location JSON");
        }
    }
    auto json_str = cJSON_PrintUnformatted(root);
    std::string message(json_str);
    cJSON_free(json_str);
    cJSON_Delete(root);
    return message;
}

void MqttProtocol::ParseServerHello(const cJSON* root) {
    auto transport = cJSON_GetObjectItem(root, "transport");
    if (!cJSON_IsString(transport) || strcmp(transport->valuestring, "udp") != 0) {
        ESP_LOGE(TAG, "Unsupported transport");
        return;
    }

    auto session_id = cJSON_GetObjectItem(root, "session_id");
    if (cJSON_IsString(session_id)) {
        session_id_ = session_id->valuestring;
        ESP_LOGI(TAG, "Session ID: %s", session_id_.c_str());
    }

    // Get sample rate from hello message
    auto audio_params = cJSON_GetObjectItem(root, "audio_params");
    if (cJSON_IsObject(audio_params)) {
        auto sample_rate = cJSON_GetObjectItem(audio_params, "sample_rate");
        if (cJSON_IsNumber(sample_rate)) {
            server_sample_rate_ = sample_rate->valueint;
        }
        auto frame_duration = cJSON_GetObjectItem(audio_params, "frame_duration");
        if (cJSON_IsNumber(frame_duration)) {
            server_frame_duration_ = frame_duration->valueint;
        }
    }

    auto udp = cJSON_GetObjectItem(root, "udp");
    if (!cJSON_IsObject(udp)) {
        ESP_LOGE(TAG, "UDP is not specified");
        return;
    }
    auto server = cJSON_GetObjectItem(udp, "server");
    auto port = cJSON_GetObjectItem(udp, "port");
    if (!cJSON_IsString(server) || !cJSON_IsNumber(port)) {
        ESP_LOGE(TAG, "UDP server/port invalid");
        return;
    }
    udp_server_ = server->valuestring;
    udp_port_ = port->valueint;

    udp_protocol_version_ = 1;
    auto protocol_version = cJSON_GetObjectItem(udp, "protocol_version");
    if (cJSON_IsNumber(protocol_version)) {
        udp_protocol_version_ = protocol_version->valueint;
    }

    udp_session_id_hash_ = 0;
    auto session_id_hash = cJSON_GetObjectItem(udp, "session_id_hash");
    if (cJSON_IsNumber(session_id_hash)) {
        udp_session_id_hash_ = static_cast<uint32_t>(session_id_hash->valuedouble);
    }

    auto encryption = cJSON_GetObjectItem(udp, "encryption");
    ESP_LOGI(TAG, "UDP server: %s, port: %d, encryption: %s, protocol_version: %d, session_hash: %lu, native_header: %d",
             udp_server_.c_str(), udp_port_,
             cJSON_IsString(encryption) ? encryption->valuestring : "none",
             udp_protocol_version_, (unsigned long)udp_session_id_hash_,
             UseNativeUdpHeader(udp_protocol_version_, udp_session_id_hash_) ? 1 : 0);

    // 阶段三使用 16 字节明文 UDP Header；阶段一回退路径仍使用明文+MAC，不依赖 AES。
    // 服务器若仍下发 key/nonce，尽量导入；失败不能阻断 hello（否则会卡死“等待响应超时”）。
    auto key = cJSON_GetObjectItem(udp, "key");
    auto nonce = cJSON_GetObjectItem(udp, "nonce");
    if (cJSON_IsString(nonce)) {
        aes_nonce_ = DecodeHexString(nonce->valuestring);
    } else {
        aes_nonce_.clear();
    }
    if (aes_key_ != 0) {
        psa_destroy_key(aes_key_);
        aes_key_ = 0;
    }
    if (cJSON_IsString(key)) {
        auto decoded_key = DecodeHexString(key->valuestring);
        const size_t key_bits = decoded_key.size() * 8;
        if (key_bits == 128 || key_bits == 192 || key_bits == 256) {
            psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
            psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
            psa_set_key_bits(&attributes, key_bits);
            psa_set_key_algorithm(&attributes, PSA_ALG_CTR);
            psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
            psa_status_t status = psa_import_key(&attributes,
                                                 (const uint8_t*)decoded_key.data(),
                                                 decoded_key.size(),
                                                 &aes_key_);
            psa_reset_key_attributes(&attributes);
            if (status != PSA_SUCCESS) {
                ESP_LOGW(TAG, "AES key import failed (%d), AES disabled: UDP audio will not work", status);
            }
        } else {
            ESP_LOGW(TAG, "AES key length invalid (%u bytes), continue without AES",
                     (unsigned)decoded_key.size());
        }
    }

    local_sequence_ = 0;
    remote_sequence_ = 0;
    has_downlink_sequence_ = false;
    xEventGroupSetBits(event_group_handle_, MQTT_PROTOCOL_SERVER_HELLO_EVENT);
}

static const char hex_chars[] = "0123456789ABCDEF";
// 辅助函数，将单个十六进制字符转换为对应的数值
static inline uint8_t CharToHex(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return 0;  // 对于无效输入，返回0
}

std::string MqttProtocol::DecodeHexString(const std::string& hex_string) {
    std::string decoded;
    decoded.reserve(hex_string.size() / 2);
    for (size_t i = 0; i < hex_string.size(); i += 2) {
        char byte = (CharToHex(hex_string[i]) << 4) | CharToHex(hex_string[i + 1]);
        decoded.push_back(byte);
    }
    return decoded;
}

bool MqttProtocol::CryptCtr(const uint8_t* nonce, const uint8_t* input, size_t input_size, uint8_t* output) {
    if (aes_key_ == 0) {
        ESP_LOGE(TAG, "AES key is not initialized");
        return false;
    }

    psa_cipher_operation_t operation = PSA_CIPHER_OPERATION_INIT;
    psa_status_t status = psa_cipher_encrypt_setup(&operation, aes_key_, PSA_ALG_CTR);
    if (status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "Failed to setup AES-CTR: %d", status);
        return false;
    }

    status = psa_cipher_set_iv(&operation, nonce, aes_nonce_.size());
    if (status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "Failed to set AES-CTR nonce: %d", status);
        psa_cipher_abort(&operation);
        return false;
    }

    size_t output_len = 0;
    status = psa_cipher_update(&operation, input, input_size, output, input_size, &output_len);
    if (status != PSA_SUCCESS || output_len != input_size) {
        ESP_LOGE(TAG, "Failed to update AES-CTR: %d", status);
        psa_cipher_abort(&operation);
        return false;
    }

    size_t finish_len = 0;
    status = psa_cipher_finish(&operation, output + output_len, 0, &finish_len);
    if (status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "Failed to finish AES-CTR: %d", status);
        psa_cipher_abort(&operation);
        return false;
    }
    return true;
}

bool MqttProtocol::IsAudioChannelOpened() const {
    return udp_ != nullptr && !error_occurred_ && !IsTimeout();
}
