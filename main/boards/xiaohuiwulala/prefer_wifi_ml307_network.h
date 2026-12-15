#pragma once

#include <at_modem.h>

#include <atomic>
#include <memory>

#include <esp_log.h>
#include <esp_network.h>
#include <network_interface.h>
#include <wifi_station.h>

#include "http_session_lock.h"

// Same routing as V0: WiFi EspNetwork unless force_4g or WiFi down,
// and only then if ML307 already has PDP (network_ready).
class PreferWifiOrMl307Network : public NetworkInterface {
public:
    void SetModem(AtModem* modem) { modem_ = modem; }
    AtModem* GetModem() const { return modem_; }

    void SetForce4g(bool force) { force_4g_.store(force); }
    bool IsForce4g() const { return force_4g_.load(); }
    bool IsPreferCellular() const { return PreferCellular(); }

    std::unique_ptr<Http> CreateHttp(int connect_id = -1) override {
        if (PreferCellular()) {
            ESP_LOGI(TAG, "%sCreateHttp via ML307R",
                     force_4g_.load() ? "Force4G " : "WiFi down -> ");
            // 包一层 SerializedHttp：AT+MHTTP 通道同一时刻只能有一个会话，
            // 多个模块（心跳、状态上报、OTA、打印机拉取、拍照识图）并发
            // 创建 Ml307Http 会争抢同一个 http_id。SerializedHttp 会先持锁
            // 再调用 factory，因此底层实例也是在持锁状态下才构造的。
            return std::make_unique<SerializedHttp>(
                [this, connect_id]() { return modem_->CreateHttp(connect_id); });
        }
        if (WifiStation::GetInstance().IsConnected()) {
            return wifi_.CreateHttp(connect_id);
        }
        ESP_LOGW(TAG, "WiFi down and ML307R unavailable; CreateHttp falls back to WiFi stack");
        return wifi_.CreateHttp(connect_id);
    }

    std::unique_ptr<Tcp> CreateTcp(int connect_id = -1) override {
        if (PreferCellular()) {
            ESP_LOGI(TAG, "%sCreateTcp via ML307R",
                     force_4g_.load() ? "Force4G " : "WiFi down -> ");
            return modem_->CreateTcp(connect_id);
        }
        if (WifiStation::GetInstance().IsConnected()) {
            return wifi_.CreateTcp(connect_id);
        }
        ESP_LOGW(TAG, "WiFi down and ML307R unavailable; CreateTcp falls back to WiFi stack");
        return wifi_.CreateTcp(connect_id);
    }

    std::unique_ptr<Tcp> CreateSsl(int connect_id = -1) override {
        if (PreferCellular()) {
            ESP_LOGI(TAG, "%sCreateSsl via ML307R",
                     force_4g_.load() ? "Force4G " : "WiFi down -> ");
            return modem_->CreateSsl(connect_id);
        }
        if (WifiStation::GetInstance().IsConnected()) {
            return wifi_.CreateSsl(connect_id);
        }
        ESP_LOGW(TAG, "WiFi down and ML307R unavailable; CreateSsl falls back to WiFi stack");
        return wifi_.CreateSsl(connect_id);
    }

    std::unique_ptr<Udp> CreateUdp(int connect_id = -1) override {
        if (PreferCellular()) {
            ESP_LOGI(TAG, "%sCreateUdp via ML307R",
                     force_4g_.load() ? "Force4G " : "WiFi down -> ");
            return modem_->CreateUdp(connect_id);
        }
        return wifi_.CreateUdp(connect_id);
    }

    std::unique_ptr<Mqtt> CreateMqtt(int connect_id = -1) override {
        if (PreferCellular()) {
            ESP_LOGI(TAG, "%sCreateMqtt via ML307R",
                     force_4g_.load() ? "Force4G " : "WiFi down -> ");
            return modem_->CreateMqtt(connect_id);
        }
        if (force_4g_.load()) {
            // 4G 模式下 WiFi 栈是关的。这里如果回退到 wifi_.CreateMqtt，
            // esp-mqtt 任务重连时会用 lwIP 做 DNS，在 mbox 已失效时 assert
            // (tcpip_send_msg_wait_sem: Invalid mbox) 并重启。
            // ML307 还没就绪就返回空，让 MqttProtocol 的重连定时器稍后重试。
            ESP_LOGE(TAG, "4G mode but ML307R not ready; refuse WiFi MQTT client");
            return nullptr;
        }
        if (WifiStation::GetInstance().IsConnected()) {
            return wifi_.CreateMqtt(connect_id);
        }
        ESP_LOGW(TAG, "WiFi down and ML307R unavailable; MQTT client not created");
        return nullptr;
    }

    std::unique_ptr<WebSocket> CreateWebSocket(int connect_id = -1) override {
        if (PreferCellular()) {
            ESP_LOGI(TAG, "%sCreateWebSocket via ML307R",
                     force_4g_.load() ? "Force4G " : "WiFi down -> ");
            return modem_->CreateWebSocket(connect_id);
        }
        if (WifiStation::GetInstance().IsConnected()) {
            return wifi_.CreateWebSocket(connect_id);
        }
        ESP_LOGW(TAG, "WiFi down and ML307R unavailable; CreateWebSocket falls back to WiFi stack");
        return wifi_.CreateWebSocket(connect_id);
    }

private:
    static constexpr const char* TAG = "PreferWifi4g";
    EspNetwork wifi_;
    AtModem* modem_ = nullptr;
    std::atomic<bool> force_4g_{false};

    bool Use4g() const {
        return modem_ != nullptr && modem_->network_ready();
    }

    bool PreferCellular() const {
        return Use4g() && (force_4g_.load() || !WifiStation::GetInstance().IsConnected());
    }
};
