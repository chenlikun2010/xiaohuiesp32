#include "ml307_plain_tls.h"

#include <esp_crt_bundle.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <mbedtls/error.h>
#include <mbedtls/net_sockets.h>

#include <algorithm>
#include <chrono>
#include <cstring>

static const char* TAG = "Ml307PlainTls";

static constexpr EventBits_t TLS_OK = BIT0;
static constexpr EventBits_t TLS_FAIL = BIT1;
static constexpr EventBits_t TLS_EXIT = BIT2;

Ml307PlainTls::Ml307PlainTls(std::shared_ptr<AtUart> at_uart, int tcp_id)
    : tcp_(at_uart, tcp_id) {
    event_group_ = xEventGroupCreate();
    mbedtls_ssl_init(&ssl_);
    mbedtls_ssl_config_init(&conf_);
}

Ml307PlainTls::~Ml307PlainTls() {
    Disconnect();
    if (event_group_ != nullptr) {
        vEventGroupDelete(event_group_);
        event_group_ = nullptr;
    }
}

bool Ml307PlainTls::Connect(const std::string& host, int port) {
    hostname_ = host;
    closing_ = false;
    tcp_closed_ = false;
    tx_bytes_ = 0;
    rx_bytes_ = 0;
    {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        rx_.clear();
    }
    xEventGroupClearBits(event_group_, TLS_OK | TLS_FAIL | TLS_EXIT);

    tcp_.OnStream([this](const std::string& data) {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        rx_.append(data);
        rx_cv_.notify_one();
    });
    tcp_.OnDisconnected([this]() {
        tcp_closed_ = true;
        rx_cv_.notify_all();
        if (disconnect_callback_) {
            disconnect_callback_();
        }
    });

    ESP_LOGI(TAG, "Plain TCP %s:%d, TLS on ESP", host.c_str(), port);
    if (!tcp_.Connect(host, port)) {
        ESP_LOGE(TAG, "Plain TCP connect failed");
        return false;
    }

    started_us_ = esp_timer_get_time();
    if (xTaskCreate(TaskEntry, "ml307_tls", 16384, this, 4, &task_) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create TLS task");
        tcp_.Disconnect();
        return false;
    }

    const EventBits_t bits = xEventGroupWaitBits(event_group_, TLS_OK | TLS_FAIL, pdFALSE, pdFALSE,
                                                 pdMS_TO_TICKS(30000));
    if ((bits & TLS_OK) == 0) {
        ESP_LOGE(TAG, "ESP TLS handshake failed");
        Disconnect();
        return false;
    }
    connected_ = true;
    return true;
}

void Ml307PlainTls::TaskEntry(void* arg) {
    static_cast<Ml307PlainTls*>(arg)->TlsTask();
    vTaskDelete(nullptr);
}

void Ml307PlainTls::TlsTask() {
    if (!Handshake()) {
        xEventGroupSetBits(event_group_, TLS_FAIL | TLS_EXIT);
        task_ = nullptr;
        return;
    }
    const int64_t handshake_ms = (esp_timer_get_time() - started_us_) / 1000;
    ESP_LOGI(TAG, "ESP TLS ready in %lld ms", static_cast<long long>(handshake_ms));
    xEventGroupSetBits(event_group_, TLS_OK);
    ReadLoop();
    const int64_t elapsed_ms = std::max<int64_t>((esp_timer_get_time() - started_us_) / 1000, 1);
    const size_t total = tx_bytes_ + rx_bytes_;
    ESP_LOGI(TAG, "ESP TLS closed tx=%u rx=%u in %lld ms (%.1f KB/s)",
             static_cast<unsigned>(tx_bytes_), static_cast<unsigned>(rx_bytes_),
             static_cast<long long>(elapsed_ms),
             (total / 1024.0) / (elapsed_ms / 1000.0));
    xEventGroupSetBits(event_group_, TLS_EXIT);
    task_ = nullptr;
}

bool Ml307PlainTls::Handshake() {
    int ret = mbedtls_ssl_config_defaults(&conf_, MBEDTLS_SSL_IS_CLIENT, MBEDTLS_SSL_TRANSPORT_STREAM,
                                          MBEDTLS_SSL_PRESET_DEFAULT);
    if (ret != 0) {
        ESP_LOGE(TAG, "ssl_config_defaults failed: -0x%x", -ret);
        return false;
    }
    if (esp_crt_bundle_attach(&conf_) != ESP_OK) {
        ESP_LOGE(TAG, "crt bundle attach failed");
        return false;
    }
    ret = mbedtls_ssl_setup(&ssl_, &conf_);
    if (ret != 0) {
        ESP_LOGE(TAG, "ssl_setup failed: -0x%x", -ret);
        return false;
    }
    ret = mbedtls_ssl_set_hostname(&ssl_, hostname_.c_str());
    if (ret != 0) {
        ESP_LOGE(TAG, "set_hostname failed: -0x%x", -ret);
        return false;
    }
    mbedtls_ssl_set_bio(&ssl_, this, SendCb, RecvCb, nullptr);

    while ((ret = mbedtls_ssl_handshake(&ssl_)) != 0) {
        if (ret == MBEDTLS_ERR_SSL_WANT_READ || ret == MBEDTLS_ERR_SSL_WANT_WRITE) {
            continue;
        }
        char err[80] = {};
        mbedtls_strerror(ret, err, sizeof(err));
        ESP_LOGE(TAG, "handshake failed: -0x%x %s", -ret, err);
        return false;
    }
    tls_ready_ = true;
    return true;
}

void Ml307PlainTls::ReadLoop() {
    std::string data;
    while (!closing_ && !tcp_closed_) {
        data.resize(1500);
        const int ret = mbedtls_ssl_read(&ssl_, reinterpret_cast<unsigned char*>(data.data()), data.size());
        if (ret == MBEDTLS_ERR_SSL_WANT_READ || ret == MBEDTLS_ERR_SSL_WANT_WRITE) {
            continue;
        }
        if (ret <= 0) {
            if (ret < 0 && ret != MBEDTLS_ERR_SSL_PEER_CLOSE_NOTIFY) {
                ESP_LOGW(TAG, "ssl_read: -0x%x", -ret);
            }
            break;
        }
        rx_bytes_ += static_cast<size_t>(ret);
        if (stream_callback_) {
            data.resize(static_cast<size_t>(ret));
            stream_callback_(data);
        }
    }
}

int Ml307PlainTls::SendCb(void* ctx, const unsigned char* buf, size_t len) {
    auto* self = static_cast<Ml307PlainTls*>(ctx);
    if (self->closing_ || self->tcp_closed_) {
        return MBEDTLS_ERR_NET_SEND_FAILED;
    }
    const int sent = self->tcp_.Send(std::string(reinterpret_cast<const char*>(buf), len));
    return sent <= 0 ? MBEDTLS_ERR_NET_SEND_FAILED : sent;
}

int Ml307PlainTls::RecvCb(void* ctx, unsigned char* buf, size_t len) {
    auto* self = static_cast<Ml307PlainTls*>(ctx);
    std::unique_lock<std::mutex> lock(self->rx_mutex_);
    if (!self->rx_cv_.wait_for(lock, std::chrono::seconds(30), [self]() {
            return !self->rx_.empty() || self->closing_ || self->tcp_closed_;
        })) {
        return MBEDTLS_ERR_SSL_TIMEOUT;
    }
    if (self->rx_.empty()) {
        return MBEDTLS_ERR_NET_CONN_RESET;
    }
    const size_t n = std::min(len, self->rx_.size());
    std::memcpy(buf, self->rx_.data(), n);
    self->rx_.erase(0, n);
    return static_cast<int>(n);
}

int Ml307PlainTls::Send(const std::string& data) {
    if (!connected_ || !tls_ready_) {
        return -1;
    }
    size_t total = 0;
    while (total < data.size()) {
        const int ret = mbedtls_ssl_write(&ssl_,
                                          reinterpret_cast<const unsigned char*>(data.data() + total),
                                          data.size() - total);
        if (ret == MBEDTLS_ERR_SSL_WANT_READ || ret == MBEDTLS_ERR_SSL_WANT_WRITE) {
            continue;
        }
        if (ret <= 0) {
            ESP_LOGE(TAG, "ssl_write failed: -0x%x", -ret);
            return -1;
        }
        total += static_cast<size_t>(ret);
        tx_bytes_ += static_cast<size_t>(ret);
    }
    return static_cast<int>(total);
}

void Ml307PlainTls::Disconnect() {
    if (closing_ && task_ == nullptr && !tls_ready_) {
        return;
    }
    closing_ = true;
    rx_cv_.notify_all();
    tcp_.Disconnect();
    if (task_ != nullptr && task_ != xTaskGetCurrentTaskHandle()) {
        xEventGroupWaitBits(event_group_, TLS_EXIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(5000));
        task_ = nullptr;
    }
    mbedtls_ssl_free(&ssl_);
    mbedtls_ssl_config_free(&conf_);
    mbedtls_ssl_init(&ssl_);
    mbedtls_ssl_config_init(&conf_);
    tls_ready_ = false;
    connected_ = false;
}
