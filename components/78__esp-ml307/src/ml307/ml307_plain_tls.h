#ifndef ML307_PLAIN_TLS_H
#define ML307_PLAIN_TLS_H

#include "ml307_tcp.h"

#include <mbedtls/ssl.h>

#include <condition_variable>
#include <mutex>
#include <string>

// 模组只建立明文 TCP，TLS 在 ESP32 上完成，校验证书的方式与 WiFi 的 EspSsl 相同。
class Ml307PlainTls : public Tcp {
public:
    Ml307PlainTls(std::shared_ptr<AtUart> at_uart, int tcp_id);
    ~Ml307PlainTls() override;

    bool Connect(const std::string& host, int port) override;
    void Disconnect() override;
    int Send(const std::string& data) override;

private:
    static void TaskEntry(void* arg);
    void TlsTask();
    bool Handshake();
    void ReadLoop();
    static int SendCb(void* ctx, const unsigned char* buf, size_t len);
    static int RecvCb(void* ctx, unsigned char* buf, size_t len);

    Ml307Tcp tcp_;
    std::string hostname_;
    mbedtls_ssl_context ssl_{};
    mbedtls_ssl_config conf_{};
    bool tls_ready_ = false;
    bool closing_ = false;
    bool tcp_closed_ = false;
    EventGroupHandle_t event_group_ = nullptr;
    TaskHandle_t task_ = nullptr;
    std::mutex rx_mutex_;
    std::condition_variable rx_cv_;
    std::string rx_;
    int64_t started_us_ = 0;
    size_t tx_bytes_ = 0;
    size_t rx_bytes_ = 0;
};

#endif
