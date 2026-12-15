#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>

#include <esp_err.h>
#include <esp_http_server.h>

struct PrinterHttpJobResult {
    bool success = false;
    size_t bytes = 0;
    std::string source;
    std::string error;
};

using PrinterHttpJobHandler =
    std::function<PrinterHttpJobResult(const uint8_t* data, size_t length)>;

/** Minimal HTTP server: POST binary print job, GET status. */
class PrinterHttpServer {
public:
    PrinterHttpServer() = default;
    ~PrinterHttpServer() { Stop(); }

    PrinterHttpServer(const PrinterHttpServer&) = delete;
    PrinterHttpServer& operator=(const PrinterHttpServer&) = delete;

    esp_err_t Start(uint16_t port, const char* token, size_t max_body,
                    PrinterHttpJobHandler handler);
    void Stop();

    bool IsRunning() const { return server_ != nullptr; }
    bool IsBusy() const { return busy_.load(); }

    void SetUartReady(bool ready) { uart_ready_.store(ready); }

private:
    static esp_err_t HandlePostJob(httpd_req_t* req);
    static esp_err_t HandleGetStatus(httpd_req_t* req);

    bool CheckToken(httpd_req_t* req) const;
    esp_err_t SendJson(httpd_req_t* req, int status_code, const std::string& json);

    httpd_handle_t server_ = nullptr;
    PrinterHttpJobHandler handler_;
    std::string token_;
    size_t max_body_ = 0;
    uint16_t port_ = 0;

    std::atomic<bool> busy_{false};
    std::atomic<bool> uart_ready_{false};
    std::mutex last_mutex_;
    PrinterHttpJobResult last_result_;
};
