#include "printer_http_server.h"

#include <cstring>
#include <memory>

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>

namespace {
constexpr const char* TAG = "PrinterHttp";

uint8_t* AllocBody(size_t size) {
    uint8_t* p = static_cast<uint8_t*>(
        heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (p == nullptr) {
        p = static_cast<uint8_t*>(
            heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    return p;
}
}  // namespace

esp_err_t PrinterHttpServer::Start(uint16_t port, const char* token, size_t max_body,
                                   PrinterHttpJobHandler handler) {
    if (server_ != nullptr) {
        return ESP_OK;
    }
    if (!handler) {
        return ESP_ERR_INVALID_ARG;
    }

    handler_ = std::move(handler);
    token_ = token ? token : "";
    max_body_ = max_body;
    port_ = port;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = port;
    config.ctrl_port = static_cast<uint16_t>(port + 1);
    config.max_uri_handlers = 4;
    config.stack_size = 8192;
    config.recv_wait_timeout = 60;
    config.send_wait_timeout = 60;
    config.lru_purge_enable = true;

    esp_err_t err = httpd_start(&server_, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err));
        server_ = nullptr;
        return err;
    }

    httpd_uri_t post_job = {};
    post_job.uri = "/api/printer/job";
    post_job.method = HTTP_POST;
    post_job.handler = &PrinterHttpServer::HandlePostJob;
    post_job.user_ctx = this;

    httpd_uri_t get_status = {};
    get_status.uri = "/api/printer/status";
    get_status.method = HTTP_GET;
    get_status.handler = &PrinterHttpServer::HandleGetStatus;
    get_status.user_ctx = this;

    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &post_job));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &get_status));
    ESP_LOGI(TAG, "Printer HTTP server on :%u (POST /api/printer/job, GET /api/printer/status)",
             static_cast<unsigned>(port_));
    return ESP_OK;
}

void PrinterHttpServer::Stop() {
    if (server_ == nullptr) {
        return;
    }
    httpd_stop(server_);
    server_ = nullptr;
    ESP_LOGI(TAG, "Printer HTTP server stopped");
}

bool PrinterHttpServer::CheckToken(httpd_req_t* req) const {
    if (token_.empty()) {
        return true;
    }
    char value[96] = {};
    if (httpd_req_get_hdr_value_str(req, "X-Print-Token", value, sizeof(value)) != ESP_OK) {
        return false;
    }
    return token_ == value;
}

esp_err_t PrinterHttpServer::SendJson(httpd_req_t* req, int status_code, const std::string& json) {
    httpd_resp_set_status(req, status_code == 200   ? "200 OK"
                               : status_code == 401 ? "401 Unauthorized"
                               : status_code == 409 ? "409 Conflict"
                               : status_code == 413 ? "413 Payload Too Large"
                               : status_code == 400 ? "400 Bad Request"
                                                    : "500 Internal Server Error");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json.c_str(), json.size());
}

esp_err_t PrinterHttpServer::HandleGetStatus(httpd_req_t* req) {
    auto* self = static_cast<PrinterHttpServer*>(req->user_ctx);
    PrinterHttpJobResult last;
    {
        std::lock_guard<std::mutex> lock(self->last_mutex_);
        last = self->last_result_;
    }
    char json[384];
    snprintf(json, sizeof(json),
             "{\"ready\":%s,\"busy\":%s,\"port\":%u,\"max_body\":%u,"
             "\"last_success\":%s,\"last_bytes\":%u,\"last_source\":\"%s\",\"last_error\":\"%s\"}",
             self->uart_ready_.load() ? "true" : "false",
             self->busy_.load() ? "true" : "false",
             static_cast<unsigned>(self->port_),
             static_cast<unsigned>(self->max_body_),
             last.success ? "true" : "false",
             static_cast<unsigned>(last.bytes),
             last.source.c_str(),
             last.error.c_str());
    return self->SendJson(req, 200, json);
}

esp_err_t PrinterHttpServer::HandlePostJob(httpd_req_t* req) {
    auto* self = static_cast<PrinterHttpServer*>(req->user_ctx);

    if (!self->CheckToken(req)) {
        return self->SendJson(req, 401,
                              "{\"success\":false,\"error\":\"unauthorized\"}");
    }
    if (!self->uart_ready_.load()) {
        return self->SendJson(req, 500,
                              "{\"success\":false,\"error\":\"uart not ready\"}");
    }

    bool expected = false;
    if (!self->busy_.compare_exchange_strong(expected, true)) {
        return self->SendJson(req, 409, "{\"success\":false,\"error\":\"printer busy\"}");
    }

    const size_t content_len = req->content_len;
    if (content_len == 0) {
        self->busy_.store(false);
        return self->SendJson(req, 400, "{\"success\":false,\"error\":\"empty body\"}");
    }
    if (content_len > self->max_body_) {
        self->busy_.store(false);
        return self->SendJson(req, 413, "{\"success\":false,\"error\":\"body too large\"}");
    }

    std::unique_ptr<uint8_t, decltype(&heap_caps_free)> body(AllocBody(content_len),
                                                             &heap_caps_free);
    if (!body) {
        self->busy_.store(false);
        return self->SendJson(req, 500, "{\"success\":false,\"error\":\"oom\"}");
    }

    size_t received = 0;
    while (received < content_len) {
        const int ret = httpd_req_recv(req, reinterpret_cast<char*>(body.get()) + received,
                                       content_len - received);
        if (ret <= 0) {
            self->busy_.store(false);
            if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
                return self->SendJson(req, 500, "{\"success\":false,\"error\":\"recv timeout\"}");
            }
            return self->SendJson(req, 500, "{\"success\":false,\"error\":\"recv failed\"}");
        }
        received += static_cast<size_t>(ret);
    }

    ESP_LOGI(TAG, "HTTP print job received: %u bytes", static_cast<unsigned>(received));
    const int64_t t0 = esp_timer_get_time();
    PrinterHttpJobResult result = self->handler_(body.get(), received);
    const int64_t elapsed_ms = (esp_timer_get_time() - t0) / 1000;
    ESP_LOGI(TAG, "HTTP print job done: success=%d bytes=%u source=%s err=%s elapsed=%lldms",
             result.success ? 1 : 0, static_cast<unsigned>(result.bytes),
             result.source.c_str(), result.error.c_str(),
             static_cast<long long>(elapsed_ms));

    {
        std::lock_guard<std::mutex> lock(self->last_mutex_);
        self->last_result_ = result;
    }
    self->busy_.store(false);

    char json[256];
    snprintf(json, sizeof(json),
             "{\"success\":%s,\"bytes\":%u,\"source\":\"%s\",\"error\":\"%s\",\"elapsed_ms\":%lld}",
             result.success ? "true" : "false",
             static_cast<unsigned>(result.bytes),
             result.source.c_str(),
             result.error.c_str(),
             static_cast<long long>(elapsed_ms));
    return self->SendJson(req, result.success ? 200 : 500, json);
}
