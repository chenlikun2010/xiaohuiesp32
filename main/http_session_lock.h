#ifndef HTTP_SESSION_LOCK_H
#define HTTP_SESSION_LOCK_H

#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "http.h"

// 4G(ML307) 链路的 AT+MHTTP 通道在任一时刻只能承载一个 HTTP 会话：
// 每个 Ml307Http 实例在构造时都会向 AtUart 注册一个全局 URC 回调，并在收到
// +MHTTPCREATE 时接管同一个 http_id。因此两个会话并发会互相串扰——后创建的
// 实例会覆盖前一个的 http_id，导致响应错配、数据错乱。
//
// 这把全局锁把“创建 → 使用 → 销毁”的整段会话串行化。WiFi 链路每个
// HttpClient 各自持有独立 socket，本不需要加锁，但统一处理代价可忽略。
//
// 注意：调用方不得在同一任务内同时持有两个 Http 实例（会导致自死锁）。
// 现有调用点都是在函数内创建、用完即销毁，不存在嵌套持有。
inline std::mutex& HttpSessionMutex() {
    // 与 Board::GetInstance 一致：手动惰性创建，避免 __cxa_guard 全局锁
    static std::mutex* mutex = nullptr;
    if (mutex == nullptr) {
        mutex = new std::mutex();
    }
    return *mutex;
}

// Http 装饰器：构造时锁定全局会话锁（因此 factory 是在持锁状态下被调用的），
// 析构时释放。
class SerializedHttp : public Http {
public:
    explicit SerializedHttp(std::function<std::unique_ptr<Http>()> factory)
        : lock_(HttpSessionMutex()), inner_(factory()) {}

    void SetTimeout(int timeout_ms) override {
        if (inner_) inner_->SetTimeout(timeout_ms);
    }

    void SetHeader(const std::string& key, const std::string& value) override {
        if (inner_) inner_->SetHeader(key, value);
    }

    void SetContent(std::string&& content) override {
        if (inner_) inner_->SetContent(std::move(content));
    }

    bool Open(const std::string& method, const std::string& url) override {
        return inner_ != nullptr && inner_->Open(method, url);
    }

    void Close() override {
        if (inner_) inner_->Close();
    }

    int Read(char* buffer, size_t buffer_size) override {
        return inner_ ? inner_->Read(buffer, buffer_size) : -1;
    }

    int Write(const char* buffer, size_t buffer_size) override {
        return inner_ ? inner_->Write(buffer, buffer_size) : -1;
    }

    int GetStatusCode() override {
        return inner_ ? inner_->GetStatusCode() : -1;
    }

    std::string GetResponseHeader(const std::string& key) const override {
        return inner_ ? inner_->GetResponseHeader(key) : std::string();
    }

    size_t GetBodyLength() override {
        return inner_ ? inner_->GetBodyLength() : 0;
    }

    std::string ReadAll() override {
        return inner_ ? inner_->ReadAll() : std::string();
    }

private:
    // 声明顺序即初始化顺序：必须先持锁，再执行 factory 创建底层 Ml307Http
    // （其构造函数会注册全局 URC 回调，过早创建就已经开始争抢 http_id）。
    std::unique_lock<std::mutex> lock_;
    std::unique_ptr<Http> inner_;
};

#endif  // HTTP_SESSION_LOCK_H
