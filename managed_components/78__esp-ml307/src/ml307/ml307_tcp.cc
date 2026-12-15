#include "ml307_tcp.h"
#include <esp_log.h>
#include <cstring>
#include <cctype>
#include <freertos/task.h>

#define TAG "Ml307Tcp"

static bool IsIpv4(const std::string& s) {
    int dots = 0;
    int num = 0;
    bool has_digit = false;
    if (s.empty() || s.front() == '.' || s.back() == '.') {
        return false;
    }
    for (char c : s) {
        if (c == '.') {
            if (!has_digit || num > 255) {
                return false;
            }
            dots++;
            num = 0;
            has_digit = false;
        } else if (std::isdigit(static_cast<unsigned char>(c))) {
            num = num * 10 + (c - '0');
            has_digit = true;
            if (num > 255) {
                return false;
            }
        } else {
            return false;
        }
    }
    return dots == 3 && has_digit;
}

Ml307Tcp::Ml307Tcp(std::shared_ptr<AtUart> at_uart, int tcp_id) : at_uart_(at_uart), tcp_id_(tcp_id) {
    event_group_handle_ = xEventGroupCreate();

    urc_callback_it_ = at_uart_->RegisterUrcCallback([this](const std::string& command, const std::vector<AtArgumentValue>& arguments) {
        if (command == "MIPOPEN" && arguments.size() >= 2) {
            if (arguments[0].int_value == tcp_id_) {
                const int result = arguments[1].int_value;
                connected_ = result == 0;
                ESP_LOGI(TAG, "MIPOPEN id=%d result=%d argc=%u", tcp_id_, result,
                         (unsigned)arguments.size());
                if (connected_) {
                    instance_active_ = true;
                    xEventGroupClearBits(event_group_handle_, ML307_TCP_DISCONNECTED | ML307_TCP_ERROR);
                    xEventGroupSetBits(event_group_handle_, ML307_TCP_CONNECTED);
                } else {
                    xEventGroupSetBits(event_group_handle_, ML307_TCP_ERROR);
                }
            }
        } else if (command == "MIPCLOSE" && arguments.size() == 1) {
            if (arguments[0].int_value == tcp_id_) {
                instance_active_ = false;
                xEventGroupSetBits(event_group_handle_, ML307_TCP_DISCONNECTED);
            }
        } else if (command == "MIPSEND" && arguments.size() == 2) {
            if (arguments[0].int_value == tcp_id_) {
                xEventGroupSetBits(event_group_handle_, ML307_TCP_SEND_COMPLETE);
            }
        } else if (command == "MIPURC" && arguments.size() >= 3) {
            if (arguments[1].int_value == tcp_id_) {
                if (arguments[0].string_value == "rtcp") {
                    if (connected_ && stream_callback_) {
                        stream_callback_(at_uart_->DecodeHex(arguments[3].string_value));
                    }
                } else if (arguments[0].string_value == "disconn") {
                    ESP_LOGW(TAG, "MIPURC disconn id=%d", tcp_id_);
                    if (connected_) {
                        connected_ = false;
                        if (disconnect_callback_) {
                            disconnect_callback_();
                        }
                    }
                    instance_active_ = false;
                    xEventGroupSetBits(event_group_handle_, ML307_TCP_DISCONNECTED);
                } else {
                    ESP_LOGE(TAG, "Unknown MIPURC command: %s", arguments[0].string_value.c_str());
                }
            }
        } else if (command == "MDNSGIP") {
            resolved_ip_.clear();
            for (const auto& argument : arguments) {
                if (argument.type == AtArgumentValue::Type::String && IsIpv4(argument.string_value)) {
                    resolved_ip_ = argument.string_value;
                    break;
                }
            }
            ESP_LOGI(TAG, "MDNSGIP URC ip=%s argc=%u",
                     resolved_ip_.empty() ? "(none)" : resolved_ip_.c_str(),
                     (unsigned)arguments.size());
            xEventGroupSetBits(event_group_handle_, ML307_TCP_DNS_DONE);
        } else if (command == "MIPSTATE" && arguments.size() >= 5) {
            if (arguments[0].int_value == tcp_id_) {
                connected_ = arguments[4].string_value == "CONNECTED";
                instance_active_ = arguments[4].string_value != "INITIAL";
                xEventGroupSetBits(event_group_handle_, ML307_TCP_INITIALIZED);
            }
        } else if (command == "FIFO_OVERFLOW") {
            xEventGroupSetBits(event_group_handle_, ML307_TCP_ERROR);
            Disconnect();
        }
    });
}

Ml307Tcp::~Ml307Tcp() {
    Disconnect();
    at_uart_->UnregisterUrcCallback(urc_callback_it_);
    if (event_group_handle_) {
        vEventGroupDelete(event_group_handle_);
    }
}

bool Ml307Tcp::Connect(const std::string& host, int port) {
    // Clear bits
    xEventGroupClearBits(event_group_handle_, ML307_TCP_CONNECTED | ML307_TCP_DISCONNECTED | ML307_TCP_ERROR);

    // 检查这个 id 是否已经连接。上一轮 MIPSEND 超时后模组可能还在消化命令，
    // 不要空等 30 秒；短超时重问一次。
    std::string command = "AT+MIPSTATE=" + std::to_string(tcp_id_);
    bool state_ready = false;
    for (int attempt = 1; attempt <= 2 && !state_ready; ++attempt) {
        xEventGroupClearBits(event_group_handle_, ML307_TCP_INITIALIZED);
        if (!at_uart_->SendCommand(command, 5000)) {
            ESP_LOGW(TAG, "MIPSTATE command failed (%d/2) cme=%d resp=%s",
                     attempt, at_uart_->GetCmeErrorCode(), at_uart_->GetResponse().c_str());
        }
        auto bits = xEventGroupWaitBits(event_group_handle_, ML307_TCP_INITIALIZED, pdTRUE, pdFALSE,
                                        pdMS_TO_TICKS(3000));
        state_ready = (bits & ML307_TCP_INITIALIZED) != 0;
        if (!state_ready && attempt == 1) {
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
    if (!state_ready) {
        ESP_LOGE(TAG, "Failed to initialize TCP connection");
        return false;
    }

    // 断开之前的连接
    if (instance_active_) {
        command = "AT+MIPCLOSE=" + std::to_string(tcp_id_);
        if (at_uart_->SendCommand(command)) {
            // 等待断开完成
            xEventGroupWaitBits(event_group_handle_, ML307_TCP_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(TCP_CONNECT_TIMEOUT_MS));
        }
    }

    if (!ConfigureSsl(host, port)) {
        ESP_LOGE(TAG, "Failed to configure SSL");
        return false;
    }

    command = "AT+MIPCFG=\"cid\"," + std::to_string(tcp_id_) + ",1";
    at_uart_->SendCommand(command);

    command = "AT+MIPCFG=\"encoding\"," + std::to_string(tcp_id_) + ",1,1";
    if (!at_uart_->SendCommand(command)) {
        ESP_LOGE(TAG, "Failed to set HEX encoding");
        return false;
    }

    at_uart_->SendCommand("AT+MIPCFG=\"timeout\"," + std::to_string(tcp_id_) + ",60");

    const std::string remote = ResolveHost(host);
    command = "AT+MIPOPEN=" + std::to_string(tcp_id_) + ",\"TCP\",\"" + remote + "\"," +
              std::to_string(port) + ",,0";

    // 557 这类拒绝经常是瞬时的，下一次就能连上。三次都失败再交给上层退回空闲。
    constexpr int kAttempts = 3;
    bool opened = false;
    for (int attempt = 1; attempt <= kAttempts && !opened; ++attempt) {
        if (attempt > 1) {
            ESP_LOGW(TAG, "Retry TCP %s:%d (%d/%d)", host.c_str(), port, attempt, kAttempts);
            xEventGroupClearBits(event_group_handle_, ML307_TCP_DISCONNECTED | ML307_TCP_ERROR);
            const std::string close_cmd = "AT+MIPCLOSE=" + std::to_string(tcp_id_);
            if (at_uart_->SendCommand(close_cmd, 2000)) {
                xEventGroupWaitBits(event_group_handle_, ML307_TCP_DISCONNECTED, pdTRUE, pdFALSE,
                                    pdMS_TO_TICKS(2000));
            }
            instance_active_ = false;
            vTaskDelay(pdMS_TO_TICKS(800));
        }

        xEventGroupClearBits(event_group_handle_, ML307_TCP_CONNECTED | ML307_TCP_ERROR);
        ESP_LOGI(TAG, ">> %s (host=%s) try %d/%d", command.c_str(), host.c_str(), attempt, kAttempts);
        if (!at_uart_->SendCommand(command, 15000)) {
            ESP_LOGW(TAG, "MIPOPEN command failed (%d/%d) error=%d resp=%s",
                     attempt, kAttempts, at_uart_->GetCmeErrorCode(), at_uart_->GetResponse().c_str());
            continue;
        }

        const auto bits = xEventGroupWaitBits(event_group_handle_, ML307_TCP_CONNECTED | ML307_TCP_ERROR, pdTRUE,
                                              pdFALSE, pdMS_TO_TICKS(TCP_CONNECT_TIMEOUT_MS));
        if (bits & ML307_TCP_CONNECTED) {
            opened = true;
            break;
        }
        if (bits & ML307_TCP_ERROR) {
            ESP_LOGW(TAG, "TCP connect refused %s:%d (%d/%d)", host.c_str(), port, attempt, kAttempts);
        } else {
            ESP_LOGW(TAG, "TCP connect timeout %s:%d (%d/%d)", host.c_str(), port, attempt, kAttempts);
        }
    }
    if (!opened) {
        ESP_LOGE(TAG, "Failed to connect to %s:%d after %d attempts", host.c_str(), port, kAttempts);
        return false;
    }
    return true;
}

void Ml307Tcp::Disconnect() {
    if (!instance_active_) {
        return;
    }
    
    std::string command = "AT+MIPCLOSE=" + std::to_string(tcp_id_);
    if (at_uart_->SendCommand(command)) {
        xEventGroupWaitBits(event_group_handle_, ML307_TCP_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(TCP_CONNECT_TIMEOUT_MS));
    }

    if (connected_) {
        connected_ = false;
        if (disconnect_callback_) {
            disconnect_callback_();
        }
    }
}

std::string Ml307Tcp::ResolveHost(const std::string& host) {
    if (IsIpv4(host)) {
        return host;
    }

    at_uart_->SendCommand("AT+MDNSCFG=\"dnsserver\",1,\"114.114.114.114\"");
    at_uart_->SendCommand("AT+MDNSCFG=\"dnsserver\",2,\"8.8.8.8\"");
    at_uart_->SendCommand("AT+CDNSCFG=\"114.114.114.114\",\"8.8.8.8\"");

    resolved_ip_.clear();
    xEventGroupClearBits(event_group_handle_, ML307_TCP_DNS_DONE);
    if (!at_uart_->SendCommand(std::string("AT+MDNSGIP=\"") + host + "\"", 15000)) {
        ESP_LOGW(TAG, "AT+MDNSGIP failed for %s cme=%d", host.c_str(), at_uart_->GetCmeErrorCode());
        return host;
    }

    auto bits = xEventGroupWaitBits(event_group_handle_, ML307_TCP_DNS_DONE, pdTRUE, pdFALSE,
                                    pdMS_TO_TICKS(15000));
    if ((bits & ML307_TCP_DNS_DONE) && !resolved_ip_.empty()) {
        ESP_LOGI(TAG, "DNS %s => %s", host.c_str(), resolved_ip_.c_str());
        return resolved_ip_;
    }

    ESP_LOGW(TAG, "DNS URC missing for %s, MIPOPEN will use hostname", host.c_str());
    return host;
}

bool Ml307Tcp::ConfigureSsl(const std::string& host, int port) {
    (void)host;
    (void)port;
    std::string command = "AT+MIPCFG=\"ssl\"," + std::to_string(tcp_id_) + ",0,0";
    if (!at_uart_->SendCommand(command)) {
        ESP_LOGE(TAG, "Failed to set SSL configuration");
        return false;
    }
    return true;
}

int Ml307Tcp::Send(const std::string& data) {
    // 十六进制后大约 512 字节一条 AT。730 字节的块模组经常 3 秒内不回 OK，
    // TLS 握手刚结束就发 HTTP 时会被拆掉。
    const size_t MAX_PACKET_SIZE = 256;
    size_t total_sent = 0;

    if (!connected_) {
        ESP_LOGE(TAG, "Not connected");
        return -1;
    }

    // 在循环外预先分配command
    std::string command;
    command.reserve(32 + MAX_PACKET_SIZE * 2);  // 预分配最大可能需要的空间

    while (total_sent < data.size()) {
        size_t chunk_size = std::min(data.size() - total_sent, MAX_PACKET_SIZE);
        
        // 重置command并构建新的命令，利用预分配的容量
        command.clear();
        command += "AT+MIPSEND=";
        command += std::to_string(tcp_id_);
        command += ",";
        command += std::to_string(chunk_size);
        command += ",";
        
        // 直接在command字符串上进行十六进制编码
        at_uart_->EncodeHexAppend(command, data.data() + total_sent, chunk_size);
        command += "\r\n";
        
        // 根据波特率和命令长度动态计算超时：传输时间(10位/字节) + 处理余量
        int baud = at_uart_->GetBaudRate();
        if (baud <= 0) baud = 115200;
        size_t bytes_to_tx = command.size();
        // 发送位数≈字节*10（1起始+8数据+1停止），转毫秒
        uint32_t tx_time_ms = static_cast<uint32_t>((bytes_to_tx * 10ULL * 1000ULL) / static_cast<uint32_t>(baud));
        // 高波特率只缩短线路时间。模组解析 HEX 并写入 TCP 缓冲经常要数秒。
        uint32_t timeout_ms = tx_time_ms + 8000;

        bool chunk_ok = false;
        for (int attempt = 1; attempt <= 2 && !chunk_ok; ++attempt) {
            if (attempt > 1) {
                ESP_LOGW(TAG, "MIPSEND retry id=%d chunk=%u cme=%d resp=%s",
                         tcp_id_, static_cast<unsigned>(chunk_size),
                         at_uart_->GetCmeErrorCode(), at_uart_->GetResponse().c_str());
                vTaskDelay(pdMS_TO_TICKS(200));
            }
            chunk_ok = at_uart_->SendCommand(command, timeout_ms, false);
        }
        if (!chunk_ok) {
            ESP_LOGE(TAG, "Failed to send data chunk cme=%d resp=%s",
                     at_uart_->GetCmeErrorCode(), at_uart_->GetResponse().c_str());
            Disconnect();
            return -1;
        }

        auto bits = xEventGroupWaitBits(event_group_handle_, ML307_TCP_SEND_COMPLETE, pdTRUE, pdFALSE, pdMS_TO_TICKS(TCP_CONNECT_TIMEOUT_MS));
        if (!(bits & ML307_TCP_SEND_COMPLETE)) {
            ESP_LOGE(TAG, "No send confirmation received");
            return -1;
        }

        total_sent += chunk_size;
    }
    return data.size();
}
