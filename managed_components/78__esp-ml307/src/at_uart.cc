#include "at_uart.h"
#include <esp_log.h>
#include <esp_err.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <limits>
#include <sstream>

#define TAG "AtUart"

namespace {
// One live AtUart per UART. Modems/HTTP/MQTT only hold shared_ptr refs; when
// the last one drops, the instance (and the UART driver) is destroyed.
std::mutex g_shared_uart_mutex;
std::weak_ptr<AtUart> g_shared_uart;
}  // namespace


// AtUart 构造函数实现
AtUart::AtUart(gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t dtr_pin)
    : tx_pin_(tx_pin), rx_pin_(rx_pin), dtr_pin_(dtr_pin), uart_num_(UART_NUM),
      baud_rate_(115200), initialized_(false),
      event_task_handle_(nullptr), event_queue_handle_(nullptr), event_group_handle_(nullptr) {
}

std::shared_ptr<AtUart> AtUart::GetShared(gpio_num_t tx_pin, gpio_num_t rx_pin,
                                          gpio_num_t dtr_pin) {
    std::lock_guard<std::mutex> lock(g_shared_uart_mutex);
    auto existing = g_shared_uart.lock();
    if (existing) {
        // A previous owner may have failed Initialize(); retry instead of
        // handing out an object with a null event group.
        if (!existing->IsInitialized()) {
            existing->Initialize();
        }
        return existing;
    }
    auto uart = std::make_shared<AtUart>(tx_pin, rx_pin, dtr_pin);
    uart->Initialize();
    g_shared_uart = uart;
    return uart;
}

AtUart::~AtUart() {
    if (receive_task_handle_) {
        vTaskDelete(receive_task_handle_);
        receive_task_handle_ = nullptr;
    }
    if (event_task_handle_) {
        vTaskDelete(event_task_handle_);
        event_task_handle_ = nullptr;
    }
    if (initialized_ || uart_is_driver_installed(uart_num_)) {
        uart_driver_delete(uart_num_);
        initialized_ = false;
    }
    if (event_group_handle_) {
        vEventGroupDelete(event_group_handle_);
        event_group_handle_ = nullptr;
    }
}

void AtUart::Initialize() {
    if (initialized_) {
        return;
    }
    // GetShared() only creates a new instance when no live AtUart exists, so a
    // driver left installed here is orphaned; delete it before reinstalling.
    if (uart_is_driver_installed(uart_num_)) {
        ESP_LOGW(TAG, "UART%d orphan driver, delete before reinstall",
                 static_cast<int>(uart_num_));
        uart_driver_delete(uart_num_);
    }

    event_group_handle_ = xEventGroupCreate();
    if (!event_group_handle_) {
        ESP_LOGE(TAG, "创建事件组失败");
        return;
    }

    uart_config_t uart_config = {};
    uart_config.baud_rate = baud_rate_;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.source_clk = UART_SCLK_DEFAULT;
    
    gpio_reset_pin(tx_pin_);
    gpio_reset_pin(rx_pin_);
    // LEVEL3：压过 I2S/SPI 等同级中断。921600 时硬件 FIFO 约 1.4ms 就满，
    // 默认满阈值 120 只剩约 90us，AEC 期间中断一晚，服务器下行就会被盖掉。
    esp_err_t err = uart_driver_install(uart_num_, 8192, 0, 100, &event_queue_handle_,
                                        ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        vEventGroupDelete(event_group_handle_);
        event_group_handle_ = nullptr;
        return;
    }
    ESP_ERROR_CHECK(uart_param_config(uart_num_, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(uart_num_, tx_pin_, rx_pin_, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_set_rx_full_threshold(uart_num_, 16));
    
    if (dtr_pin_ != GPIO_NUM_NC) {
        gpio_config_t config = {};
        config.pin_bit_mask = (1ULL << dtr_pin_);
        config.mode = GPIO_MODE_OUTPUT;
        config.pull_up_en = GPIO_PULLUP_DISABLE;
        config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        config.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&config);
        gpio_set_level(dtr_pin_, 0);
    }

    xTaskCreatePinnedToCore([](void* arg) {
        auto ml307_at_modem = (AtUart*)arg;
        ml307_at_modem->EventTask();
        vTaskDelete(NULL);
    }, "modem_event", 2048, this, configMAX_PRIORITIES - 1, &event_task_handle_, 0);

    xTaskCreatePinnedToCore([](void* arg) {
        auto ml307_at_modem = (AtUart*)arg;
        ml307_at_modem->ReceiveTask();
        vTaskDelete(NULL);
    }, "modem_receive", 2048 * 3, this, configMAX_PRIORITIES - 2, &receive_task_handle_, 0);
    initialized_ = true;
}

void AtUart::EventTask() {
    uart_event_t event;
    while (true) {
        if (xQueueReceive(event_queue_handle_, &event, portMAX_DELAY) == pdTRUE) {
            switch (event.type)
            {
            case UART_DATA:
                xEventGroupSetBits(event_group_handle_, AT_EVENT_DATA_AVAILABLE);
                break;
            case UART_BREAK:
                // 115200 和 921600 切换时，串口会连报几十次 Break，不是故障。
                break;
            case UART_BUFFER_FULL:
                xEventGroupSetBits(event_group_handle_, AT_EVENT_BUFFER_FULL);
                break;
            case UART_FIFO_OVF:
                xEventGroupSetBits(event_group_handle_, AT_EVENT_FIFO_OVF);
                break;
            default:
                ESP_LOGE(TAG, "unknown event type: %d", event.type);
                break;
            }
        }
    }
}

void AtUart::ReceiveTask() {
    while (true) {
        auto bits = xEventGroupWaitBits(event_group_handle_, AT_EVENT_DATA_AVAILABLE | AT_EVENT_FIFO_OVF | AT_EVENT_BUFFER_FULL, pdTRUE, pdFALSE, portMAX_DELAY);
        if (bits & AT_EVENT_DATA_AVAILABLE) {
            size_t available;
            uart_get_buffered_data_len(uart_num_, &available);
            if (available > 0) {
                // Extend rx_buffer_ and read into buffer
                rx_buffer_.resize(rx_buffer_.size() + available);
                char* rx_buffer_ptr = &rx_buffer_[rx_buffer_.size() - available];
                uart_read_bytes(uart_num_, rx_buffer_ptr, available, portMAX_DELAY);
                while (ParseResponse()) {}
            }
        }
        if (bits & (AT_EVENT_FIFO_OVF | AT_EVENT_BUFFER_FULL)) {
            const char* reason = (bits & AT_EVENT_FIFO_OVF) ? "FIFO overflow" : "Buffer full";
            while (ParseResponse()) {}
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!rx_buffer_.empty()) {
                    ESP_LOGE(TAG, "%s, drop %u-byte partial line", reason,
                             static_cast<unsigned>(rx_buffer_.size()));
                    rx_buffer_.clear();
                } else {
                    ESP_LOGE(TAG, "%s", reason);
                }
            }
            uart_flush_input(uart_num_);
        }
    }
}

bool AtUart::ParseResponse() {
    if (wait_for_response_ && rx_buffer_[0] == '>') {
        rx_buffer_.erase(0, 1);
        xEventGroupSetBits(event_group_handle_, AT_EVENT_COMMAND_DONE);
        return true;
    }

    auto end_pos = rx_buffer_.find("\r\n");
    if (end_pos == std::string::npos) {
        // FIXME: for +MHTTPURC: "ind", missing newline
        if (rx_buffer_.size() >= 16 && memcmp(rx_buffer_.c_str(), "+MHTTPURC: \"ind\"", 16) == 0) {
            // RX 满阈值是 16 字节，前缀正好一批先到，",<httpid>" 在下一批。
            // 只拿到前缀就补换行会把 httpid 丢掉，等 ID 的数字到了再处理。
            if (rx_buffer_.size() < 18 || rx_buffer_[16] != ',' ||
                !isdigit(static_cast<unsigned char>(rx_buffer_[17]))) {
                return false;
            }
            // Find the end of this line and add \r\n if missing
            auto next_plus = rx_buffer_.find("+", 1);
            if (next_plus != std::string::npos) {
                // Insert \r\n before the next + command
                rx_buffer_.insert(next_plus, "\r\n");
            } else {
                // Append \r\n at the end
                rx_buffer_.append("\r\n");
            }
            end_pos = rx_buffer_.find("\r\n");
        } else {
            return false;
        }
    }

    // Ignore empty lines
    if (end_pos == 0) {
        rx_buffer_.erase(0, 2);
        return true;
    }

    ESP_LOGD(TAG, "<< %.64s (%u bytes)", rx_buffer_.substr(0, end_pos).c_str(), end_pos);
    // print last 64 bytes before end_pos if available
    // if (end_pos > 64) {
    //     ESP_LOGI(TAG, "<< LAST: %.64s", rx_buffer_.c_str() + end_pos - 64);
    // }

    // Parse "+CME ERROR: 123,456,789"
    if (rx_buffer_[0] == '+') {
        std::string command, values;
        auto pos = rx_buffer_.find(": ");
        if (pos == std::string::npos || pos > end_pos) {
            command = rx_buffer_.substr(1, end_pos - 1);
        } else {
            command = rx_buffer_.substr(1, pos - 1);
            values = rx_buffer_.substr(pos + 2, end_pos - pos - 2);
        }
        rx_buffer_.erase(0, end_pos + 2);

        // Parse "string", int, int, ... into AtArgumentValue
        std::vector<AtArgumentValue> arguments;
        std::istringstream iss(values);
        std::string item;
        while (std::getline(iss, item, ',')) {
            const auto first = item.find_first_not_of(" \t");
            const auto last = item.find_last_not_of(" \t");
            item = first == std::string::npos ? "" : item.substr(first, last - first + 1);
            AtArgumentValue argument;
            if (item.size() >= 2 && item.front() == '"' && item.back() == '"') {
                argument.type = AtArgumentValue::Type::String;
                argument.string_value = item.substr(1, item.size() - 2);
            } else {
                char* end = nullptr;
                const double numeric = std::strtod(item.c_str(), &end);
                const bool is_numeric = end != item.c_str() && end != nullptr && *end == '\0' &&
                                        std::isfinite(numeric);
                const bool is_integer = is_numeric &&
                    item.find_first_of(".eE") == std::string::npos &&
                    numeric >= std::numeric_limits<int>::min() &&
                    numeric <= std::numeric_limits<int>::max();
                if (is_integer) {
                    argument.type = AtArgumentValue::Type::Int;
                    argument.int_value = static_cast<int>(numeric);
                    argument.string_value = item;
                } else if (is_numeric) {
                    argument.type = AtArgumentValue::Type::Double;
                    argument.double_value = numeric;
                } else {
                    argument.type = AtArgumentValue::Type::String;
                    argument.string_value = std::move(item);
                }
            }
            arguments.push_back(argument);
        }

        HandleUrc(command, arguments);
        return true;
    } else if (rx_buffer_.size() >= 4 && rx_buffer_[0] == 'O' && rx_buffer_[1] == 'K' && rx_buffer_[2] == '\r' && rx_buffer_[3] == '\n') {
        rx_buffer_.erase(0, 4);
        xEventGroupSetBits(event_group_handle_, AT_EVENT_COMMAND_DONE);
        return true;
    } else if (rx_buffer_.size() >= 7 && rx_buffer_[0] == 'E' && rx_buffer_[1] == 'R' && rx_buffer_[2] == 'R' && rx_buffer_[3] == 'O' && rx_buffer_[4] == 'R' && rx_buffer_[5] == '\r' && rx_buffer_[6] == '\n') {
        rx_buffer_.erase(0, 7);
        xEventGroupSetBits(event_group_handle_, AT_EVENT_COMMAND_ERROR);
        return true;
    } else {
        std::lock_guard<std::mutex> lock(mutex_);
        response_ = rx_buffer_.substr(0, end_pos);
        rx_buffer_.erase(0, end_pos + 2);
        return true;
    }
    return false;
}

void AtUart::HandleCommand(const char* command) {
    // 这个函数现在主要用于向后兼容，大部分处理逻辑已经移到 ParseLine 中
    if (wait_for_response_) {
        response_.append(command);
        response_.append("\r\n");
    }
}

void AtUart::HandleUrc(const std::string& command, const std::vector<AtArgumentValue>& arguments) {
    if (command == "CME ERROR") {
        cme_error_code_ = arguments[0].int_value;
        xEventGroupSetBits(event_group_handle_, AT_EVENT_COMMAND_ERROR);
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& callback : urc_callbacks_) {
        callback(command, arguments);
    }
}

bool AtUart::ProbeAt(int baud, int timeout_ms) {
    if (baud <= 0) {
        return false;
    }
    uart_set_baudrate(uart_num_, baud);
    baud_rate_ = baud;
    uart_flush(uart_num_);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        rx_buffer_.clear();
        response_.clear();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    return SendCommand("AT", timeout_ms);
}

bool AtUart::DetectBaudRate() {
    int baud_rates[] = {921600, 115200};
    constexpr int kMaxRounds = 4;
    for (int round = 0; round < kMaxRounds; ++round) {
        ESP_LOGI(TAG, "Detecting baud rate... round=%d/%d", round + 1, kMaxRounds);
        for (int rate : baud_rates) {
            if (ProbeAt(rate, 300)) {
                ESP_LOGI(TAG, "Detected baud rate: %d", rate);
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    ESP_LOGE(TAG, "Baud rate detect failed after %d rounds", kMaxRounds);
    return false;
}

int AtUart::NextLowerFixedBaud(int baud) {
    // 921600 失败后直接回到稳定的 115200，不尝试中间波特率。
    return baud > 115200 ? 115200 : 0;
}

bool AtUart::TrySetIpr(int target_baud) {
    if (target_baud <= 0) {
        return false;
    }
    if (target_baud == baud_rate_) {
        for (int i = 0; i < 3; ++i) {
            if (ProbeAt(target_baud, 300)) {
                return true;
            }
        }
        return false;
    }

    ESP_LOGI(TAG, "AT+IPR=%d (from %d)", target_baud, baud_rate_);
    if (!SendCommand(std::string("AT+IPR=") + std::to_string(target_baud), 2000)) {
        ESP_LOGW(TAG, "AT+IPR=%d rejected", target_baud);
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    for (int i = 0; i < 5; ++i) {
        if (ProbeAt(target_baud, 300)) {
            return true;
        }
    }
    ESP_LOGW(TAG, "AT after IPR=%d not OK", target_baud);
    return false;
}

bool AtUart::Connect115200ThenSetBaud(int runtime_baud) {
    const int prefer = runtime_baud > 0 ? runtime_baud : 115200;
    ESP_LOGI(TAG, "Connect modem, wake at 115200 then target %d", prefer);

    // sleepmode 2 只在 <=115200 唤醒，而且会吃掉开头几个字节。
    // 每次只发一个很短的 AT 再 flush，模块永远醒不来；接着改敲 921600
    // 会把还在睡的串口状态机打假死，直到断电。
    uart_set_baudrate(uart_num_, 115200);
    baud_rate_ = 115200;
    ESP_LOGI(TAG, "Wake ML307 at 115200 for 1s before any other baud");
    const char kWake[] = "AT\r\n";
    for (int i = 0; i < 25; ++i) {
        uart_write_bytes(uart_num_, kWake, sizeof(kWake) - 1);
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    vTaskDelay(pdMS_TO_TICKS(200));
    uart_flush_input(uart_num_);

    bool linked = false;
    for (int i = 0; i < 8 && !linked; ++i) {
        if (ProbeAt(115200, 800)) {
            linked = true;
            ESP_LOGI(TAG, "Linked at 115200");
            break;
        }
    }
    if (!linked) {
        const int first_try[] = {prefer, 115200};
        for (int baud : first_try) {
            for (int i = 0; i < 8 && !linked; ++i) {
                if (ProbeAt(baud, 300)) {
                    linked = true;
                    ESP_LOGI(TAG, "Linked at %d", baud);
                    break;
                }
            }
            if (linked) {
                break;
            }
        }
    }
    if (!linked) {
        ESP_LOGW(TAG, "Preferred baud failed, full scan");
        if (!DetectBaudRate()) {
            ESP_LOGE(TAG, "Failed to talk to modem at any baud");
            return false;
        }
    }

    int want = runtime_baud > 0 ? runtime_baud : baud_rate_;
    while (want > 0) {
        if (TrySetIpr(want)) {
            ESP_LOGI(TAG, "Modem runtime baud %d ready", baud_rate_);
            return true;
        }
        int down = NextLowerFixedBaud(want);
        if (down <= 0) {
            break;
        }
        ESP_LOGW(TAG, "Baud %d unavailable, drop to %d", want, down);
        want = down;
    }

    if (DetectBaudRate()) {
        ESP_LOGW(TAG, "Keep recovered baud %d", baud_rate_);
        return true;
    }
    ESP_LOGE(TAG, "Failed to lock a working baud");
    return false;
}

void AtUart::ApplyHostBaudRate(int baud) {
    if (!initialized_ || baud <= 0) {
        return;
    }
    uart_set_baudrate(uart_num_, baud);
    baud_rate_ = baud;
    uart_flush(uart_num_);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        rx_buffer_.clear();
        response_.clear();
    }
}

bool AtUart::SetBaudRate(int new_baud_rate) {
    // 模组醒着时直接在当前波特率改 IPR。先按 115200 唤醒会对不上，白等近 10 秒再全量扫描。
    if (initialized_ && baud_rate_ > 0 && ProbeAt(baud_rate_, 300) && TrySetIpr(new_baud_rate)) {
        ESP_LOGI(TAG, "Modem runtime baud %d ready", baud_rate_);
        return true;
    }
    return Connect115200ThenSetBaud(new_baud_rate);
}

bool AtUart::SendData(const char* data, size_t length) {
    if (!initialized_) {
        ESP_LOGE(TAG, "UART未初始化");
        return false;
    }
    
    int ret = uart_write_bytes(uart_num_, data, length);
    if (ret < 0) {
        ESP_LOGE(TAG, "uart_write_bytes failed: %d", ret);
        return false;
    }
    return true;
}

bool AtUart::SendCommandWithDataLocked(const std::string& command, size_t timeout_ms,
                                       bool add_crlf, const char* data, size_t data_length) {
    ESP_LOGD(TAG, ">> %.64s (%u bytes)", command.data(), command.length());

    if (!initialized_ || event_group_handle_ == nullptr) {
        ESP_LOGE(TAG, "AT UART not initialized, drop command");
        return false;
    }

    xEventGroupClearBits(event_group_handle_, AT_EVENT_COMMAND_DONE | AT_EVENT_COMMAND_ERROR);
    wait_for_response_ = true;
    cme_error_code_ = 0;
    response_.clear();

    if (add_crlf) {
        if (!SendData((command + "\r\n").data(), command.length() + 2)) {
            return false;
        }
    } else {
        if (!SendData(command.data(), command.length())) {
            return false;
        }
    }
    if (timeout_ms > 0) {
        auto bits = xEventGroupWaitBits(event_group_handle_, AT_EVENT_COMMAND_DONE | AT_EVENT_COMMAND_ERROR, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms));
        wait_for_response_ = false;
        if (!(bits & AT_EVENT_COMMAND_DONE)) {
            return false;
        }
    } else {
        wait_for_response_ = false;
    }

    if (data && data_length > 0) {
        wait_for_response_ = true;
        if (!SendData(data, data_length)) {
            return false;
        }
        auto bits = xEventGroupWaitBits(event_group_handle_, AT_EVENT_COMMAND_DONE | AT_EVENT_COMMAND_ERROR, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms));
        wait_for_response_ = false;
        if (!(bits & AT_EVENT_COMMAND_DONE)) {
            return false;
        }
    }
    return true;
}

void AtUart::SetUartSleepArmed(bool armed) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    uart_sleep_armed_ = armed;
}

void AtUart::WakeIfUartSleepingLocked() {
    if (!uart_sleep_armed_) {
        return;
    }
    // 休眠中的第一拍常常被丢掉，连发两次 AT 把模组叫起来。
    SendCommandWithDataLocked("AT", 150, true, nullptr, 0);
    SendCommandWithDataLocked("AT", 300, true, nullptr, 0);
}

bool AtUart::SendCommandWithData(const std::string& command, size_t timeout_ms, bool add_crlf, const char* data, size_t data_length) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (command != "AT") {
        WakeIfUartSleepingLocked();
    }
    return SendCommandWithDataLocked(command, timeout_ms, add_crlf, data, data_length);
}

bool AtUart::SendCommand(const std::string& command, size_t timeout_ms, bool add_crlf) {
    return SendCommandWithData(command, timeout_ms, add_crlf, nullptr, 0);
}

bool AtUart::SendCommandAndWaitUrc(const std::string& command,
                                   const std::string& urc_command,
                                   std::vector<AtArgumentValue>& arguments,
                                   size_t command_timeout_ms,
                                   size_t urc_timeout_ms,
                                   int* cme_error_code,
                                   std::function<bool()> cancel_wait) {
    if (!initialized_ || urc_command.empty()) {
        return false;
    }

    std::lock_guard<std::mutex> transaction_lock(command_mutex_);
    EventGroupHandle_t urc_event = xEventGroupCreate();
    if (urc_event == nullptr) {
        return false;
    }

    std::vector<AtArgumentValue> received_arguments;
    auto callback = RegisterUrcCallback(
        [&urc_command, &received_arguments, urc_event](
            const std::string& received_command,
            const std::vector<AtArgumentValue>& received) {
            if (received_command == urc_command) {
                received_arguments = received;
                xEventGroupSetBits(urc_event, BIT0);
            }
        });

    WakeIfUartSleepingLocked();
    const bool command_ok =
        SendCommandWithDataLocked(command, command_timeout_ms, true, nullptr, 0);
    if (cme_error_code != nullptr) {
        *cme_error_code = cme_error_code_;
    }

    bool urc_received = false;
    if (command_ok) {
        const TickType_t start = xTaskGetTickCount();
        const TickType_t timeout_ticks = pdMS_TO_TICKS(urc_timeout_ms);
        while (!cancel_wait || !cancel_wait()) {
            const TickType_t elapsed = xTaskGetTickCount() - start;
            if (elapsed >= timeout_ticks) {
                break;
            }
            const TickType_t remaining = timeout_ticks - elapsed;
            const TickType_t slice = std::min(remaining, pdMS_TO_TICKS(100));
            const EventBits_t bits = xEventGroupWaitBits(
                urc_event, BIT0, pdTRUE, pdFALSE, slice);
            if (bits & BIT0) {
                urc_received = true;
                break;
            }
        }
    }

    UnregisterUrcCallback(callback);
    vEventGroupDelete(urc_event);
    if (urc_received) {
        arguments = std::move(received_arguments);
    }
    return command_ok && urc_received;
}

std::list<UrcCallback>::iterator AtUart::RegisterUrcCallback(UrcCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    return urc_callbacks_.insert(urc_callbacks_.end(), callback);
}

void AtUart::UnregisterUrcCallback(std::list<UrcCallback>::iterator iterator) {
    std::lock_guard<std::mutex> lock(mutex_);
    urc_callbacks_.erase(iterator);
}

void AtUart::SetDtrPin(bool high) {
    if (dtr_pin_ != GPIO_NUM_NC) {
        ESP_LOGD(TAG, "Set DTR pin %d to %d", dtr_pin_, high ? 1 : 0);
        gpio_set_level(dtr_pin_, high ? 1 : 0);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static const char hex_chars[] = "0123456789ABCDEF";
// 辅助函数，将单个十六进制字符转换为对应的数值
inline uint8_t CharToHex(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return 0;  // 对于无效输入，返回0
}

void AtUart::EncodeHexAppend(std::string& dest, const char* data, size_t length) {
    dest.reserve(dest.size() + length * 2 + 4);  // 预分配空间，多分配4个字节用于\r\n\0
    for (size_t i = 0; i < length; i++) {
        dest.push_back(hex_chars[(data[i] & 0xF0) >> 4]);
        dest.push_back(hex_chars[data[i] & 0x0F]);
    }
}

void AtUart::DecodeHexAppend(std::string& dest, const char* data, size_t length) {
    dest.reserve(dest.size() + length / 2 + 4);  // 预分配空间，多分配4个字节用于\r\n\0
    for (size_t i = 0; i < length; i += 2) {
        char byte = (CharToHex(data[i]) << 4) | CharToHex(data[i + 1]);
        dest.push_back(byte);
    }
}

std::string AtUart::EncodeHex(const std::string& data) {
    std::string encoded;
    EncodeHexAppend(encoded, data.c_str(), data.size());
    return encoded;
}

std::string AtUart::DecodeHex(const std::string& data) {
    std::string decoded;
    DecodeHexAppend(decoded, data.c_str(), data.size());
    return decoded;
}