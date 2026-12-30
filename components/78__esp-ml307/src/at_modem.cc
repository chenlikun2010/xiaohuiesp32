#include "at_modem.h"
#include "ml307/ml307_at_modem.h"
#include "ec801e/ec801e_at_modem.h"
#include <esp_log.h>
#include <esp_err.h>
#include <sstream>
#include <iomanip>
#include <cstring>

static const char* TAG = "AtModem";

std::unique_ptr<AtModem> AtModem::Detect(gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t dtr_pin, int baud_rate) {
    auto uart = AtUart::GetShared(tx_pin, rx_pin, dtr_pin);
    if (!uart || !uart->IsInitialized()) {
        ESP_LOGE(TAG, "Failed to initialize shared AT UART");
        return nullptr;
    }

    if (!uart->SetBaudRate(baud_rate)) {
        return nullptr;
    }

    if (!uart->SendCommand("AT+CGMR", 3000)) {
        ESP_LOGE(TAG, "Failed to send AT+CGMR command");
        return nullptr;
    }

    std::string response = uart->GetResponse();
    ESP_LOGI(TAG, "Detected modem: %s", response.c_str());

    if (response.find("EC801E") == 0) {
        return std::make_unique<Ec801EAtModem>(uart);
    } else if (response.find("NT26K") == 0) {
        return std::make_unique<Ec801EAtModem>(uart);
    } else if (response.find("ML307") == 0) {
        return std::make_unique<Ml307AtModem>(uart);
    } else {
        ESP_LOGE(TAG, "Unrecognized modem type: %s, use ML307 AtModem as default", response.c_str());
        return std::make_unique<Ml307AtModem>(uart);
    }
}

AtModem::AtModem(std::shared_ptr<AtUart> at_uart) : at_uart_(at_uart) {
    event_group_handle_ = xEventGroupCreate();
    urc_callback_it_ = at_uart_->RegisterUrcCallback(
        [this](const std::string& command, const std::vector<AtArgumentValue>& arguments) {
            HandleUrc(command, arguments);
        });
    urc_callback_registered_ = true;
}

AtModem::~AtModem() {
    // The shared AtUart may outlive this modem (HTTP/MQTT still hold refs).
    // Never leave a callback pointing at freed memory.
    if (at_uart_ && urc_callback_registered_) {
        at_uart_->UnregisterUrcCallback(urc_callback_it_);
        urc_callback_registered_ = false;
    }
    if (event_group_handle_) {
        vEventGroupDelete(event_group_handle_);
        event_group_handle_ = nullptr;
    }
}

void AtModem::OnNetworkStateChanged(std::function<void(bool network_ready)> callback) {
    on_network_state_changed_ = callback;
}

void AtModem::Reboot() {
}

void AtModem::SetFlightMode(bool enable) {
    if (enable) {
        at_uart_->SendCommand("AT+CFUN=4"); // flight mode
        at_uart_->SetDtrPin(enable);
        network_ready_ = false;
    } else {
        at_uart_->SetDtrPin(enable);
        at_uart_->SendCommand("AT+CFUN=1"); // normal mode
    }
}

bool AtModem::SetSleepMode(bool enable, int delay_seconds) {
    if (!at_uart_ || !at_uart_->IsInitialized()) {
        return false;
    }
    if (enable) {
        if (delay_seconds < 1) {
            delay_seconds = 1;
        } else if (delay_seconds > 100) {
            delay_seconds = 100;
        }
        // 休眠后只有 <=115200 的串口数据能唤醒。先降速再打开休眠。
        const int previous = at_uart_->GetBaudRate();
        if (previous > 115200 && !at_uart_->SetBaudRate(115200)) {
            ESP_LOGW(TAG, "ML307 cannot drop baud before sleep");
            return false;
        }
        const std::string cmd = "AT+MLPMCFG=\"sleepmode\",2," + std::to_string(delay_seconds);
        const bool ok = at_uart_->SendCommand(cmd, 2000);
        ESP_LOGI(TAG, "%s => %s | %s", cmd.c_str(), ok ? "OK" : "FAIL", at_uart_->GetResponse().c_str());
        if (!ok) {
            if (previous > 115200) {
                at_uart_->SetBaudRate(previous);
            }
            return false;
        }
        runtime_baud_before_sleep_ = previous > 0 ? previous : 921600;
        at_uart_->SetUartSleepArmed(true);
        return true;
    }

    at_uart_->SetUartSleepArmed(false);
    bool awake = false;
    for (int i = 0; i < 6 && !awake; ++i) {
        awake = at_uart_->SendCommand("AT", 250);
    }
    const bool ok = at_uart_->SendCommand("AT+MLPMCFG=\"sleepmode\",0,0", 2000);
    ESP_LOGI(TAG, "ML307 wake %s, sleepmode 0 => %s | %s",
             awake ? "OK" : "FAIL", ok ? "OK" : "FAIL", at_uart_->GetResponse().c_str());
    if (!awake || !ok) {
        // 模组可能还在睡，保持 115200 且每条命令前先唤醒，下次还有机会关掉休眠。
        at_uart_->SetUartSleepArmed(true);
        return false;
    }
    // ML307C 出厂自适应，固定 115200。没有另存过更高波特率时不要再改成 921600。
    const int restore = runtime_baud_before_sleep_ > 0
        ? runtime_baud_before_sleep_
        : at_uart_->GetBaudRate();
    if (restore > 0 && at_uart_->GetBaudRate() != restore && !at_uart_->SetBaudRate(restore)) {
        ESP_LOGW(TAG, "ML307 stay at %d after wake", at_uart_->GetBaudRate());
    }
    return awake && ok;
}

NetworkStatus AtModem::WaitForNetworkReady(int timeout_ms) {
    ESP_LOGI(TAG, "Waiting for network ready...");
    network_ready_ = false;
    cereg_state_ = CeregState{};
    xEventGroupClearBits(event_group_handle_, AT_EVENT_NETWORK_READY | AT_EVENT_NETWORK_ERROR);
    
    // 检查 SIM 卡是否准备好
    for (int i = 0; i < 10; i++) {
        if (at_uart_->SendCommand("AT+CPIN?")) {
            pin_ready_ = true;
            ESP_LOGI(TAG, "CPIN response: %s", at_uart_->GetResponse().c_str());
            break;
        }
        if (at_uart_->GetCmeErrorCode() == 10) {
            pin_ready_ = false;
            return NetworkStatus::ErrorInsertPin;
        }
        ESP_LOGW(TAG, "CPIN not ready yet, retry %d/10 cme=%d", i + 1, at_uart_->GetCmeErrorCode());
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // ML307C：+MATREADY 之后至少隔 2 秒才能发 CFUN，否则驻网初始化失败。
    vTaskDelay(pdMS_TO_TICKS(2000));
    // Ensure full functionality; CEREG=0 with good CSQ often means stack not searching.
    if (at_uart_->SendCommand("AT+CFUN?", 3000)) {
        ESP_LOGI(TAG, "CFUN response: %s", at_uart_->GetResponse().c_str());
    }
    at_uart_->SendCommand("AT+CFUN=1", 15000);

    // 检查网络注册状态（开启 URC，并轮询，避免只靠单次查询/漏掉 URC）
    if (!at_uart_->SendCommand("AT+CEREG=2")) {
        return NetworkStatus::Error;
    }
    if (!at_uart_->SendCommand("AT+CEREG?")) {
        return NetworkStatus::Error;
    }
    if (network_ready_) {
        return NetworkStatus::Ready;
    }

    const TickType_t deadline =
        (timeout_ms > 0) ? (xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms)) : portMAX_DELAY;
    while (true) {
        TickType_t now = xTaskGetTickCount();
        if (timeout_ms > 0 && now >= deadline) {
            break;
        }
        TickType_t slice = pdMS_TO_TICKS(2000);
        if (timeout_ms > 0) {
            TickType_t remain = deadline - now;
            if (remain < slice) {
                slice = remain;
            }
        }
        auto bits = xEventGroupWaitBits(event_group_handle_,
                                        AT_EVENT_NETWORK_READY | AT_EVENT_NETWORK_ERROR,
                                        pdTRUE, pdFALSE, slice);
        if (bits & AT_EVENT_NETWORK_READY) {
            return NetworkStatus::Ready;
        }
        if (bits & AT_EVENT_NETWORK_ERROR) {
            if (cereg_state_.stat == 3) {
                return NetworkStatus::ErrorRegistrationDenied;
            } else if (!pin_ready_) {
                return NetworkStatus::ErrorInsertPin;
            }
            return NetworkStatus::Error;
        }
        // Poll registration / signal while waiting for URC
        at_uart_->SendCommand("AT+CEREG?");
        at_uart_->SendCommand("AT+CSQ", 100);
        if (network_ready_) {
            return NetworkStatus::Ready;
        }
        ESP_LOGI(TAG, "Still registering... cereg=%d csq=%d", cereg_state_.stat, csq_);
    }
    return NetworkStatus::ErrorTimeout;
}

std::string AtModem::GetImei() {
    if (!imei_.empty()) {
        return imei_;
    }
    at_uart_->SendCommand("AT+CGSN=1");
    return imei_;
}

std::string AtModem::GetIccid() {
    if (!iccid_.empty()) {
        return iccid_;
    }
    // ML307C 读卡号是 AT+MCCID。旧模块仍是 AT+ICCID。
    if (!at_uart_->SendCommand("AT+MCCID", 3000)) {
        at_uart_->SendCommand("AT+ICCID", 3000);
    }
    return iccid_;
}

std::string AtModem::GetModuleRevision() {
    if (!module_revision_.empty()) {
        return module_revision_;
    }
    if (at_uart_->SendCommand("AT+CGMR")) {
        module_revision_ = at_uart_->GetResponse();
    }
    return module_revision_;
}

std::string AtModem::GetCarrierName() {
    at_uart_->SendCommand("AT+COPS?");
    return carrier_name_;
}

int AtModem::GetCsq() {
    at_uart_->SendCommand("AT+CSQ", 10);
    return csq_;
}

CeregState AtModem::GetRegistrationState() {
    at_uart_->SendCommand("AT+CEREG?");
    return cereg_state_;
}

void AtModem::HandleUrc(const std::string& command, const std::vector<AtArgumentValue>& arguments) {
    if (command == "CGSN" && arguments.size() >= 1) {
        imei_ = arguments[0].string_value;
    } else if ((command == "ICCID" || command == "MCCID") && arguments.size() >= 1) {
        iccid_ = arguments[0].string_value;
    } else if (command == "COPS" && arguments.size() >= 4) {
        carrier_name_ = arguments[2].string_value;
    } else if (command == "CSQ" && arguments.size() >= 1) {
        csq_ = arguments[0].int_value;
    } else if (command == "CEREG" && arguments.size() >= 1) {
        // URC: +CEREG: <stat>[,tac,ci,AcT]
        // Query: +CEREG: <n>,<stat>[,tac,ci,AcT]
        cereg_state_ = CeregState{};
        if (arguments.size() == 1) {
            cereg_state_.stat = arguments[0].int_value;
        } else {
            int state_index = arguments[1].type == AtArgumentValue::Type::Int ? 1 : 0;
            cereg_state_.stat = arguments[state_index].int_value;
            if (arguments.size() >= state_index + 2) {
                cereg_state_.tac = arguments[state_index + 1].string_value;
                cereg_state_.ci = arguments[state_index + 2].string_value;
                if (arguments.size() >= state_index + 4) {
                    cereg_state_.AcT = arguments[state_index + 3].int_value;
                }
            }
        }

        ESP_LOGI(TAG, "CEREG stat=%d tac=%s ci=%s",
                 cereg_state_.stat, cereg_state_.tac.c_str(), cereg_state_.ci.c_str());

        bool new_network_ready = cereg_state_.stat == 1 || cereg_state_.stat == 5;
        if (new_network_ready != network_ready_) {
            network_ready_ = new_network_ready;
            if (on_network_state_changed_) {
                on_network_state_changed_(new_network_ready);
            }
        }
        if (new_network_ready) {
            xEventGroupSetBits(event_group_handle_, AT_EVENT_NETWORK_READY);
        } else if (cereg_state_.stat == 3) {
            xEventGroupSetBits(event_group_handle_, AT_EVENT_NETWORK_ERROR);
        }
    } else if (command == "CPIN" && arguments.size() >= 1) {
        if (arguments[0].string_value == "READY") {
            pin_ready_ = true;
        } else {
            pin_ready_ = false;
        }
    }
}
