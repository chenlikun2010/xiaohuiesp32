#include "ml307_at_modem.h"
#include <esp_log.h>
#include <esp_err.h>
#include <cassert>
#include <sstream>
#include <iomanip>
#include <cstring>
#include "ml307_tcp.h"
#include "ml307_ssl.h"
#include "ml307_http.h"
#include "ml307_udp.h"
#include "ml307_mqtt.h"
#include "web_socket.h"

#define TAG "Ml307AtModem"


Ml307AtModem::Ml307AtModem(std::shared_ptr<AtUart> at_uart) : AtModem(at_uart) {
    // 子类特定的初始化在这里
    // Reset HTTP instances
    ResetConnections();
}

void Ml307AtModem::ResetConnections() {
    at_uart_->SendCommand("AT+MHTTPDEL=0");
    at_uart_->SendCommand("AT+MHTTPDEL=1");
    at_uart_->SendCommand("AT+MHTTPDEL=2");
    at_uart_->SendCommand("AT+MHTTPDEL=3");
}

void Ml307AtModem::HandleUrc(const std::string& command, const std::vector<AtArgumentValue>& arguments) {
    // Handle Common URC
    AtModem::HandleUrc(command, arguments);
    // Handle ML307 URC
    if (command == "MIPCALL" && arguments.size() >= 3) {
        if (arguments[1].int_value == 1) {
            auto ip = arguments[2].string_value;
            ESP_LOGI(TAG, "PDP Context %d IP: %s", arguments[0].int_value, ip.c_str());
            network_ready_ = true;
            xEventGroupSetBits(event_group_handle_, AT_EVENT_NETWORK_READY);
        }
    } else if (command == "MATREADY") {
        if (network_ready_) {
            network_ready_ = false;
            if (on_network_state_changed_) {
                on_network_state_changed_(false);
            }
        }
    }
}

void Ml307AtModem::Reboot() {
    at_uart_->SendCommand("AT+MREBOOT=0");
}

bool Ml307AtModem::SetSleepMode(bool enable, int delay_seconds) {
    // 休眠后 921600 唤不醒，必须走基类的降速/多次唤醒/恢复波特率流程。
    return AtModem::SetSleepMode(enable, delay_seconds);
}

NetworkStatus Ml307AtModem::WaitForNetworkReady(int timeout_ms) {
    NetworkStatus status = AtModem::WaitForNetworkReady(timeout_ms);
    if (status == NetworkStatus::Ready) {
        // Clear the CEREG-ready bit; MIPCALL URC will set it again when IP is up.
        xEventGroupClearBits(event_group_handle_, AT_EVENT_NETWORK_READY);

        // Query first; if not dialed, activate default PDP (cid=1).
        at_uart_->SendCommand("AT+MIPCALL?");
        auto bits = xEventGroupWaitBits(event_group_handle_, AT_EVENT_NETWORK_READY,
                                        pdFALSE, pdTRUE, pdMS_TO_TICKS(200));
        if (!(bits & AT_EVENT_NETWORK_READY)) {
            ESP_LOGI(TAG, "Activating PDP with AT+CGDCONT then AT+MIPCALL=1,1");
            at_uart_->SendCommand("AT+CGDCONT=1,\"IPV4V6\",\"cmnet\"", 5000);
            at_uart_->SendCommand("AT+MIPCALL=1,1", 15000);
        }

        int delay_ms = 10;
        for (int i = 0; i < 10; i++) {
            at_uart_->SendCommand("AT+MIPCALL?");
            bits = xEventGroupWaitBits(event_group_handle_, AT_EVENT_NETWORK_READY,
                                       pdFALSE, pdTRUE, pdMS_TO_TICKS(delay_ms));
            if (bits & AT_EVENT_NETWORK_READY) {
                network_ready_ = true;
                return NetworkStatus::Ready;
            }
            delay_ms = std::min(delay_ms * 2, 1000);
        }
        ESP_LOGE(TAG, "Network registered but no IP address (MIPCALL)");
        // Keep CEREG-level readiness so later MIPCALL URC can still complete.
        network_ready_ = true;
    }
    return status;
}

std::unique_ptr<Http> Ml307AtModem::CreateHttp(int connect_id) {
    (void)connect_id;
    ESP_LOGI(TAG, "CreateHttp via ML307 HTTPS (AT+MHTTPCREATE)");
    return std::make_unique<Ml307Http>(at_uart_);
}

std::unique_ptr<Tcp> Ml307AtModem::CreateTcp(int connect_id) {
    assert(connect_id >= 0);
    return std::make_unique<Ml307Tcp>(at_uart_, connect_id);
}

std::unique_ptr<Tcp> Ml307AtModem::CreateSsl(int connect_id) {
    assert(connect_id >= 0);
    ESP_LOGI(TAG, "CreateSsl via ML307 SSL (id=%d)", connect_id);
    return std::make_unique<Ml307Ssl>(at_uart_, connect_id);
}

std::unique_ptr<Udp> Ml307AtModem::CreateUdp(int connect_id) {
    assert(connect_id >= 0);
    return std::make_unique<Ml307Udp>(at_uart_, connect_id);
}

std::unique_ptr<Mqtt> Ml307AtModem::CreateMqtt(int connect_id) {
    assert(connect_id >= 0);
    return std::make_unique<Ml307Mqtt>(at_uart_, connect_id);
}

std::unique_ptr<WebSocket> Ml307AtModem::CreateWebSocket(int connect_id) {
    assert(connect_id >= 0);
    return std::make_unique<WebSocket>(this, connect_id);
}
