#include "ml307_ssl.h"
#include <esp_log.h>

static const char *TAG = "Ml307Ssl";

Ml307Ssl::Ml307Ssl(std::shared_ptr<AtUart> at_uart, int tcp_id) : Ml307Tcp(at_uart, tcp_id) {
}

bool Ml307Ssl::ConfigureSsl(const std::string& host, int port) {
    (void)port;
    at_uart_->SendCommand("AT+MSSLCFG=\"auth\",0,0");
    at_uart_->SendCommand("AT+MSSLCFG=\"ignorelocaltime\",0,1");
    at_uart_->SendCommand("AT+MSSLCFG=\"version\",0,3");
    at_uart_->SendCommand("AT+MSSLCFG=\"negotime\",0,120");
    at_uart_->SendCommand("AT+MSSLCFG=\"sni\",0,1");
    if (!host.empty()) {
        at_uart_->SendCommand(std::string("AT+MSSLCFG=\"sni\",0,\"") + host + "\"");
    }
    std::string command = "AT+MIPCFG=\"ssl\"," + std::to_string(tcp_id_) + ",1,0";
    if (!at_uart_->SendCommand(command)) {
        ESP_LOGE(TAG, "Failed to set SSL configuration");
        return false;
    }
    return true;
} 