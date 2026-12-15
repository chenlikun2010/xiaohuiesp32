#include "blufi_config_service.h"

#include "ssid_manager.h"
#include "board.h"
#include "display.h"
#include <atomic>
#include <cstring>
#include <vector>

#include <esp_blufi.h>
#include <esp_blufi_api.h>
#include <esp_bt.h>
#include <esp_event.h>
#include <esp_log.h>
#include <esp_netif.h>
#include <esp_nimble_hci.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <host/ble_hs.h>
#include <host/ble_store.h>
#include <host/util/util.h>
#include <nimble/nimble_port.h>
#include <nimble/nimble_port_freertos.h>
#include <services/gap/ble_svc_gap.h>
#include <services/gatt/ble_svc_gatt.h>

/**
 * @brief 初始化 NimBLE 的键值存储模板。
 *
 * 该函数由 NimBLE 的 C 模块导出，这里必须使用 C 链接约定声明，
 * 否则 C++ 会按本地符号名去链接，导致链接阶段找不到实现。
 */
extern "C" void ble_store_config_init(void);

enum WifiBleStatus {
    kWifiBleStatusDisconnected,
    kWifiBleStatusConnecting,
    kWifiBleStatusConnected,
    kWifiBleStatusGotIp,
};

/**
 * @brief BLUFI 配网服务的内部状态。
 *
 * 这里必须放在全局作用域下定义 `BlufiConfigService::Impl`，
 * 不能放进匿名命名空间，否则不属于 `BlufiConfigService` 的封闭作用域，
 * 编译器会把它当成一个未完成类型，后续所有成员访问都会报错。
 */
struct BlufiConfigService::Impl {
    EventGroupHandle_t event_group = nullptr;
    esp_netif_t* wifi_netif = nullptr;
    esp_event_handler_instance_t wifi_event_instance = nullptr;
    esp_event_handler_instance_t ip_event_instance = nullptr;
    std::string pending_ssid;
    std::string pending_password;
    std::string device_name;
    bool ble_connected = false;
    bool wifi_initialized = false;
    bool blufi_initialized = false;
    bool bt_controller_initialized = false;
    bool bt_controller_enabled = false;
    bool nimble_initialized = false;
    bool nimble_enabled = false;
    bool wifi_connect_attempted = false;
    std::atomic<bool> advertising_requested{false};
    std::atomic<bool> restart_scheduled{false};
    std::atomic<bool> provision_succeeded{false};
    std::atomic<bool> stopping{false};
    WifiBleStatus wifi_status = kWifiBleStatusDisconnected;
    uint8_t reconnect_count = 0;
};

namespace {

static const char* TAG = "BlufiConfigService";
static const int kMaxReconnectCount = 5;
static const EventBits_t kWifiConnectedBit = BIT0;

static BlufiConfigService* g_active_service = nullptr;

static void UpdateWifiStatus(BlufiConfigService::Impl* impl, WifiBleStatus status) {
    impl->wifi_status = status;
}

/**
 * @brief 蓝牙配网成功后的延迟重启任务。
 *
 * 配网成功后不能立刻在事件回调里重启，否则成功通知还没来得及发给小程序，
 * 手机侧就会看到连接直接断开。这里延迟一小段时间，先停止配网服务，再重启设备。
 */
static void RestartAfterProvisionTask(void* arg) {
    auto* service = static_cast<BlufiConfigService*>(arg);

    // 先给 BLUFI 成功通知留出发送时间
    vTaskDelay(pdMS_TO_TICKS(800));

    if (service != nullptr) {
        service->Stop();
    }

    // 再补一个很短的收尾等待，避免底层资源还没完全释放就重启
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

static void SendWifiStatusToPhone(BlufiConfigService::Impl* impl) {
    if (!impl->ble_connected) {
        return;
    }

    wifi_mode_t mode = WIFI_MODE_NULL;
    esp_wifi_get_mode(&mode);

    if (impl->wifi_status == kWifiBleStatusGotIp) {
        wifi_config_t wifi_config = {};
        esp_blufi_extra_info_t info = {};
        if (esp_wifi_get_config(WIFI_IF_STA, &wifi_config) == ESP_OK) {
            info.sta_ssid = wifi_config.sta.ssid;
            info.sta_ssid_len = strlen(reinterpret_cast<const char*>(wifi_config.sta.ssid));
        }
        esp_blufi_send_wifi_conn_report(mode, ESP_BLUFI_STA_CONN_SUCCESS, 0, &info);
    } else if (impl->wifi_status == kWifiBleStatusConnecting) {
        esp_blufi_send_wifi_conn_report(mode, ESP_BLUFI_STA_CONNECTING, 0, nullptr);
    } else if (impl->wifi_status == kWifiBleStatusConnected) {
        // Associated but DHCP not finished yet.
        esp_blufi_send_wifi_conn_report(mode, ESP_BLUFI_STA_NO_IP, 0, nullptr);
    } else if (impl->wifi_connect_attempted) {
        // Real STA connect attempt failed after retries.
        esp_blufi_send_wifi_conn_report(mode, ESP_BLUFI_STA_CONN_FAIL, 0, nullptr);
        ESP_LOGI(TAG, "配网失败");
    } else {
        /**
         * Idle / not provisioning yet.
         * BLUFI 没有“未配置”状态；仅在小程序主动查询时回 CONN_FAIL，
         * 并且不要打印“配网失败”，避免和真正的连接失败混淆。
         */
        esp_blufi_send_wifi_conn_report(mode, ESP_BLUFI_STA_CONN_FAIL, 0, nullptr);
        ESP_LOGI(TAG, "Wi-Fi 尚未连接，等待小程序下发配置");
    }
}

/**
 * @brief 把手机下发的 SSID/密码写入 NVS。
 *
 * 保存时机必须早于“连接成功”。配网的成功标准是“用户已经把凭据交给设备”，
 * 而不是“这一次立刻就关联上了”：路由器当时不在线、密码输错一次、DHCP 慢、
 * 或者手机提前断开，都不应该让用户输入的凭据被丢掉。
 * 之前的实现只在 IP_EVENT_STA_GOT_IP 时才 AddSsid，上述任一情况都会导致
 * 凭据根本没落盘——表现为从 4G 模式切回 WiFi 时又要求重新配网。
 *
 * AddSsid 对同一 SSID 是覆盖写，重复调用安全。
 */
static void PersistPendingWifiCredentials(BlufiConfigService::Impl* impl) {
    if (impl == nullptr) {
        return;
    }
    if (impl->pending_ssid.empty()) {
        ESP_LOGW(TAG, "尚未收到 SSID，跳过保存 Wi-Fi 凭据");
        return;
    }
    SsidManager::GetInstance().AddSsid(impl->pending_ssid, impl->pending_password);
    ESP_LOGI(TAG, "已保存 Wi-Fi 凭据: %s（密码长度 %u），后续开机/从 4G 切回可直接重连",
             impl->pending_ssid.c_str(),
             static_cast<unsigned>(impl->pending_password.size()));
}

static void SendSavedWifiList() {
    auto& ssid_manager = SsidManager::GetInstance();
    const auto& ssid_list = ssid_manager.GetSsidList();

    uint8_t response[512] = {};
    int offset = 0;
    response[offset++] = 0x01;
    response[offset++] = 0x00;
    response[offset++] = static_cast<uint8_t>(ssid_list.size());

    for (const auto& item : ssid_list) {
        const uint8_t ssid_len = static_cast<uint8_t>(std::min<size_t>(item.ssid.size(), 255));
        const uint8_t password_len = static_cast<uint8_t>(std::min<size_t>(item.password.size(), 255));

        if (offset + 2 + ssid_len + password_len >= static_cast<int>(sizeof(response))) {
            break;
        }

        response[offset++] = ssid_len;
        memcpy(&response[offset], item.ssid.data(), ssid_len);
        offset += ssid_len;

        response[offset++] = password_len;
        memcpy(&response[offset], item.password.data(), password_len);
        offset += password_len;
    }
    esp_blufi_send_custom_data(response, offset);
}

static void DeleteSavedWifiByIndex(uint8_t index) {
    auto& ssid_manager = SsidManager::GetInstance();
    const auto& ssid_list = ssid_manager.GetSsidList();
    uint8_t response[2] = {0x02, 0x01};

    if (index < ssid_list.size()) {
        ssid_manager.RemoveSsid(index);
        response[1] = 0x00;
    }

    esp_blufi_send_custom_data(response, sizeof(response));
}

static void SendScannedWifiList() {
    uint16_t ap_count = 0;
    esp_wifi_scan_get_ap_num(&ap_count);
    if (ap_count == 0) {
        esp_blufi_send_wifi_list(0, nullptr);
        return;
    }

    std::vector<wifi_ap_record_t> ap_records(ap_count);
    esp_wifi_scan_get_ap_records(&ap_count, ap_records.data());

    /**
     * 设备端直接过滤隐藏 SSID/空 SSID。
     *
     * 当前小程序在解析 Wi-Fi 列表时，会把长度为 0 的 SSID 视为异常并终止解析。
     * 对于隐藏热点，扫描结果里的 SSID 往往为空串，因此这里提前过滤掉，避免小程序
     * 因单条异常记录导致整个列表展示失败。
     */
    std::vector<esp_blufi_ap_record_t> blufi_records;
    blufi_records.reserve(ap_count);
    for (int i = 0; i < ap_count; ++i) {
        esp_blufi_ap_record_t record = {};
        const size_t ssid_len = strnlen(reinterpret_cast<const char*>(ap_records[i].ssid), sizeof(record.ssid) - 1);
        if (ssid_len == 0) {
            ESP_LOGI(TAG, "过滤隐藏 Wi-Fi，RSSI=%d", ap_records[i].rssi);
            continue;
        }

        memcpy(record.ssid, ap_records[i].ssid, ssid_len);
        record.ssid[ssid_len] = '\0';
        record.rssi = ap_records[i].rssi;
        blufi_records.push_back(record);
    }

    esp_blufi_send_wifi_list(static_cast<uint16_t>(blufi_records.size()),
        blufi_records.empty() ? nullptr : blufi_records.data());
}

static void WifiEventHandler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    auto* service = static_cast<BlufiConfigService*>(arg);
    if (service == nullptr || service->GetImpl() == nullptr) {
        return;
    }
    auto* impl = service->GetImpl();

    if (event_base != WIFI_EVENT) {
        return;
    }

    switch (event_id) {
        case WIFI_EVENT_STA_START:
            ESP_LOGI(TAG, "蓝牙配网 Wi-Fi STA 已启动");
            break;
        case WIFI_EVENT_STA_CONNECTED:
            ESP_LOGI(TAG, "蓝牙配网 Wi-Fi 已连接到路由器");
            impl->reconnect_count = 0;
            UpdateWifiStatus(impl, kWifiBleStatusConnected);
            break;
        case WIFI_EVENT_STA_DISCONNECTED:
            xEventGroupClearBits(impl->event_group, kWifiConnectedBit);
            if (impl->wifi_status == kWifiBleStatusConnecting && impl->reconnect_count < kMaxReconnectCount) {
                ++impl->reconnect_count;
                esp_wifi_connect();
                UpdateWifiStatus(impl, kWifiBleStatusConnecting);
            } else {
                UpdateWifiStatus(impl, kWifiBleStatusDisconnected);
                SendWifiStatusToPhone(impl);
            }
            break;
        case WIFI_EVENT_SCAN_DONE:
            SendScannedWifiList();
            break;
        default:
            break;
    }
}

static void IpEventHandler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    auto* service = static_cast<BlufiConfigService*>(arg);
    if (service == nullptr || service->GetImpl() == nullptr) {
        return;
    }
    auto* impl = service->GetImpl();

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        // Entering BLE provisioning can surface a stale/automatic connection
        // from the previously running station. It is not a provisioning
        // success unless the phone supplied an SSID and explicitly requested
        // REQ_CONNECT_TO_AP during this BLUFI session.
        if (!impl->wifi_connect_attempted || impl->pending_ssid.empty()) {
            ESP_LOGW(TAG,
                     "忽略非本次蓝牙配网触发的 GOT_IP: attempted=%d ssid_empty=%d",
                     impl->wifi_connect_attempted,
                     impl->pending_ssid.empty());
            return;
        }

        xEventGroupSetBits(impl->event_group, kWifiConnectedBit);
        UpdateWifiStatus(impl, kWifiBleStatusGotIp);
        // 正常情况下 REQ_CONNECT_TO_AP 时已经落盘；这里再写一次，覆盖
        // “手机先发连接请求、密码随后才到”的乱序情况。
        PersistPendingWifiCredentials(impl);
        SendWifiStatusToPhone(impl);
        ESP_LOGI(TAG, "蓝牙配网成功: %s", impl->pending_ssid.c_str());
        // Do not reboot while the phone is still processing the success
        // response. BLE_DISCONNECT is used as the completion acknowledgement.
        impl->provision_succeeded.store(true);
        ESP_LOGI(TAG, "等待手机完成配网流程并断开蓝牙后重启");
    }
}

static void NimbleOnReset(int reason) {
    ESP_LOGW(TAG, "NimBLE 重置，原因: %d", reason);
}

static void EnsureBlufiAdvertisingTask(void* arg) {
    auto* service = static_cast<BlufiConfigService*>(arg);
    // Let the asynchronous BTC profile initialization finish first. Starting
    // GAP advertising directly inside the NimBLE sync callback can reset the
    // controller on this ESP-IDF/ESP32-S3 combination.
    vTaskDelay(pdMS_TO_TICKS(200));

    if (service == g_active_service && service != nullptr &&
        service->GetImpl() != nullptr &&
        !service->GetImpl()->stopping.load()) {
        auto* impl = service->GetImpl();
        if (!impl->advertising_requested.exchange(true)) {
            esp_blufi_adv_start_with_name(impl->device_name.c_str());
            ESP_LOGW(TAG, "INIT_FINISH 未启动广播，执行延迟广播兜底: %s",
                     impl->device_name.c_str());
        }
    }
    vTaskDelete(nullptr);
}

static void NimbleOnSync() {
    ESP_LOGI(TAG, "NimBLE 同步完成，初始化 BLUFI Profile");
    esp_blufi_profile_init();

    // Profile init is dispatched asynchronously through BTC. When switching
    // repeatedly between Web and BLE provisioning, IDF may report "BLUFI
    // already initialized" and omit INIT_FINISH. Advertising must not depend
    // solely on that callback, otherwise the phone cannot discover the device.
    if (g_active_service != nullptr && g_active_service->GetImpl() != nullptr &&
        !g_active_service->GetImpl()->stopping.load()) {
        if (xTaskCreate(&EnsureBlufiAdvertisingTask, "blufi_adv",
                        3072, g_active_service, 5, nullptr) != pdPASS) {
            ESP_LOGE(TAG, "创建 BLUFI 延迟广播任务失败");
        }
    }
}

static void NimbleHostTask(void* param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void StartWifiConnect(BlufiConfigService::Impl* impl) {
    wifi_config_t wifi_config = {};
    strlcpy(reinterpret_cast<char*>(wifi_config.sta.ssid), impl->pending_ssid.c_str(), sizeof(wifi_config.sta.ssid));
    strlcpy(reinterpret_cast<char*>(wifi_config.sta.password), impl->pending_password.c_str(), sizeof(wifi_config.sta.password));
    wifi_config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wifi_config.sta.failure_retry_cnt = 1;

    xEventGroupClearBits(impl->event_group, kWifiConnectedBit);
    impl->wifi_connect_attempted = true;
    impl->reconnect_count = 0;
    UpdateWifiStatus(impl, kWifiBleStatusConnecting);
    esp_wifi_disconnect();
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_connect());
    SendWifiStatusToPhone(impl);
}

static void BlufiEventCallback(esp_blufi_cb_event_t event, esp_blufi_cb_param_t* param) {
    if (g_active_service == nullptr || g_active_service->GetImpl() == nullptr) {
        return;
    }
    auto* impl = g_active_service->GetImpl();
    auto display = Board::GetInstance().GetDisplay();
    
    switch (event) {
        case ESP_BLUFI_EVENT_INIT_FINISH:
            ESP_LOGI(TAG, "BLUFI 初始化完成，开始广播");
            if (!impl->advertising_requested.exchange(true)) {
                esp_blufi_adv_start_with_name(impl->device_name.c_str());
            }
            break;
        case ESP_BLUFI_EVENT_DEINIT_FINISH:
            ESP_LOGI(TAG, "BLUFI 反初始化完成");
            break;
        case ESP_BLUFI_EVENT_BLE_CONNECT:
            if (impl->stopping.load()) {
                break;
            }
            ESP_LOGI(TAG, "小程序已连接设备蓝牙");
            impl->ble_connected = true;
            /**
             * 对齐乐鑫官方 BLUFI 示例：BLE 连上时不要主动上报 Wi-Fi 失败状态。
             * 此时尚未开始配网，上报 CONN_FAIL 会被小程序误判为“配网失败”。
             */
            esp_blufi_adv_stop();
            break;
        case ESP_BLUFI_EVENT_BLE_DISCONNECT:
            if (impl->stopping.load()) {
                ESP_LOGI(TAG, "BLUFI 停止过程中蓝牙断开");
                break;
            }
            ESP_LOGI(TAG, "小程序蓝牙已断开");
            impl->ble_connected = false;
            if (impl->provision_succeeded.load()) {
                if (!impl->restart_scheduled.exchange(true)) {
                    if (xTaskCreate(&RestartAfterProvisionTask, "blufi_restart",
                                    4096, g_active_service, 5, nullptr) != pdPASS) {
                        impl->restart_scheduled.store(false);
                        ESP_LOGE(TAG, "创建蓝牙配网重启任务失败");
                    } else {
                        ESP_LOGI(TAG, "手机已确认配网完成，准备重启");
                    }
                }
                break;
            }
            /**
             * 断开后重新广播时同样强制带设备名，避免部分手机在二次扫描时
             * 只能拿到匿名广播，从而被小程序错误过滤掉。
             */
            esp_blufi_adv_start_with_name(impl->device_name.c_str());
            break;
        case ESP_BLUFI_EVENT_RECV_STA_SSID:
            impl->pending_ssid.assign(reinterpret_cast<const char*>(param->sta_ssid.ssid), param->sta_ssid.ssid_len);
            ESP_LOGI(TAG, "收到待连接 SSID: %s", impl->pending_ssid.c_str());
            break;
        case ESP_BLUFI_EVENT_RECV_STA_PASSWD:
            impl->pending_password.assign(reinterpret_cast<const char*>(param->sta_passwd.passwd), param->sta_passwd.passwd_len);
            ESP_LOGI(TAG, "收到 Wi-Fi 密码，长度: %d", param->sta_passwd.passwd_len);
            break;
        case ESP_BLUFI_EVENT_REQ_CONNECT_TO_AP:
            ESP_LOGI(TAG, "收到连接 Wi-Fi 请求");
            // 先落盘再连接：即便这次连不上（路由器不在线 / 密码错 / 手机提前
            // 断开），凭据也已经保存，之后重连或从 4G 切回 WiFi 都不必重新配网。
            PersistPendingWifiCredentials(impl);
            //display->SetStatus("WiFi连接中");
            StartWifiConnect(impl);
            break;
        case ESP_BLUFI_EVENT_REQ_DISCONNECT_FROM_AP:
            ESP_LOGI(TAG, "收到断开 Wi-Fi 请求");
            esp_wifi_disconnect();
            impl->wifi_connect_attempted = false;
            UpdateWifiStatus(impl, kWifiBleStatusDisconnected);
            SendWifiStatusToPhone(impl);
            break;
        case ESP_BLUFI_EVENT_GET_WIFI_STATUS:
            SendWifiStatusToPhone(impl);
            break;
        case ESP_BLUFI_EVENT_GET_WIFI_LIST:
            ESP_LOGI(TAG, "收到扫描 Wi-Fi 请求");
            {
                const esp_err_t scan_ret = esp_wifi_scan_start(nullptr, false);
                if (scan_ret != ESP_OK) {
                    // 扫描未真正启动（例如 WiFi 栈被外部反初始化），不会收到
                    // WIFI_EVENT_SCAN_DONE，小程序会一直停留在“扫描中”。
                    // 这里主动上报空列表，让小程序尽快结束等待。
                    ESP_LOGW(TAG, "Wi-Fi 扫描启动失败: %s，上报空列表",
                             esp_err_to_name(scan_ret));
                    esp_blufi_send_wifi_list(0, nullptr);
                }
            }
            //display->SetStatus("选择WiFi");
            break;
        case ESP_BLUFI_EVENT_RECV_CUSTOM_DATA:
            if (param->custom_data.data_len > 0) {
                const uint8_t command = param->custom_data.data[0];
                if (command == 0x01) {
                    SendSavedWifiList();
                } else if (command == 0x02 && param->custom_data.data_len >= 2) {
                    DeleteSavedWifiByIndex(param->custom_data.data[1]);
                }
            }
            break;
        default:
            break;
    }
}

static esp_blufi_callbacks_t g_blufi_callbacks = {
    .event_cb = BlufiEventCallback,
    .negotiate_data_handler = nullptr,
    .encrypt_func = nullptr,
    .decrypt_func = nullptr,
    .checksum_func = nullptr,
};

} // namespace

BlufiConfigService::BlufiConfigService() {
    impl_ = new Impl();
}

BlufiConfigService::~BlufiConfigService() {
    Stop();
    delete impl_;
    impl_ = nullptr;
}

esp_err_t BlufiConfigService::Start(const std::string& device_name) {
    if (running_) {
        return ESP_OK;
    }

    impl_->device_name = device_name;
    device_name_ = device_name;
    impl_->advertising_requested.store(false);
    impl_->restart_scheduled.store(false);
    impl_->provision_succeeded.store(false);
    impl_->stopping.store(false);
    impl_->event_group = xEventGroupCreate();
    if (impl_->event_group == nullptr) {
        ESP_LOGE(TAG, "创建蓝牙配网事件组失败");
        return ESP_FAIL;
    }

    g_active_service = this;

    ESP_ERROR_CHECK(esp_netif_init());
    impl_->wifi_netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t wifi_init_config = WIFI_INIT_CONFIG_DEFAULT();
    wifi_init_config.nvs_enable = false;
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_init_config));
    impl_->wifi_initialized = true;

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &WifiEventHandler, this, &impl_->wifi_event_instance));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &IpEventHandler, this, &impl_->ip_event_instance));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    esp_err_t ret = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "释放经典蓝牙内存失败: %s", esp_err_to_name(ret));
        Stop();
        return ret;
    }

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "初始化蓝牙控制器失败: %s", esp_err_to_name(ret));
        Stop();
        return ret;
    }
    impl_->bt_controller_initialized = true;

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "启用蓝牙控制器失败: %s", esp_err_to_name(ret));
        Stop();
        return ret;
    }
    impl_->bt_controller_enabled = true;

    ret = esp_nimble_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "初始化 NimBLE 失败: %s", esp_err_to_name(ret));
        Stop();
        return ret;
    }
    impl_->nimble_initialized = true;

    ble_hs_cfg.reset_cb = NimbleOnReset;
    ble_hs_cfg.sync_cb = NimbleOnSync;
    ble_hs_cfg.gatts_register_cb = esp_blufi_gatt_svr_register_cb;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    if (esp_blufi_gatt_svr_init() != 0) {
        ESP_LOGE(TAG, "初始化 BLUFI GATT 服务失败");
        Stop();
        return ESP_FAIL;
    }

    if (ble_svc_gap_device_name_set(device_name.c_str()) != 0) {
        ESP_LOGE(TAG, "设置蓝牙设备名失败");
        Stop();
        return ESP_FAIL;
    }

    /**
     * 对齐官方 NimBLE BLUFI 例程，初始化主机侧存储模板。
     *
     * 当前日志里已经出现 “Failed to restore IRKs from store; status=8”，
     * 说明 NimBLE 的存储恢复路径没有被完整初始化。这里补齐后能让
     * 蓝牙主机状态更稳定，避免影响后续广播与连接流程。
     */
    ble_store_config_init();

    esp_blufi_btc_init();
    impl_->blufi_initialized = true;

    ret = esp_blufi_register_callbacks(&g_blufi_callbacks);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "注册 BLUFI 回调失败: %s", esp_err_to_name(ret));
        Stop();
        return ret;
    }

    /*
     * 当前 ESP-IDF 头文件将 host_task 形参声明为 void*。
     * 这里显式转换为与框架声明匹配的类型，避免 C++ 下函数指针类型检查报错。
     */
    ret = esp_nimble_enable(reinterpret_cast<void*>(NimbleHostTask));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "启动 NimBLE Host 失败: %s", esp_err_to_name(ret));
        Stop();
        return ret;
    }
    impl_->nimble_enabled = true;

    running_ = true;
    ESP_LOGI(TAG, "蓝牙配网服务已启动，设备名: %s", device_name.c_str());
    return ESP_OK;
}

void BlufiConfigService::Stop() {
    if (impl_ == nullptr) {
        return;
    }
    if (impl_->stopping.exchange(true)) {
        ESP_LOGW(TAG, "BLUFI 服务已在停止，忽略重复 Stop");
        return;
    }

    if (impl_->blufi_initialized) {
        esp_blufi_adv_stop();
        esp_blufi_gatt_svr_deinit();
        esp_blufi_profile_deinit();
        esp_blufi_btc_deinit();
        impl_->blufi_initialized = false;
    }

    if (impl_->nimble_enabled) {
        const int ret = nimble_port_stop();
        if (ret != 0) {
            ESP_LOGW(TAG, "停止 NimBLE Host 失败: %d", ret);
        }
        impl_->nimble_enabled = false;
    }

    if (impl_->nimble_initialized) {
        /*
         * nimble_port_deinit() 已包含：
         *   esp_nimble_deinit()
         *   esp_bt_controller_disable()
         *   esp_bt_controller_deinit()
         * 不能在后面再次反初始化，否则运行时切换配网方式会异常复位。
         */
        const esp_err_t ret = nimble_port_deinit();
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "反初始化 NimBLE 失败: %s", esp_err_to_name(ret));
        }
        impl_->nimble_initialized = false;
        impl_->bt_controller_enabled = false;
        impl_->bt_controller_initialized = false;
    } else {
        // 仅用于 Start() 在 NimBLE 初始化前失败的清理路径。
        if (impl_->bt_controller_enabled) {
            esp_bt_controller_disable();
            impl_->bt_controller_enabled = false;
        }
        if (impl_->bt_controller_initialized) {
            esp_bt_controller_deinit();
            impl_->bt_controller_initialized = false;
        }
    }
    if (impl_->wifi_event_instance != nullptr) {
        esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, impl_->wifi_event_instance);
        impl_->wifi_event_instance = nullptr;
    }
    if (impl_->ip_event_instance != nullptr) {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, impl_->ip_event_instance);
        impl_->ip_event_instance = nullptr;
    }

    if (impl_->wifi_initialized) {
        esp_wifi_stop();
        esp_wifi_deinit();
        impl_->wifi_initialized = false;
    }

    if (impl_->wifi_netif != nullptr) {
        esp_netif_destroy(impl_->wifi_netif);
        impl_->wifi_netif = nullptr;
    }

    if (impl_->event_group != nullptr) {
        vEventGroupDelete(impl_->event_group);
        impl_->event_group = nullptr;
    }

    impl_->ble_connected = false; 
    impl_->pending_ssid.clear();
    impl_->pending_password.clear();
    impl_->wifi_status = kWifiBleStatusDisconnected;
    impl_->reconnect_count = 0;
    impl_->advertising_requested.store(false);
    impl_->restart_scheduled.store(false);
    impl_->provision_succeeded.store(false);
    running_ = false;

    if (g_active_service == this) {
        g_active_service = nullptr;
    }
    ESP_LOGI(TAG, "蓝牙配网服务已停止");
}
