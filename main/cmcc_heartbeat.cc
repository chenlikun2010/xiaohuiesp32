#include "cmcc_heartbeat.h"

#include <cJSON.h>
#include <esp_app_desc.h>
#include <esp_log.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdlib>
#include <cstring>
#include <ctime>

#include "board.h"
#include "settings.h"
#include "system_info.h"

static const char* TAG = "CmccHeartbeat";

CmccHeartbeat& CmccHeartbeat::GetInstance() {
    // 与 Board::GetInstance 一致：常量初始化指针 + 手动惰性创建，
    // 避免函数内 static 的 __cxa_guard 全局锁在启动阶段造成死锁。
    static CmccHeartbeat* instance = nullptr;
    if (instance == nullptr) {
        instance = new CmccHeartbeat();
    }
    return *instance;
}

#if CONFIG_CMCC_HEARTBEAT_ENABLE

namespace {

constexpr const char* kNvsNamespace = "cmcc_hb";
constexpr const char* kKeyLastReportAt = "last_report_at";
constexpr const char* kKeyDeviceId = "device_id";
constexpr const char* kKeyDeviceSecret = "device_secret";
constexpr const char* kKeyDeviceNo = "device_no";
constexpr const char* kKeyCmei = "cmei";
// 记录当前缓存的 deviceId/deviceSecret 是平台针对哪个 deviceNo 签发的。
// 设备号一变（产线写入新 SN、或修正配置），这份凭据就必须作废。
constexpr const char* kKeyCredsDeviceNo = "creds_device_no";

constexpr const char* kSecretInfoPath = "/v2/customer/device/secret/info";
constexpr const char* kReportPath = "/v2/customer/device/report";

// 按协议，使用 api 直连时 SDK 版本固定传 ai_http_1.0
constexpr const char* kSdkVersion = "ai_http_1.0";

// 后台任务轮询粒度：调度精度要求不高，5 秒足够
constexpr uint32_t kPollIntervalMs = 5000;
// 网络请求超时，与 heartbeat_test.py 的 15 秒保持一致
constexpr int kHttpTimeoutMs = 15000;
// NVS 写入限流：短周期上报时不希望每次心跳都擦写 flash
constexpr int64_t kMinPersistIntervalSec = 300;

int64_t ParseInt64(const std::string& text, int64_t default_value) {
    if (text.empty()) {
        return default_value;
    }
    char* end = nullptr;
    const long long parsed = strtoll(text.c_str(), &end, 10);
    if (end == text.c_str() || (end != nullptr && *end != '\0')) {
        return default_value;
    }
    return static_cast<int64_t>(parsed);
}

bool IsSystemTimeValid() {
    const time_t now = time(nullptr);
    struct tm tm_now = {};
    if (localtime_r(&now, &tm_now) == nullptr) {
        return false;
    }
    // 时钟未同步时上报的时间戳无意义，平台也无法据此判断设备活跃度
    return tm_now.tm_year >= 2025 - 1900;
}

std::string FormatLocalTime(int64_t epoch) {
    const time_t t = static_cast<time_t>(epoch);
    struct tm tm_val = {};
    if (localtime_r(&t, &tm_val) == nullptr) {
        return "?";
    }
    char buf[32];
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm_val);
    return std::string(buf);
}

int64_t IntervalSeconds() {
    int64_t interval = CONFIG_CMCC_HEARTBEAT_INTERVAL_SEC;
    // 保护下限：避免误配置成极小值把平台打爆
    if (interval < 30) {
        interval = 30;
    }
    return interval;
}

int64_t JitterSeconds(int64_t interval) {
    int64_t jitter = CONFIG_CMCC_HEARTBEAT_JITTER_SEC;
    if (jitter < 0) {
        jitter = 0;
    }
    // 偏移不得超过间隔的 1/4，否则短周期配置下会出现“下次上报时间已过期”
    const int64_t cap = interval / 4;
    return jitter > cap ? cap : jitter;
}

int64_t RandomOffset(int64_t jitter) {
    if (jitter <= 0) {
        return 0;
    }
    const uint32_t span = static_cast<uint32_t>(jitter * 2 + 1);
    return static_cast<int64_t>(esp_random() % span) - jitter;
}

// 取 cJSON 对象里的字符串字段，缺失或类型不符时返回空串
std::string JsonString(const cJSON* object, const char* key) {
    const cJSON* item = cJSON_GetObjectItem(object, key);
    if (cJSON_IsString(item) && item->valuestring != nullptr) {
        return std::string(item->valuestring);
    }
    return std::string();
}

std::string PrintJson(cJSON* root) {
    char* text = cJSON_PrintUnformatted(root);
    if (text == nullptr) {
        return std::string();
    }
    std::string result(text);
    cJSON_free(text);
    return result;
}

// 平台统一返回结构校验：code == "200"/200 且 success == true
bool IsSuccessEnvelope(const cJSON* root) {
    const cJSON* code = cJSON_GetObjectItem(root, "code");
    const cJSON* success = cJSON_GetObjectItem(root, "success");
    bool code_ok = false;
    if (cJSON_IsString(code) && code->valuestring != nullptr) {
        code_ok = strcmp(code->valuestring, "200") == 0;
    } else if (cJSON_IsNumber(code)) {
        code_ok = code->valueint == 200;
    }
    return code_ok && cJSON_IsTrue(success);
}

std::string EnvelopeErrorText(const cJSON* root) {
    const cJSON* code = cJSON_GetObjectItem(root, "code");
    std::string text = "code=";
    if (cJSON_IsString(code) && code->valuestring != nullptr) {
        text += code->valuestring;
    } else if (cJSON_IsNumber(code)) {
        text += std::to_string(code->valueint);
    } else {
        text += "(missing)";
    }
    text += " message=";
    const std::string message = JsonString(root, "message");
    text += message.empty() ? "(empty)" : message;
    return text;
}

}  // namespace

void CmccHeartbeat::Start() {
    if (started_) {
        return;
    }
    started_ = true;

    LoadPersistedState();

    ESP_LOGI(TAG, "启动心跳上报: base=%s productId=%s deviceNoType=%s deviceNo=%s "
                  "interval=%lld s jitter=%lld s",
             CONFIG_CMCC_HEARTBEAT_BASE_URL, CONFIG_CMCC_HEARTBEAT_PRODUCT_ID,
             DeviceNoTypeString().c_str(), ResolveDeviceNo().c_str(),
             static_cast<long long>(IntervalSeconds()),
             static_cast<long long>(JitterSeconds(IntervalSeconds())));
    if (last_report_at_ > 0) {
        ESP_LOGI(TAG, "上次成功上报时间: %s",
                 FormatLocalTime(last_report_at_).c_str());
    } else {
        ESP_LOGI(TAG, "NVS 中没有上报记录，将立即上报首次心跳");
    }

    // 栈需求主要来自 WiFi 链路的 mbedTLS 握手（4G 链路 TLS 在模组内完成）。
    xTaskCreate(&CmccHeartbeat::TaskEntry, "cmcc_heartbeat", 10240, this, 4, &task_handle_);
}

void CmccHeartbeat::LoadPersistedState() {
    Settings settings(kNvsNamespace, true);
    last_report_at_ = ParseInt64(settings.GetString(kKeyLastReportAt), 0);
    device_id_ = settings.GetString(kKeyDeviceId);
    device_secret_ = settings.GetString(kKeyDeviceSecret);
    device_no_override_ = settings.GetString(kKeyDeviceNo);
    cmei_override_ = settings.GetString(kKeyCmei);
    have_credentials_ = !device_id_.empty() && !device_secret_.empty();

    // deviceId / deviceSecret 是平台针对某个 deviceNo 签发的。设备号一变
    // （例如把 SN 改成新值），旧凭据必须作废，否则会一直拿旧 deviceId 上报，
    // 平台侧看到的是另一台设备。凭据从未记录过设备号时（老固件升级上来）
    // 同样作废一次，重新走 /secret/info 换取。
    const std::string creds_device_no = settings.GetString(kKeyCredsDeviceNo);
    if (have_credentials_ && creds_device_no != ResolveDeviceNo()) {
        ESP_LOGW(TAG,
                 "设备号与缓存凭据不匹配（凭据='%s' 当前='%s'），作废缓存的 deviceId/deviceSecret",
                 creds_device_no.c_str(), ResolveDeviceNo().c_str());
        device_id_.clear();
        device_secret_.clear();
        have_credentials_ = false;
    }
}

void CmccHeartbeat::TaskEntry(void* arg) {
    static_cast<CmccHeartbeat*>(arg)->Run();
    vTaskDelete(nullptr);
}

void CmccHeartbeat::Run() {
    const int64_t interval = IntervalSeconds();
    const int64_t jitter = JitterSeconds(interval);
    int consecutive_failures = 0;

    while (true) {
        if (!Board::GetInstance().IsLinkReady()) {
            vTaskDelay(pdMS_TO_TICKS(kPollIntervalMs));
            continue;
        }
        if (!IsSystemTimeValid()) {
            ESP_LOGD(TAG, "系统时间未同步，等待 SNTP 完成后再上报");
            vTaskDelay(pdMS_TO_TICKS(kPollIntervalMs));
            continue;
        }

        const int64_t now = static_cast<int64_t>(time(nullptr));

        // 首次调度：依据 NVS 里的上次成功上报时间推断，重启不丢节奏
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (next_report_at_ == 0) {
                if (last_report_at_ <= 0) {
                    next_report_at_ = now;
                } else if (now < last_report_at_) {
                    ESP_LOGW(TAG, "系统时间(%s)早于上次上报时间(%s)，判定时钟被重置，立即上报",
                             FormatLocalTime(now).c_str(),
                             FormatLocalTime(last_report_at_).c_str());
                    next_report_at_ = now;
                } else if (now - last_report_at_ >= interval) {
                    ESP_LOGI(TAG, "距上次上报已 %lld 秒（>= %lld），本次开机立即补报",
                             static_cast<long long>(now - last_report_at_),
                             static_cast<long long>(interval));
                    next_report_at_ = now;
                } else {
                    next_report_at_ = last_report_at_ + interval + RandomOffset(jitter);
                    ESP_LOGI(TAG, "沿用上次节奏，%lld 秒后上报",
                             static_cast<long long>(next_report_at_ - now));
                }
            }
        }

        int64_t next_at = 0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            next_at = next_report_at_;
        }
        if (now < next_at) {
            vTaskDelay(pdMS_TO_TICKS(kPollIntervalMs));
            continue;
        }

        bool platform_rejected = false;
        if (ReportOnce(&platform_rejected)) {
            consecutive_failures = 0;
            const int64_t reported_at = static_cast<int64_t>(time(nullptr));
            int64_t scheduled_at = 0;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                last_report_at_ = reported_at;
                next_report_at_ = reported_at + interval + RandomOffset(jitter);
                scheduled_at = next_report_at_;
            }
            PersistLastReportAt(reported_at);
            ESP_LOGI(TAG, "下次心跳上报时间: %s（%lld 秒后）",
                     FormatLocalTime(scheduled_at).c_str(),
                     static_cast<long long>(scheduled_at - reported_at));
        } else {
            ++consecutive_failures;
            if (platform_rejected) {
                // 平台明确返回业务失败，缓存的 deviceId/deviceSecret 可能已失效，
                // 清掉以便下次重新调用“获取设备信息”接口。
                ESP_LOGW(TAG, "平台拒绝本次上报，清除本地设备凭据后重试");
                ResetCredentials();
            }
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                next_report_at_ = static_cast<int64_t>(time(nullptr)) +
                                  CONFIG_CMCC_HEARTBEAT_RETRY_SEC;
            }
            ESP_LOGW(TAG, "心跳上报失败（连续第 %d 次），%d 秒后重试",
                     consecutive_failures, CONFIG_CMCC_HEARTBEAT_RETRY_SEC);
        }

        vTaskDelay(pdMS_TO_TICKS(kPollIntervalMs));
    }
}

std::string CmccHeartbeat::ReportNow() {
    bool platform_rejected = false;
    if (!ReportOnce(&platform_rejected)) {
        if (platform_rejected) {
            ResetCredentials();
            return "心跳上报失败：平台返回业务错误，已清除本地设备凭据（详见串口日志）";
        }
        return "心跳上报失败：网络不可达或平台无响应（详见串口日志）";
    }

    const int64_t now = static_cast<int64_t>(time(nullptr));
    int64_t scheduled_at = 0;
    std::string device_id;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        device_id = device_id_;
        last_report_at_ = now;
        next_report_at_ = now + IntervalSeconds() + RandomOffset(JitterSeconds(IntervalSeconds()));
        scheduled_at = next_report_at_;
    }
    PersistLastReportAt(now);

    return "心跳上报成功，deviceId=" + device_id +
           "，下次上报: " + FormatLocalTime(scheduled_at);
}

void CmccHeartbeat::ResetCredentials() {
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        have_credentials_ = false;
        device_id_.clear();
        device_secret_.clear();
    }
    Settings settings(kNvsNamespace, true);
    settings.EraseKey(kKeyDeviceId);
    settings.EraseKey(kKeyDeviceSecret);
    settings.EraseKey(kKeyCredsDeviceNo);
}

void CmccHeartbeat::PersistLastReportAt(int64_t when) {
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (last_persist_at_ != 0 && when - last_persist_at_ < kMinPersistIntervalSec) {
            return;  // 限流，避免短周期配置下频繁擦写 flash
        }
        last_persist_at_ = when;
    }
    Settings settings(kNvsNamespace, true);
    settings.SetString(kKeyLastReportAt, std::to_string(static_cast<long long>(when)));
}

CmccHeartbeat::HttpResult CmccHeartbeat::PostJson(const std::string& path,
                                                 const std::string& body) {
    HttpResult result;

    auto& board = Board::GetInstance();
    auto network = board.GetNetwork();
    if (network == nullptr) {
        ESP_LOGE(TAG, "网络接口不可用，无法请求 %s", path.c_str());
        return result;
    }

    auto http = network->CreateHttp(1);
    if (http == nullptr) {
        ESP_LOGE(TAG, "创建 HTTP 客户端失败: %s", path.c_str());
        return result;
    }

    const std::string url = std::string(CONFIG_CMCC_HEARTBEAT_BASE_URL) + path;
    http->SetTimeout(kHttpTimeoutMs);
    http->SetHeader("Content-Type", "application/json");
    http->SetHeader("Accept", "application/json");
    http->SetHeader("User-Agent", SystemInfo::GetUserAgent());
    http->SetContent(std::string(body));

    ESP_LOGI(TAG, "POST %s", url.c_str());
    if (!http->Open("POST", url)) {
        ESP_LOGE(TAG, "HTTP 连接失败: %s", url.c_str());
        return result;
    }

    result.status = http->GetStatusCode();
    result.body = http->ReadAll();
    http->Close();
    result.completed = true;

    ESP_LOGD(TAG, "响应 status=%d body=%s", result.status, result.body.c_str());
    return result;
}

bool CmccHeartbeat::EnsureCredentials(bool force_refresh) {
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!force_refresh && have_credentials_) {
            return true;
        }
    }

    const std::string device_no_type = DeviceNoTypeString();
    const std::string device_no = ResolveDeviceNo();
    ESP_LOGI(TAG, "获取设备信息: deviceNoType=%s deviceNo=%s productId=%s",
             device_no_type.c_str(), device_no.c_str(),
             CONFIG_CMCC_HEARTBEAT_PRODUCT_ID);

    const HttpResult result = PostJson(kSecretInfoPath, BuildSecretInfoBody());
    if (!result.completed) {
        return false;
    }
    if (result.status != 200) {
        ESP_LOGE(TAG, "获取设备信息失败: HTTP %d, body=%s", result.status, result.body.c_str());
        return false;
    }

    cJSON* root = cJSON_Parse(result.body.c_str());
    if (root == nullptr) {
        ESP_LOGE(TAG, "获取设备信息失败: 响应不是合法 JSON: %s", result.body.c_str());
        return false;
    }
    if (!IsSuccessEnvelope(root)) {
        ESP_LOGE(TAG, "获取设备信息失败: %s（请确认设备号已导入平台）",
                 EnvelopeErrorText(root).c_str());
        cJSON_Delete(root);
        return false;
    }

    const cJSON* data = cJSON_GetObjectItem(root, "data");
    const std::string device_id = JsonString(data, "deviceId");
    const std::string device_secret = JsonString(data, "deviceSecret");
    cJSON_Delete(root);

    if (device_id.empty() || device_secret.empty()) {
        ESP_LOGE(TAG, "获取设备信息失败: 响应缺少 deviceId 或 deviceSecret");
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        device_id_ = device_id;
        device_secret_ = device_secret;
        have_credentials_ = true;
    }

    Settings settings(kNvsNamespace, true);
    settings.SetString(kKeyDeviceId, device_id);
    settings.SetString(kKeyDeviceSecret, device_secret);
    // 记下这份凭据是为哪个设备号签发的，设备号变更时据此作废（见 LoadPersistedState）
    settings.SetString(kKeyCredsDeviceNo, device_no);

    ESP_LOGI(TAG, "获取设备信息成功: deviceId=%s（已缓存到 NVS）", device_id.c_str());
    return true;
}

bool CmccHeartbeat::ReportOnce(bool* platform_rejected) {
    if (platform_rejected != nullptr) {
        *platform_rejected = false;
    }

    // 串行化整个上报过程：deviceId 获取与心跳上报必须成对执行，
    // 同时避免 MCP 手动触发与后台任务并发占用网络。
    std::lock_guard<std::mutex> report_lock(report_mutex_);

    if (!EnsureCredentials(false)) {
        return false;
    }

    std::string device_id;
    std::string device_secret;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        device_id = device_id_;
        device_secret = device_secret_;
    }

    const HttpResult result = PostJson(kReportPath, BuildReportBody(device_id, device_secret));
    if (!result.completed) {
        return false;
    }
    if (result.status != 200) {
        ESP_LOGE(TAG, "心跳上报失败: HTTP %d, body=%s", result.status, result.body.c_str());
        return false;
    }

    cJSON* root = cJSON_Parse(result.body.c_str());
    if (root == nullptr) {
        ESP_LOGE(TAG, "心跳上报失败: 响应不是合法 JSON: %s", result.body.c_str());
        return false;
    }
    if (!IsSuccessEnvelope(root)) {
        ESP_LOGE(TAG, "心跳上报失败: %s", EnvelopeErrorText(root).c_str());
        cJSON_Delete(root);
        if (platform_rejected != nullptr) {
            *platform_rejected = true;
        }
        return false;
    }

    const cJSON* data = cJSON_GetObjectItem(root, "data");
    const std::string protocol_type_time = JsonString(data, "protocolTypeTime");
    cJSON_Delete(root);

    ESP_LOGI(TAG, "心跳上报成功: deviceId=%s protocolTypeTime=%s netType=%s",
             device_id.c_str(), protocol_type_time.c_str(), ResolveNetType().c_str());
    return true;
}

std::string CmccHeartbeat::BuildSecretInfoBody() const {
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr) {
        return std::string();
    }
    cJSON_AddStringToObject(root, "deviceNoType", DeviceNoTypeString().c_str());
    cJSON_AddStringToObject(root, "deviceNo", ResolveDeviceNo().c_str());
    cJSON_AddStringToObject(root, "productId", CONFIG_CMCC_HEARTBEAT_PRODUCT_ID);
    cJSON_AddStringToObject(root, "productKey", CONFIG_CMCC_HEARTBEAT_PRODUCT_KEY);

    const std::string body = PrintJson(root);
    cJSON_Delete(root);
    return body;
}

std::string CmccHeartbeat::BuildReportBody(const std::string& device_id,
                                          const std::string& device_secret) const {
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr) {
        return std::string();
    }
    cJSON_AddStringToObject(root, "deviceId", device_id.c_str());
    cJSON_AddStringToObject(root, "deviceSecret", device_secret.c_str());
    cJSON_AddStringToObject(root, "productId", CONFIG_CMCC_HEARTBEAT_PRODUCT_ID);
    cJSON_AddStringToObject(root, "productKey", CONFIG_CMCC_HEARTBEAT_PRODUCT_KEY);

    const std::string params_text = BuildParamsJson();
    cJSON* params = cJSON_Parse(params_text.c_str());
    if (params == nullptr) {
        ESP_LOGE(TAG, "构建心跳参数失败: %s", params_text.c_str());
        cJSON_Delete(root);
        return std::string();
    }
    cJSON_AddItemToObject(root, "params", params);

    const std::string body = PrintJson(root);
    cJSON_Delete(root);
    return body;
}

std::string CmccHeartbeat::BuildParamsJson() const {
    cJSON* params = cJSON_CreateObject();
    if (params == nullptr) {
        return std::string();
    }

    cJSON* inner_ip = cJSON_AddArrayToObject(params, "innerIp");
    if (inner_ip != nullptr) {
        const std::string local_ip = ResolveInnerIp();
        // 协议允许取不到时传 ["127.0.0.1"]
        cJSON_AddItemToArray(
            inner_ip,
            cJSON_CreateString(local_ip.empty() ? "127.0.0.1" : local_ip.c_str()));
    }

    cJSON_AddStringToObject(params, "netSpeed", CONFIG_CMCC_HEARTBEAT_NET_SPEED);
    cJSON_AddStringToObject(params, "netType", ResolveNetType().c_str());
    cJSON_AddStringToObject(params, "platform", CONFIG_CMCC_HEARTBEAT_PLATFORM);
    cJSON_AddStringToObject(params, "sdkVersion", kSdkVersion);
    cJSON_AddStringToObject(params, "firmwareVersion", ResolveFirmwareVersion().c_str());
    // 蜂窝类产品必传 imei，非蜂窝类产品必传 cmei，取不到时按协议传空串
    cJSON_AddStringToObject(params, "imei", ResolveImei().c_str());
    cJSON_AddStringToObject(params, "cmei", ResolveCmei().c_str());
    cJSON_AddStringToObject(params, "mac", ResolveMac().c_str());

    const std::string text = PrintJson(params);
    cJSON_Delete(params);
    return text;
}

std::string CmccHeartbeat::DeviceNoTypeString() const {
#if CONFIG_CMCC_HEARTBEAT_DEVICE_NO_TYPE_IMEI
    return "IMEI";
#elif CONFIG_CMCC_HEARTBEAT_DEVICE_NO_TYPE_CMEI
    return "CMEI";
#else
    return "SN";
#endif
}

std::string CmccHeartbeat::ResolveDeviceNo() const {
    if (!device_no_override_.empty()) {
        return device_no_override_;
    }
    if (CONFIG_CMCC_HEARTBEAT_DEVICE_NO[0] != '\0') {
        return CONFIG_CMCC_HEARTBEAT_DEVICE_NO;
    }

    const std::string type = DeviceNoTypeString();
    if (type == "IMEI") {
        const std::string imei = ResolveImei();
        if (!imei.empty()) {
            return imei;
        }
    } else if (type == "CMEI") {
        const std::string cmei = ResolveCmei();
        if (!cmei.empty()) {
            return cmei;
        }
    }
    // 兜底：协议 Q&A 方案三，用产品 ID 作为设备号（需平台已导入该设备号），
    // 与 heartbeat_test.py 的默认行为一致。
    return CONFIG_CMCC_HEARTBEAT_PRODUCT_ID;
}

std::string CmccHeartbeat::ResolveImei() const {
    return Board::GetInstance().GetImei();
}

std::string CmccHeartbeat::ResolveCmei() const {
    if (!cmei_override_.empty()) {
        return cmei_override_;
    }
    return CONFIG_CMCC_HEARTBEAT_CMEI;
}

std::string CmccHeartbeat::ResolveInnerIp() const {
    return Board::GetInstance().GetLocalIp();
}

std::string CmccHeartbeat::ResolveNetType() const {
    auto& board = Board::GetInstance();
    if (board.IsCellularNetwork()) {
        // 协议取值：wifi / 5G / 4G / ethernet
        const char* label = board.GetNetworkTypeLabel();
        return (label != nullptr && label[0] != '\0') ? std::string(label) : std::string("4G");
    }
    return "wifi";
}

std::string CmccHeartbeat::ResolveMac() const {
    // 协议要求 xx-xx-xx-xx-xx-xx 格式，而 SystemInfo 返回 aa:bb:cc:dd:ee:ff
    std::string mac = SystemInfo::GetMacAddress();
    for (auto& ch : mac) {
        if (ch == ':') {
            ch = '-';
        } else if (ch >= 'a' && ch <= 'z') {
            ch = static_cast<char>(ch - 'a' + 'A');
        }
    }
    return mac;
}

std::string CmccHeartbeat::ResolveFirmwareVersion() const {
    const esp_app_desc_t* desc = esp_app_get_description();
    if (desc == nullptr || desc->version[0] == '\0') {
        return "unknown";
    }
    return std::string(desc->version);
}

#else  // !CONFIG_CMCC_HEARTBEAT_ENABLE

void CmccHeartbeat::Start() {
    ESP_LOGW(TAG, "心跳上报未启用（CONFIG_CMCC_HEARTBEAT_ENABLE=n）");
}

std::string CmccHeartbeat::ReportNow() {
    return "心跳上报未启用（CONFIG_CMCC_HEARTBEAT_ENABLE=n）";
}

void CmccHeartbeat::ResetCredentials() {}

#endif  // CONFIG_CMCC_HEARTBEAT_ENABLE
