#ifndef CMCC_HEARTBEAT_H
#define CMCC_HEARTBEAT_H

#include <cstdint>
#include <mutex>
#include <string>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// 中国移动灵犀 AI 泛终端管理平台 —— 设备心跳上报
//
// 依据《中国移动灵犀AI泛终端管理平台设备接入协议文档》实现两步接入流程：
//   1. POST /v2/customer/device/secret/info
//      用 productId / productKey + deviceNoType / deviceNo 换取 deviceId 和
//      deviceSecret；设备号不变时只需获取一次，因此结果缓存到 NVS。
//   2. POST /v2/customer/device/report
//      周期性上报设备信息（内网 IP、网络类型、平台、SDK/固件版本、IMEI/CMEI、
//      MAC），保证 24 小时内至少上报一次。
//
// 调度策略：T_next = T_current + interval + 随机偏移（偏移上限默认 900 秒，
// 且被限制为不超过 interval 的 1/4，避免短周期配置下出现“负数间隔”）。
// 上报失败时按 CONFIG_CMCC_HEARTBEAT_RETRY_SEC 重试，重试期间不推进
// “上次成功上报时间”，以免错过平台的 24 小时活动窗口。
class CmccHeartbeat {
public:
    static CmccHeartbeat& GetInstance();

    // 读取 NVS 缓存并创建后台任务（幂等，可重复调用）
    void Start();

    // 立即同步上报一次，返回可直接展示的结果描述（联调验证 / MCP 工具使用）
    std::string ReportNow();

    // 清空 NVS 中缓存的设备凭据，下次上报会重新调用“获取设备信息”接口
    void ResetCredentials();

private:
    CmccHeartbeat() = default;
    ~CmccHeartbeat() = default;
    CmccHeartbeat(const CmccHeartbeat&) = delete;
    CmccHeartbeat& operator=(const CmccHeartbeat&) = delete;

    struct HttpResult {
        bool completed = false;  // 是否拿到了完整的 HTTP 响应
        int status = -1;
        std::string body;
    };

    static void TaskEntry(void* arg);
    void Run();

    HttpResult PostJson(const std::string& path, const std::string& body);

    // 确保 deviceId / deviceSecret 可用；force_refresh 为真时忽略本地缓存
    bool EnsureCredentials(bool force_refresh);

    // 上报一次；platform_rejected 表示平台明确返回业务失败（凭据可能已失效）
    bool ReportOnce(bool* platform_rejected);

    void LoadPersistedState();
    void PersistLastReportAt(int64_t when);

    std::string BuildSecretInfoBody() const;
    std::string BuildReportBody(const std::string& device_id,
                               const std::string& device_secret) const;
    std::string BuildParamsJson() const;

    std::string DeviceNoTypeString() const;
    std::string ResolveDeviceNo() const;
    std::string ResolveImei() const;
    std::string ResolveCmei() const;
    std::string ResolveInnerIp() const;
    std::string ResolveNetType() const;
    std::string ResolveMac() const;
    std::string ResolveFirmwareVersion() const;

    // 串行化上报动作，保证同一时刻只有一个 HTTP 会话
    std::mutex report_mutex_;
    // 保护下面的凭据与调度状态（后台任务 + MCP 线程）
    std::mutex state_mutex_;

    TaskHandle_t task_handle_ = nullptr;
    bool started_ = false;

    int64_t next_report_at_ = 0;    // 下次上报的本地时间（epoch 秒）
    int64_t last_report_at_ = 0;    // 上次成功上报时间（epoch 秒，来自 NVS）
    int64_t last_persist_at_ = 0;   // 上次写入 NVS 的时间，用于限流

    bool have_credentials_ = false;
    std::string device_id_;
    std::string device_secret_;

    // NVS 运行期覆盖项（命名空间 cmcc_hb）：量产时按设备写入，免重新编译
    std::string device_no_override_;  // 键 device_no
    std::string cmei_override_;       // 键 cmei
};

#endif  // CMCC_HEARTBEAT_H
