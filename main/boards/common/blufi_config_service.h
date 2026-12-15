#ifndef BLUFI_CONFIG_SERVICE_H
#define BLUFI_CONFIG_SERVICE_H

#include <string>

#include <esp_err.h>

/**
 * @brief 蓝牙配网服务
 *
 * 该服务只在设备已经进入“配网模式”后启动，用来承接微信小程序通过 BLUFI
 * 下发的 Wi-Fi 扫描、连接、保存和删除操作。
 */
class BlufiConfigService {
public:
    struct Impl;

    BlufiConfigService();
    ~BlufiConfigService();

    esp_err_t Start(const std::string& device_name);
    void Stop();

    bool IsRunning() const { return running_; }
    const std::string& GetDeviceName() const { return device_name_; }
    Impl* GetImpl() const { return impl_; }

private:
    Impl* impl_ = nullptr;
    bool running_ = false;
    std::string device_name_;
};

#endif // BLUFI_CONFIG_SERVICE_H
