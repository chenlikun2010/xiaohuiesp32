#ifndef WIFI_BOARD_H
#define WIFI_BOARD_H

#include "board.h"

#include <atomic>

class BlufiConfigService;

enum WifiConfigSubMode {
    kWifiConfigSubModeWeb,
    kWifiConfigSubModeBle,
};

class WifiBoard : public Board {
protected:
    bool wifi_config_mode_ = false;
    std::atomic<bool> exit_config_mode_{false};
    WifiConfigSubMode wifi_config_sub_mode_ = kWifiConfigSubModeWeb;
    BlufiConfigService* blufi_config_service_ = nullptr;
    bool web_config_running_ = false;
    bool ble_config_running_ = false;
    void EnterWifiConfigMode();
    /** 配网模式下阻塞驻留，直到配网成功/切换配网方式重启，或 ExitWifiConfigMode()。 */
    void WaitForConfigModeExit();
    /** STA 等待超时（毫秒）。 */
    virtual int GetWifiConnectTimeoutMs() { return 60 * 1000; }
    /** WiFi 等待失败。返回 true 表示已进配网，调用方应 WaitForConfigModeExit。 */
    virtual bool OnWifiConnectFailed();
    void StartWebWifiConfig();
    void StartBleWifiConfig();
    void StopWifiConfigServices();
    void UpdateWifiConfigDisplay();
    std::string BuildBleDeviceName() const;
    virtual std::string GetBoardJson() override;

public:
    WifiBoard();
    virtual ~WifiBoard();
    virtual std::string GetBoardType() override;
    virtual void StartNetwork() override;
    virtual NetworkInterface* GetNetwork() override;
    virtual bool IsLinkReady() const override;
    virtual const char* GetNetworkStateIcon() override;
    virtual void SetPowerSaveMode(bool enabled) override;
    virtual void ResetWifiConfiguration();
    virtual void SwitchWifiConfigMode();
    /** 结束配网界面（不重启），供已配网失败回落或用户改走 4G。 */
    void ExitWifiConfigMode();
    /** 标记下次 StartNetwork 进入配网（开机阶段对话键触发） */
    void RequestWifiConfigOnBoot() { wifi_config_mode_ = true; }
    WifiConfigSubMode GetWifiConfigSubMode() const { return wifi_config_sub_mode_; }
    virtual AudioCodec* GetAudioCodec() override { return nullptr; }
    virtual std::string GetDeviceStatusJson() override;
};

#endif // WIFI_BOARD_H
