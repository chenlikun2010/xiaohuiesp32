#ifndef BOARD_H
#define BOARD_H

#include <http.h>
#include <web_socket.h>
#include <mqtt.h>
#include <udp.h>
#include <string>
#include <vector>
#include <memory>
#include <cstdint>
#include <network_interface.h>
#include <esp_rom_sys.h>

#include "led/led.h"
#include "backlight.h"
#include "camera.h"

#ifndef ENABLE_BOOT_TRACE
#define ENABLE_BOOT_TRACE 0
#endif

#if ENABLE_BOOT_TRACE
#define BOARD_BOOT_TRACE(...) esp_rom_printf(__VA_ARGS__)
#else
#define BOARD_BOOT_TRACE(...) do {} while (0)
#endif

void* create_board();
class AudioCodec;
class Display;
class Board {
private:
    Board(const Board&) = delete; // 禁用拷贝构造函数
    Board& operator=(const Board&) = delete; // 禁用赋值操作

protected:
    Board();
    std::string GenerateUuid();

    // 软件生成的设备唯一标识
    std::string uuid_;

public:
    static Board& GetInstance() {
        BOARD_BOOT_TRACE("TRACE: Board::GetInstance enter\n");
        // 用常量初始化的指针 + 手动惰性创建，避免函数内 static 的
        // __cxa_guard_acquire 全局锁在首次构造时死锁/递归卡住。
        static Board* instance = nullptr;
        if (instance == nullptr) {
            BOARD_BOOT_TRACE("TRACE: calling create_board (no guard)\n");
            instance = static_cast<Board*>(create_board());
        }
        BOARD_BOOT_TRACE("TRACE: Board::GetInstance instance=%p\n", instance);
        return *instance;
    }

    virtual ~Board() = default;
    virtual std::string GetBoardType() = 0;
    virtual std::string GetUuid() { return uuid_; }
    virtual Backlight* GetBacklight() { return nullptr; }
    virtual Led* GetLed();
    virtual AudioCodec* GetAudioCodec() = 0;
    virtual bool GetTemperature(float& esp32temp);
    virtual Display* GetDisplay();
    virtual Camera* GetCamera();
    virtual NetworkInterface* GetNetwork() = 0;
    /** 链路层就绪：WiFi 已拿到 IP，或 4G PDP 已激活。不含 MQTT。 */
    virtual bool IsLinkReady() const { return true; }
    /** StartNetwork 前钩子（如开机阶段对话键请求配网） */
    virtual void PrepareNetworkStart() {}
    /** Tear down cellular UART/tasks so BLE/SoftAP provisioning can use internal SRAM. */
    virtual void ReleaseCellularForProvisioning() {}
    /** After leaving provisioning without reboot, restore deferred peripherals. */
    virtual void RestoreAfterProvisioning() {}
    virtual void StartNetwork() = 0;
    /** StartNetwork 后钩子（如 Wi-Fi 已就绪后初始化外挂模块） */
    virtual void AfterNetworkReady() {}
    virtual const char* GetNetworkStateIcon() = 0;
    /** Optional text next to the network icon (e.g. "4G"); nullptr = hide. */
    virtual const char* GetNetworkTypeLabel() { return nullptr; }
    /** True when business traffic is on cellular (not WiFi). */
    virtual bool IsCellularNetwork() const { return false; }
    /** Called after the application protocol is connected on the selected link. */
    virtual void OnProtocolConnected() {}
    /** 业务链路连不上服务器。4G 下重启模块协议栈后再连，不切 WiFi。 */
    virtual void OnServerUnreachable() {}
    /** Optional cached location object for protocol metadata; empty = unavailable. */
    virtual std::string GetLocationJson() const { return ""; }
    /** 蜂窝模组 IMEI（15 位）；无蜂窝模组或尚未取得时返回空串。 */
    virtual std::string GetImei() const { return ""; }
    /** 本机在业务链路上的内网 IP；取不到时返回空串（由调用方决定兜底值）。 */
    virtual std::string GetLocalIp() const { return ""; }
    virtual bool GetBatteryLevel(int &level, bool& charging, bool& discharging);
    /** 开机按实测电量拦截：SOC<=2% 时提示低压并关机。返回 true 表示已关机，调用方应停止启动。 */
    virtual bool HandleLowBatteryBootPolicy() { return false; }
    virtual std::string GetJson();
    virtual void SetPowerSaveMode(bool enabled) = 0;
    /** 待机时让蜂窝模组经串口进入低功耗；离开待机时恢复。无模组则为空。 */
    virtual void SetCellularLowPower(bool enabled) { (void)enabled; }
    virtual std::string GetBoardJson() = 0;
    virtual std::string GetDeviceStatusJson() = 0;
    /** 拍照并解释完成后回调；板级可在此自动保存到 TF 卡等。 */
    virtual void OnPhotoCaptured() {}

    // ---- Photo job ownership hooks (see Application::StartPhotoJob) ----
    /** Probe TF availability. Must not touch the camera; runs on the photo task. */
    virtual bool ProbeTfCard() { return false; }
    /** Queue one JPEG for the board's TF worker. Buffer is shared with the photo job. */
    virtual bool EnqueuePhotoTfSave(std::shared_ptr<std::vector<uint8_t>> jpeg,
                                    uint32_t generation) {
        (void)jpeg;
        (void)generation;
        return false;
    }
    /** Drop queued/skipped TF saves belonging to a cancelled photo generation. */
    virtual void CancelPhotoTfSave(uint32_t generation) { (void)generation; }
    /** Serialize camera SCCB/capture against TF SPI on boards that share pins. */
    virtual void LockPhotoBus() {}
    /** Non-blocking LockPhotoBus: true means UnlockPhotoBus() is required. */
    virtual bool TryLockPhotoBus() { return true; }
    virtual void UnlockPhotoBus() {}
    /** 用户 ASR 文本。 */
    virtual void OnUserSpeechText(const std::string& text) { (void)text; }
    /** 助手 TTS 一句文本。 */
    virtual void OnAssistantSpeechText(const std::string& text) { (void)text; }
    /** 出图等待等场景：为 true 时不因 listening 超时关闭音频通道（避免打断云端生成）。 */
    virtual bool ShouldKeepAudioChannelAlive() const { return false; }
};

#define DECLARE_BOARD(BOARD_CLASS_NAME) \
void* create_board() { \
    BOARD_BOOT_TRACE("TRACE: create_board enter: " #BOARD_CLASS_NAME "\n"); \
    void* board = new BOARD_CLASS_NAME(); \
    BOARD_BOOT_TRACE("TRACE: create_board exit: %p\n", board); \
    return board; \
}

#endif // BOARD_H
