#ifndef ESP32_CAMERA_H
#define ESP32_CAMERA_H

#include <esp_camera.h>
#include <esp_err.h>
#include <lvgl.h>
#include <thread>
#include <memory>
#include <string>
#include <vector>
#include <mutex>
#include <atomic>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "camera.h"

struct JpegChunk {
    uint8_t* data;
    size_t len;
};

class Esp32Camera : public Camera {
private:
    camera_config_t config_;
    camera_fb_t* fb_ = nullptr;
    lv_img_dsc_t preview_image_ = {};
    std::string explain_url_;
    std::string explain_token_;
    // Short metadata lock only; never held across HTTP.
    std::mutex explain_mutex_;
    std::thread encoder_thread_;
    bool initialized_ = false;
    // 驱动反初始化后传感器寄存器会丢，重新打开时要再设一遍。
    bool hmirror_ = false;
    bool vflip_ = false;
    bool orientation_set_ = false;
    bool soft_hmirror_ = false;
    // Last JPEG kept in internal RAM so TF-card SPI can steal shared pins
    // after capture without needing the camera driver / frame buffer anymore.
    // Prefer internal SRAM over PSRAM (PSRAM was unreliable on this board).
    uint8_t* jpeg_cache_ = nullptr;
    size_t jpeg_cache_len_ = 0;
    size_t jpeg_cache_cap_ = 0;

    bool InitializeDriver();
    void ReleaseDriver();
    void FreeJpegCache();
    esp_err_t StoreJpegInRam(const uint8_t* data, size_t len);
    esp_err_t EncodeFrameToRamCache(const camera_fb_t& frame, int quality);

public:
    Esp32Camera(const camera_config_t& config);
    ~Esp32Camera() override;

    bool IsInitialized() const { return initialized_; }
    virtual void SetExplainUrl(const std::string& url, const std::string& token);
    virtual bool Capture();
    virtual bool Suspend() override;
    virtual bool Resume() override;
    // 翻转控制函数
    virtual bool SetHMirror(bool enabled) override;
    virtual bool SetVFlip(bool enabled) override;
    /** 拍到 RGB565 帧后由 CPU 逐行左右对调；预览和上传的 JPEG 都用对调后的画面。 */
    void SetSoftwareHMirror(bool enabled) { soft_hmirror_ = enabled; }

    /** Encode last captured frame into internal-RAM JPEG cache; optionally deinit camera. */
    esp_err_t EncodeLastFrameToRam(int quality = 80, bool suspend_camera = true);
    // Keep old name as alias for call sites that still use it.
    esp_err_t EncodeLastFrameToPsram(int quality = 80, bool suspend_camera = true) {
        return EncodeLastFrameToRam(quality, suspend_camera);
    }
    bool HasCachedJpeg() const { return jpeg_cache_ != nullptr && jpeg_cache_len_ > 0; }
    const uint8_t* CachedJpegData() const { return jpeg_cache_; }
    size_t CachedJpegSize() const { return jpeg_cache_len_; }
    void ClearCachedJpeg() { FreeJpegCache(); }

    /**
     * Capture + encode one JPEG into the caller-owned buffer.
     * Camera preview is updated; the internal JPEG cache is released immediately.
     * Caller must Suspend() when done with the driver.
     */
    esp_err_t CaptureToJpeg(std::vector<uint8_t>& out, int quality = 80);
    /**
     * Upload an explicit JPEG buffer. cancel is polled before Open, before each
     * 2KB chunk, and before reading the response; null means no cancellation.
     */
    std::string ExplainJpeg(const uint8_t* data, size_t len,
                            const std::string& question,
                            const std::atomic<bool>* cancel = nullptr);
    /** Hide the preview and free its RGB565 buffer. Call from the camera owner. */
    void ClearPreview();

    /** Legacy helper: encode (or copy from RAM cache) into output string. */
    esp_err_t EncodeLastFrameAsJpeg(std::string& output, int quality = 80, bool suspend_camera = false);
    /** Upload cached JPEG if present; otherwise encode from the live frame buffer. */
    virtual std::string Explain(const std::string& question);
};

#endif // ESP32_CAMERA_H
