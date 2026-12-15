#ifndef CAMERA_H
#define CAMERA_H

#include <string>
#include <vector>
#include <atomic>
#include <cstdint>
#include <esp_err.h>

class Camera {
public:
    virtual ~Camera() = default;
    virtual void SetExplainUrl(const std::string& url, const std::string& token) = 0;
    virtual bool Capture() = 0;
    virtual bool Suspend() { return true; }
    virtual bool Resume() { return true; }
    virtual bool SetHMirror(bool enabled) = 0;
    virtual bool SetVFlip(bool enabled) = 0;
    virtual std::string Explain(const std::string& question) = 0;

    // Photo-job API. Defaults keep non-camera boards compiling; Esp32Camera
    // overrides them with the buffer-owning implementation.
    virtual esp_err_t CaptureToJpeg(std::vector<uint8_t>& out, int quality = 80) {
        (void)out;
        (void)quality;
        return ESP_FAIL;
    }
    virtual std::string ExplainJpeg(const uint8_t* data, size_t len,
                                    const std::string& question,
                                    const std::atomic<bool>* cancel = nullptr) {
        (void)data;
        (void)len;
        (void)question;
        (void)cancel;
        return "{\"success\": false, \"message\": \"Camera does not support JPEG buffers\"}";
    }
    virtual void ClearPreview() {}
};

#endif // CAMERA_H
