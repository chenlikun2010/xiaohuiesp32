#include "esp32_camera.h"
#include "mcp_server.h"
#include "display.h"
#include "board.h"
#include "system_info.h"

#include <esp_log.h>
#include <esp_heap_caps.h>
#include <esp_memory_utils.h>
#include <esp_err.h>
#include <img_converters.h>
#include <algorithm>
#include <cstring>

#define TAG "Esp32Camera"

extern "C" void board_camera_power_prepare(void) __attribute__((weak));
extern "C" void board_camera_power_release(void) __attribute__((weak));
extern "C" void board_camera_power_prepare(void) {}
extern "C" void board_camera_power_release(void) {}

Esp32Camera::Esp32Camera(const camera_config_t& config) : config_(config) {
    InitializeDriver();
}

bool Esp32Camera::InitializeDriver() {
    const camera_config_t& config = config_;
    if (initialized_) {
        return true;
    }

    // Capture the old preview before zeroing the descriptor. InitializeDriver()
    // runs on every Capture(); without this the old 153,600-byte PSRAM preview
    // buffer is lost and a new one is allocated for every photo.
    lv_image_dsc_t previous_preview_image = preview_image_;
    uint8_t* previous_preview = const_cast<uint8_t*>(preview_image_.data);
    size_t previous_preview_cap = preview_image_.data_size;

    // Zero before any early return so ReleaseDriver never frees garbage on init failure.
    memset(&preview_image_, 0, sizeof(preview_image_));

    board_camera_power_prepare();
    ESP_LOGI(TAG, "esp_camera_init start: data pins=[%d,%d,%d,%d,%d,%d,%d,%d], xclk=%d, pclk=%d, vsync=%d, href=%d",
             config.pin_d0, config.pin_d1, config.pin_d2, config.pin_d3,
             config.pin_d4, config.pin_d5, config.pin_d6, config.pin_d7,
             config.pin_xclk, config.pin_pclk, config.pin_vsync, config.pin_href);
    ESP_LOGI(TAG, "esp_camera_init bus: sccb_sda=%d, sccb_scl=%d, sccb_i2c_port=%d, pwdn=%d, reset=%d",
             config.pin_sccb_sda, config.pin_sccb_scl, config.sccb_i2c_port,
             config.pin_pwdn, config.pin_reset);
    ESP_LOGI(TAG, "esp_camera_init format: xclk_freq=%d, pixel_format=%d, frame_size=%d, fb_count=%d, fb_location=%d, grab_mode=%d",
             config.xclk_freq_hz, config.pixel_format, config.frame_size,
             config.fb_count, config.fb_location, config.grab_mode);

    esp_err_t err = esp_camera_init(&config); // 配置上面定义的参数
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: %s (0x%x)", esp_err_to_name(err), err);
        board_camera_power_release();
        preview_image_ = previous_preview_image;
        return false;
    }

    sensor_t *s = esp_camera_sensor_get(); // 获取摄像头型号
    if (s == nullptr) {
        ESP_LOGE(TAG, "Camera init succeeded but sensor handle is null");
        esp_camera_deinit();
        board_camera_power_release();
        preview_image_ = previous_preview_image;
        return false;
    }
    ESP_LOGI(TAG, "Camera sensor detected: PID=0x%04x VER=0x%02x MIDL=0x%02x MIDH=0x%02x",
             s->id.PID, s->id.VER, s->id.MIDH, s->id.MIDL);
    initialized_ = true;
    if (orientation_set_) {
        s->set_hmirror(s, hmirror_);
        s->set_vflip(s, vflip_);
    }
    // GC0308 的镜像设置在 lichuang_dev_board 中通过 SetHMirror 配置
    // 不在这里硬编码覆盖

    // 初始化预览图片的内存。预览 buffer 跨 Suspend/Resume 保留：
    // LVGL 持有 &preview_image_ 指针，释放后重分配会让界面读到旧地址。
    preview_image_.header.magic = LV_IMAGE_HEADER_MAGIC;
    preview_image_.header.cf = LV_COLOR_FORMAT_RGB565;
    preview_image_.header.flags = 0;

    switch (config.frame_size) {
        case FRAMESIZE_SVGA:
            preview_image_.header.w = 800;
            preview_image_.header.h = 600;
            break;
        case FRAMESIZE_VGA:
            preview_image_.header.w = 640;
            preview_image_.header.h = 480;
            break;
        case FRAMESIZE_QVGA:
            preview_image_.header.w = 320;
            preview_image_.header.h = 240;
            break;
        case FRAMESIZE_128X128:
            preview_image_.header.w = 128;
            preview_image_.header.h = 128;
            break;
        case FRAMESIZE_240X240:
            preview_image_.header.w = 240;
            preview_image_.header.h = 240;
            break;
        default:
            ESP_LOGE(TAG, "Unsupported frame size: %d, image preview will not be shown", config.frame_size);
            if (previous_preview != nullptr) {
                heap_caps_free(previous_preview);
            }
            preview_image_.data_size = 0;
            preview_image_.data = nullptr;
            return true;
    }

    preview_image_.header.stride = preview_image_.header.w * 2;
    preview_image_.data_size = preview_image_.header.w * preview_image_.header.h * 2;
    ESP_LOGI(TAG, "Camera preview buffer: width=%d height=%d stride=%d size=%u free_heap=%u free_psram=%u",
             preview_image_.header.w, preview_image_.header.h, preview_image_.header.stride,
             preview_image_.data_size, esp_get_free_heap_size(),
             heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    if (previous_preview != nullptr && previous_preview_cap >= preview_image_.data_size) {
        preview_image_.data = previous_preview;
    } else {
        if (previous_preview != nullptr) {
            heap_caps_free(previous_preview);
        }
        preview_image_.data = (uint8_t*)heap_caps_malloc(preview_image_.data_size, MALLOC_CAP_SPIRAM);
    }
    if (preview_image_.data == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate preview image buffer: size=%u free_psram=%u",
                 preview_image_.data_size, heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        return true;
    }
    ESP_LOGI(TAG, "Camera init successful");
    return true;
}

void Esp32Camera::ReleaseDriver() {
    ESP_LOGI(TAG, "Camera deinit start: initialized=%d fb=%p preview=%p",
             initialized_, fb_, preview_image_.data);
    if (encoder_thread_.joinable()) {
        encoder_thread_.join();
    }
    if (fb_) {
        esp_camera_fb_return(fb_);
        fb_ = nullptr;
    }
    // Keep preview_image_.data: LVGL stores &preview_image_ and may still
    // redraw it after Suspend(). ClearPreview() frees it explicitly.
    if (initialized_) {
        esp_camera_deinit();
        initialized_ = false;
    }
    board_camera_power_release();
    ESP_LOGI(TAG, "Camera deinit done");
}

Esp32Camera::~Esp32Camera() {
    ReleaseDriver();
    ClearPreview();
    FreeJpegCache();
}

void Esp32Camera::ClearPreview() {
    auto display = Board::GetInstance().GetDisplay();
    if (display != nullptr) {
        display->SetPreviewImage(nullptr);
    }
    if (preview_image_.data != nullptr) {
        heap_caps_free((void*)preview_image_.data);
        preview_image_.data = nullptr;
    }
    preview_image_.data_size = 0;
}

void Esp32Camera::FreeJpegCache() {
    if (jpeg_cache_ != nullptr) {
        heap_caps_free(jpeg_cache_);
        jpeg_cache_ = nullptr;
    }
    jpeg_cache_len_ = 0;
    jpeg_cache_cap_ = 0;
}

esp_err_t Esp32Camera::StoreJpegInRam(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (jpeg_cache_ == nullptr || jpeg_cache_cap_ < len) {
        FreeJpegCache();
        // 放 PSRAM：几十 KB 的 JPEG 一直留到下次拍照，放内部 SRAM 会把 WiFi/I2S 挤死。
        jpeg_cache_ = static_cast<uint8_t*>(
            heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (jpeg_cache_ == nullptr) {
            jpeg_cache_ = static_cast<uint8_t*>(
                heap_caps_malloc(len, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
        if (jpeg_cache_ == nullptr) {
            ESP_LOGE(TAG, "Failed to allocate JPEG RAM cache: len=%u free_internal=%u free_psram=%u",
                     (unsigned)len,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            return ESP_ERR_NO_MEM;
        }
        jpeg_cache_cap_ = len;
    }
    memcpy(jpeg_cache_, data, len);
    jpeg_cache_len_ = len;
    return ESP_OK;
}

esp_err_t Esp32Camera::EncodeFrameToRamCache(const camera_fb_t& frame, int quality) {
    FreeJpegCache();

    if (frame.format == PIXFORMAT_JPEG) {
        return StoreJpegInRam(frame.buf, frame.len);
    }

    // Growable PSRAM buffer filled by frame2jpg_cb.
    struct JpegBuilder {
        uint8_t* data = nullptr;
        size_t len = 0;
        size_t cap = 0;
        bool ok = true;
    } builder;

    bool encode_ok = frame2jpg_cb(const_cast<camera_fb_t*>(&frame), quality,
        [](void* arg, size_t /*index*/, const void* data, size_t len) -> unsigned int {
            auto* b = static_cast<JpegBuilder*>(arg);
            if (!b->ok || data == nullptr || len == 0) {
                return 0;
            }
            if (b->len + len > b->cap) {
                size_t new_cap = b->cap == 0 ? 16384 : b->cap;
                while (new_cap < b->len + len) {
                    new_cap *= 2;
                }
                uint8_t* grown = static_cast<uint8_t*>(
                    heap_caps_realloc(b->data, new_cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
                if (grown == nullptr) {
                    grown = static_cast<uint8_t*>(
                        heap_caps_realloc(b->data, new_cap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
                }
                if (grown == nullptr) {
                    b->ok = false;
                    return 0;
                }
                b->data = grown;
                b->cap = new_cap;
            }
            memcpy(b->data + b->len, data, len);
            b->len += len;
            return len;
        }, &builder);

    if (!encode_ok || !builder.ok || builder.data == nullptr || builder.len == 0) {
        ESP_LOGE(TAG, "Failed to encode frame into RAM JPEG cache");
        if (builder.data != nullptr) {
            heap_caps_free(builder.data);
        }
        return ESP_FAIL;
    }

    jpeg_cache_ = builder.data;
    jpeg_cache_len_ = builder.len;
    jpeg_cache_cap_ = builder.cap;
    ESP_LOGI(TAG, "JPEG cached in RAM: bytes=%u cap=%u psram=%d free_internal=%u",
             (unsigned)jpeg_cache_len_, (unsigned)jpeg_cache_cap_,
             esp_ptr_external_ram(jpeg_cache_) ? 1 : 0,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    return ESP_OK;
}

esp_err_t Esp32Camera::EncodeLastFrameToRam(int quality, bool suspend_camera) {
    if (!initialized_) {
        ESP_LOGE(TAG, "JPEG RAM encode requested before camera was initialized");
        return ESP_ERR_INVALID_STATE;
    }
    if (fb_ == nullptr || fb_->buf == nullptr || fb_->len == 0) {
        ESP_LOGE(TAG, "JPEG RAM encode requested without a captured frame");
        return ESP_ERR_INVALID_STATE;
    }
    if (encoder_thread_.joinable()) {
        encoder_thread_.join();
    }

    // Copy the live frame first so we can safely deinit the camera driver
    // after encode without mid-read pin stealing.
    camera_fb_t frame = *fb_;
    uint8_t* frame_copy = static_cast<uint8_t*>(
        heap_caps_malloc(fb_->len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (frame_copy == nullptr) {
        frame_copy = static_cast<uint8_t*>(
            heap_caps_malloc(fb_->len, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    if (frame_copy == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate frame copy for JPEG RAM encode: len=%u free_internal=%u",
                 (unsigned)fb_->len, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        return ESP_ERR_NO_MEM;
    }
    memcpy(frame_copy, fb_->buf, fb_->len);
    frame.buf = frame_copy;
    ESP_LOGI(TAG, "Camera frame copied for JPEG encode: %u bytes (suspend_after=%d)",
             (unsigned)fb_->len, suspend_camera ? 1 : 0);

    esp_err_t err = EncodeFrameToRamCache(frame, quality);
    heap_caps_free(frame_copy);

    if (err == ESP_OK && suspend_camera) {
        ReleaseDriver();
    }
    return err;
}

bool Esp32Camera::Suspend() {
    ReleaseDriver();
    return true;
}

bool Esp32Camera::Resume() {
    return InitializeDriver();
}

void Esp32Camera::SetExplainUrl(const std::string& url, const std::string& token) {
    {
        std::lock_guard<std::mutex> lock(explain_mutex_);
        explain_url_ = url;
        explain_token_ = token;
    }
    ESP_LOGI(TAG, "Camera explain URL configured: url_len=%u token=%s",
             (unsigned)url.size(), token.empty() ? "absent" : "present");
}

bool Esp32Camera::Capture() {
    // Keep the driver/DMA allocated across photos in one session. Idle and
    // standby call Suspend() once, so the next session reinitializes once;
    // photos inside a session only capture frames and reuse the same buffers.
    bool cold_start = false;
    if (!initialized_) {
        if (!InitializeDriver()) {
            ESP_LOGE(TAG, "Camera driver init failed before capture");
            return false;
        }
        cold_start = true;
    }
    if (encoder_thread_.joinable()) {
        ESP_LOGI(TAG, "Waiting for previous camera encoder thread before capture");
        encoder_thread_.join();
    }
    // Drop any previous photo's PSRAM JPEG so TF save / Explain use this capture.
    FreeJpegCache();

    auto start_time = esp_timer_get_time();
    // 刚上电的传感器前几帧曝光还没稳。
    int frames_to_get = cold_start ? 4 : 2;
    ESP_LOGI(TAG, "Camera capture start: frames_to_get=%d", frames_to_get);
    // Try to get a stable frame
    for (int i = 0; i < frames_to_get; i++) {
        if (fb_ != nullptr) {
            esp_camera_fb_return(fb_);
            fb_ = nullptr;
        }
        fb_ = esp_camera_fb_get();
        if (fb_ == nullptr) {
            ESP_LOGE(TAG, "Camera capture failed at frame %d/%d", i + 1, frames_to_get);
            return false;
        }
        ESP_LOGI(TAG, "Camera frame %d/%d: width=%d height=%d len=%u format=%d timestamp=%lld.%06lld",
                 i + 1, frames_to_get, fb_->width, fb_->height, (unsigned)fb_->len, fb_->format,
                 (long long)fb_->timestamp.tv_sec, (long long)fb_->timestamp.tv_usec);
    }
    auto end_time = esp_timer_get_time();
    ESP_LOGI(TAG, "Camera captured %d frames in %d ms", frames_to_get, int((end_time - start_time) / 1000));

    if (soft_hmirror_) {
        if (fb_->format == PIXFORMAT_RGB565 && fb_->width > 0 &&
            fb_->len >= fb_->width * fb_->height * 2) {
            auto* pixels = reinterpret_cast<uint16_t*>(fb_->buf);
            for (size_t y = 0; y < fb_->height; y++) {
                std::reverse(pixels + y * fb_->width, pixels + (y + 1) * fb_->width);
            }
        } else {
            ESP_LOGW(TAG, "Software h-mirror skipped: format=%d %ux%u len=%u", fb_->format,
                     (unsigned)fb_->width, (unsigned)fb_->height, (unsigned)fb_->len);
        }
    }

    // 如果预览图片 buffer 为空，则跳过预览
    // 但仍返回 true，因为此时图像可以上传至服务器
    if (preview_image_.data_size == 0) {
        ESP_LOGW(TAG, "Skip preview because of unsupported frame size");
        return true;
    }
    if (preview_image_.data == nullptr) {
        ESP_LOGE(TAG, "Preview image data is not initialized");
        return true;
    }
    // 显示预览图片
    auto display = Board::GetInstance().GetDisplay();
    if (display != nullptr) {
        if (fb_->format != PIXFORMAT_RGB565) {
            ESP_LOGE(TAG, "Preview expects RGB565 frame, got format=%d", fb_->format);
            return true;
        }
        if (fb_->len > preview_image_.data_size) {
            ESP_LOGE(TAG, "Preview buffer too small: fb_len=%u preview_size=%u",
                     (unsigned)fb_->len, preview_image_.data_size);
            return true;
        }
        auto src = (uint16_t*)fb_->buf;
        auto dst = (uint16_t*)preview_image_.data;
        size_t pixel_count = fb_->len / 2;
        for (size_t i = 0; i < pixel_count; i++) {
            // 交换每个16位字内的字节
            dst[i] = __builtin_bswap16(src[i]);
        }
        display->SetPreviewImage(&preview_image_);
        ESP_LOGI(TAG, "Camera preview updated: pixels=%u", (unsigned)pixel_count);
    } else {
        ESP_LOGW(TAG, "Skip camera preview because display is null");
    }
    return true;
}

esp_err_t Esp32Camera::CaptureToJpeg(std::vector<uint8_t>& out, int quality) {
    out.clear();
    if (!Capture()) {
        return ESP_FAIL;
    }
    esp_err_t err = EncodeLastFrameToRam(quality, false);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CaptureToJpeg: encode failed (%s)", esp_err_to_name(err));
        return err;
    }
    if (!HasCachedJpeg()) {
        return ESP_ERR_INVALID_STATE;
    }
    out.assign(jpeg_cache_, jpeg_cache_ + jpeg_cache_len_);
    // The job now owns the bytes; drop the camera's staging copy immediately.
    FreeJpegCache();
    ESP_LOGI(TAG, "CaptureToJpeg: %u bytes copied to job buffer", (unsigned)out.size());
    return ESP_OK;
}

bool Esp32Camera::SetHMirror(bool enabled) {
    hmirror_ = enabled;
    orientation_set_ = true;
    if (!initialized_) {
        return true;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s == nullptr) {
        ESP_LOGE(TAG, "Failed to get camera sensor");
        return false;
    }
    
    esp_err_t err = s->set_hmirror(s, enabled);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set horizontal mirror: %d", err);
        return false;
    }
    
    ESP_LOGI(TAG, "Camera horizontal mirror set to: %s", enabled ? "enabled" : "disabled");
    return true;
}

bool Esp32Camera::SetVFlip(bool enabled) {
    vflip_ = enabled;
    orientation_set_ = true;
    if (!initialized_) {
        return true;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s == nullptr) {
        ESP_LOGE(TAG, "Failed to get camera sensor");
        return false;
    }
    
    esp_err_t err = s->set_vflip(s, enabled);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set vertical flip: %d", err);
        return false;
    }
    
    ESP_LOGI(TAG, "Camera vertical flip set to: %s", enabled ? "enabled" : "disabled");
    return true;
}

esp_err_t Esp32Camera::EncodeLastFrameAsJpeg(std::string& output, int quality, bool suspend_camera) {
    output.clear();
    if (HasCachedJpeg()) {
        output.assign(reinterpret_cast<const char*>(jpeg_cache_), jpeg_cache_len_);
        if (suspend_camera && initialized_) {
            ReleaseDriver();
        }
        return ESP_OK;
    }

    esp_err_t err = EncodeLastFrameToRam(quality, suspend_camera);
    if (err != ESP_OK) {
        return err;
    }
    output.assign(reinterpret_cast<const char*>(jpeg_cache_), jpeg_cache_len_);
    return ESP_OK;
}

/**
 * @brief 将摄像头捕获的图像发送到远程服务器进行AI分析和解释
 * 
 * 该函数将当前摄像头缓冲区中的图像编码为JPEG格式，并通过HTTP POST请求
 * 以multipart/form-data的形式发送到指定的解释服务器。服务器将根据提供的
 * 问题对图像进行AI分析并返回结果。
 * 
 * 实现特点：
 * - 使用独立线程编码JPEG，与主线程分离
 * - 采用分块传输编码(chunked transfer encoding)优化内存使用
 * - 通过队列机制实现编码线程和发送线程的数据同步
 * - 支持设备ID、客户端ID和认证令牌的HTTP头部配置
 * 
 * @param question 要向AI提出的关于图像的问题，将作为表单字段发送
 * @return std::string 服务器返回的JSON格式响应字符串
 *         成功时包含AI分析结果，失败时包含错误信息
 *         格式示例：{"success": true, "result": "分析结果"}
 *                  {"success": false, "message": "错误信息"}
 * 
 * @note 调用此函数前必须先调用SetExplainUrl()设置服务器URL
 * @note 函数会等待之前的编码线程完成后再开始新的处理
 * @warning 如果摄像头缓冲区为空或网络连接失败，将返回错误信息
 */
std::string Esp32Camera::Explain(const std::string& question) {
    if (!HasCachedJpeg()) {
        if (!initialized_) {
            ESP_LOGE(TAG, "Camera explain requested before camera was initialized");
            return "{\"success\": false, \"message\": \"Camera is not initialized\"}";
        }
        if (fb_ == nullptr) {
            ESP_LOGE(TAG, "Camera explain requested without a captured frame");
            return "{\"success\": false, \"message\": \"No camera frame captured\"}";
        }
        esp_err_t encode_err = EncodeLastFrameToRam(80, false);
        if (encode_err != ESP_OK) {
            return "{\"success\": false, \"message\": \"Failed to encode photo\"}";
        }
    }
    return ExplainJpeg(jpeg_cache_, jpeg_cache_len_, question, nullptr);
}

std::string Esp32Camera::ExplainJpeg(const uint8_t* jpeg_data, size_t jpeg_len,
                                     const std::string& question,
                                     const std::atomic<bool>* cancel) {
    auto is_cancelled = [cancel]() {
        return cancel != nullptr && cancel->load(std::memory_order_relaxed);
    };
    if (is_cancelled()) {
        return "{\"success\": false, \"message\": \"cancelled\"}";
    }
    if (jpeg_data == nullptr || jpeg_len == 0) {
        return "{\"success\": false, \"message\": \"No JPEG buffer\"}";
    }

    std::string explain_url;
    std::string explain_token;
    {
        std::lock_guard<std::mutex> lock(explain_mutex_);
        explain_url = explain_url_;
        explain_token = explain_token_;
    }
    if (explain_url.empty()) {
        ESP_LOGE(TAG, "Camera explain URL is not configured");
        return "{\"success\": false, \"message\": \"Image explain URL or token is not set\"}";
    }

    ESP_LOGI(TAG, "Camera explain start: jpeg=%u bytes question_len=%u url_len=%u camera_init=%d",
             (unsigned)jpeg_len, (unsigned)question.size(), (unsigned)explain_url.size(),
             initialized_ ? 1 : 0);

    auto network = Board::GetInstance().GetNetwork();
    if (network == nullptr) {
        ESP_LOGE(TAG, "Camera explain failed because network is null");
        return "{\"success\": false, \"message\": \"Network is not available\"}";
    }
    auto http = network->CreateHttp(3);
    if (http == nullptr) {
        ESP_LOGE(TAG, "Camera explain failed because HTTP client is null");
        return "{\"success\": false, \"message\": \"HTTP client is not available\"}";
    }

    std::string boundary = "----ESP32_CAMERA_BOUNDARY";
    // A stalled 4G HTTP request otherwise holds the process-wide HTTP session
    // for ~30s, delaying the next photo and every other HTTP user.
    http->SetTimeout(10000);
    http->SetHeader("Device-Id", SystemInfo::GetMacAddress().c_str());
    http->SetHeader("Client-Id", Board::GetInstance().GetUuid().c_str());
    if (!explain_token.empty()) {
        http->SetHeader("Authorization", "Bearer " + explain_token);
    }
    http->SetHeader("Content-Type", "multipart/form-data; boundary=" + boundary);
    http->SetHeader("Transfer-Encoding", "chunked");
    ESP_LOGI(TAG, "Camera explain HTTP open: method=POST url_len=%u token=%s",
             (unsigned)explain_url.size(), explain_token.empty() ? "absent" : "present");
    if (is_cancelled()) {
        return "{\"success\": false, \"message\": \"cancelled\"}";
    }
    if (!http->Open("POST", explain_url)) {
        ESP_LOGE(TAG, "Failed to connect to explain URL");
        return "{\"success\": false, \"message\": \"Failed to connect to explain URL\"}";
    }

    {
        std::string question_field;
        question_field += "--" + boundary + "\r\n";
        question_field += "Content-Disposition: form-data; name=\"question\"\r\n";
        question_field += "\r\n";
        question_field += question + "\r\n";
        http->Write(question_field.c_str(), question_field.size());
    }
    {
        std::string file_header;
        file_header += "--" + boundary + "\r\n";
        file_header += "Content-Disposition: form-data; name=\"file\"; filename=\"camera.jpg\"\r\n";
        file_header += "Content-Type: image/jpeg\r\n";
        file_header += "\r\n";
        http->Write(file_header.c_str(), file_header.size());
    }

    // Stream the job-owned JPEG in fixed-size chunks (no second encode).
    constexpr size_t kChunk = 2048;
    size_t total_sent = 0;
    for (size_t offset = 0; offset < jpeg_len; offset += kChunk) {
        if (is_cancelled()) {
            ESP_LOGW(TAG, "Camera explain cancelled during upload");
            http->Close();
            return "{\"success\": false, \"message\": \"cancelled\"}";
        }
        size_t n = jpeg_len - offset;
        if (n > kChunk) {
            n = kChunk;
        }
        http->Write(reinterpret_cast<const char*>(jpeg_data + offset), n);
        total_sent += n;
    }

    if (is_cancelled()) {
        http->Close();
        return "{\"success\": false, \"message\": \"cancelled\"}";
    }
    {
        std::string multipart_footer;
        multipart_footer += "\r\n--" + boundary + "--\r\n";
        http->Write(multipart_footer.c_str(), multipart_footer.size());
    }
    http->Write("", 0);
    ESP_LOGI(TAG, "Camera explain upload finished: bytes=%u, waiting for HTTP status",
             (unsigned)total_sent);

    // Keep the full timeout here: a slow but valid vision response can take
    // 6-8s on 4G. The 3s experiment turned those into local upload failures
    // (result_len=55). Cancellation is handled by CancelPhotoJob; the HTTP
    // session must be aborted on cancel instead of shortening this timeout.
    http->SetTimeout(10000);

    if (is_cancelled()) {
        http->Close();
        return "{\"success\": false, \"message\": \"cancelled\"}";
    }
    if (http->GetStatusCode() != 200) {
        ESP_LOGE(TAG, "Failed to upload photo, status code: %d", http->GetStatusCode());
        http->Close();
        return "{\"success\": false, \"message\": \"Failed to upload photo\"}";
    }

    std::string result = http->ReadAll();
    http->Close();
    if (is_cancelled()) {
        return "{\"success\": false, \"message\": \"cancelled\"}";
    }

    size_t remain_stack_size = uxTaskGetStackHighWaterMark(nullptr);
    ESP_LOGI(TAG, "Explain compressed size=%u, remain stack size=%u, question=%s\n%s",
             (unsigned)total_sent, (unsigned)remain_stack_size, question.c_str(), result.c_str());
    return result;
}
