#include "tf_card_storage.h"

#include "config.h"

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/unistd.h>
#include <vector>

#include <driver/gpio.h>
#include <driver/sdspi_host.h>
#include <esp_check.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_vfs_fat.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <mbedtls/base64.h>

namespace {
constexpr const char* TAG = "TfCardStorage";

std::string JsonEscape(const std::string& value) {
    std::string escaped;
    escaped.reserve(value.size() + 8);
    for (char ch : value) {
        switch (ch) {
            case '\\': escaped += "\\\\"; break;
            case '"': escaped += "\\\""; break;
            case '\b': escaped += "\\b"; break;
            case '\f': escaped += "\\f"; break;
            case '\n': escaped += "\\n"; break;
            case '\r': escaped += "\\r"; break;
            case '\t': escaped += "\\t"; break;
            default:
                if (static_cast<unsigned char>(ch) < 0x20) {
                    char buf[7];
                    snprintf(buf, sizeof(buf), "\\u%04x", ch);
                    escaped += buf;
                } else {
                    escaped += ch;
                }
                break;
        }
    }
    return escaped;
}

bool HasSafePathSegments(const std::string& path) {
    if (path.find(':') != std::string::npos) {
        return false;
    }

    size_t start = 0;
    while (start < path.size()) {
        size_t end = path.find('/', start);
        if (end == std::string::npos) {
            end = path.size();
        }
        std::string segment = path.substr(start, end - start);
        if (segment == "." || segment == "..") {
            return false;
        }
        start = end + 1;
    }
    return true;
}

void ResetTfSpiPins() {
    const gpio_num_t pins[] = {
        TF_CARD_SPI_MOSI_PIN,
        TF_CARD_SPI_MISO_PIN,
        TF_CARD_SPI_SCLK_PIN,
        TF_CARD_SPI_CS_PIN,
    };
    for (gpio_num_t pin : pins) {
        if (pin != GPIO_NUM_NC) {
            gpio_reset_pin(pin);
        }
    }
    if (TF_CARD_SPI_CS_PIN != GPIO_NUM_NC) {
        gpio_set_pull_mode(TF_CARD_SPI_CS_PIN, GPIO_PULLUP_ONLY);
    }
    if (TF_CARD_SPI_MISO_PIN != GPIO_NUM_NC) {
        gpio_set_pull_mode(TF_CARD_SPI_MISO_PIN, GPIO_PULLUP_ONLY);
    }
}
} // namespace

TfCardStorage::~TfCardStorage() {
    Unmount();
}

esp_err_t TfCardStorage::Mount() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mounted_) {
        return ESP_OK;
    }

    ResetTfSpiPins();
    vTaskDelay(pdMS_TO_TICKS(20));

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = TF_CARD_SPI_HOST;
    host.max_freq_khz = TF_CARD_SPI_FREQ_KHZ;

    spi_bus_config_t bus_cfg = {};
    bus_cfg.mosi_io_num = TF_CARD_SPI_MOSI_PIN;
    bus_cfg.miso_io_num = TF_CARD_SPI_MISO_PIN;
    bus_cfg.sclk_io_num = TF_CARD_SPI_SCLK_PIN;
    bus_cfg.quadwp_io_num = GPIO_NUM_NC;
    bus_cfg.quadhd_io_num = GPIO_NUM_NC;
    bus_cfg.max_transfer_sz = 4096;

    esp_err_t ret = spi_bus_initialize(TF_CARD_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret == ESP_OK) {
        bus_initialized_ = true;
    } else if (ret == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "SPI bus already initialized, continue mounting TF card");
        bus_initialized_ = false;
    } else {
        ESP_LOGE(TAG, "Failed to initialize TF SPI bus: %s", esp_err_to_name(ret));
        return ret;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.host_id = TF_CARD_SPI_HOST;
    slot_config.gpio_cs = TF_CARD_SPI_CS_PIN;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
    mount_config.format_if_mount_failed = TF_CARD_FORMAT_IF_FAIL;
    mount_config.max_files = TF_CARD_MAX_FILES;
    // Larger clusters shrink the FAT table -> much faster one-time FAT32 format on a
    // 64GB card over the marginal shared SPI bus. Fine for image storage.
    mount_config.allocation_unit_size = 64 * 1024;

    ret = esp_vfs_fat_sdspi_mount(TF_CARD_MOUNT_POINT, &host, &slot_config, &mount_config, &card_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount TF card at %s: %s", TF_CARD_MOUNT_POINT, esp_err_to_name(ret));
        if (bus_initialized_) {
            spi_bus_free(TF_CARD_SPI_HOST);
            bus_initialized_ = false;
        }
        card_ = nullptr;
        return ret;
    }

    mounted_ = true;
    ESP_LOGI(TAG, "TF card mounted at %s, name=%s", TF_CARD_MOUNT_POINT, card_->cid.name);
    sdmmc_card_print_info(stdout, card_);
    return ESP_OK;
}

void TfCardStorage::Unmount() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mounted_) {
        esp_vfs_fat_sdcard_unmount(TF_CARD_MOUNT_POINT, card_);
        mounted_ = false;
        card_ = nullptr;
        ESP_LOGI(TAG, "TF card unmounted");
    }
    if (bus_initialized_) {
        spi_bus_free(TF_CARD_SPI_HOST);
        bus_initialized_ = false;
    }
}

bool TfCardStorage::IsMounted() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return mounted_;
}

esp_err_t TfCardStorage::WriteFile(const std::string& path, const uint8_t* data, size_t length,
                                   bool append, int* out_errno) {
    if (out_errno != nullptr) {
        *out_errno = 0;
    }
    if (path.empty() || (data == nullptr && length > 0)) {
        return ESP_ERR_INVALID_ARG;
    }

    ESP_RETURN_ON_ERROR(Mount(), TAG, "mount failed");

    std::lock_guard<std::mutex> lock(mutex_);
    std::string full_path;
    ESP_RETURN_ON_ERROR(ResolvePath(path, full_path), TAG, "invalid path");
    ESP_RETURN_ON_ERROR(EnsureParentDirectory(full_path), TAG, "mkdir failed");

    FILE* file = fopen(full_path.c_str(), append ? "ab" : "wb");
    if (file == nullptr && errno == EINVAL) {
        // FATFS without LFN rejects names longer than 8.3 (e.g. YYYYMMDD_HHMMSS.jpg).
        // Fall back to a short 8.3 name under the same parent directory.
        const size_t slash = full_path.rfind('/');
        std::string parent = (slash == std::string::npos) ? std::string(TF_CARD_MOUNT_POINT)
                                                         : full_path.substr(0, slash);
        char short_name[32];
        snprintf(short_name, sizeof(short_name), "P%08lX.JPG",
                 static_cast<unsigned long>(esp_timer_get_time() & 0xffffffffUL));
        std::string short_path = parent + "/" + short_name;
        ESP_LOGW(TAG, "Open %s failed (errno=EINVAL), retry short name %s",
                 full_path.c_str(), short_path.c_str());
        full_path = short_path;
        file = fopen(full_path.c_str(), append ? "ab" : "wb");
    }
    if (file == nullptr) {
        const int open_errno = errno;
        ESP_LOGE(TAG, "Failed to open %s: errno=%d", full_path.c_str(), open_errno);
        if (out_errno != nullptr) {
            *out_errno = open_errno;
        }
        return ESP_FAIL;
    }

    errno = 0;
    size_t written = fwrite(data, 1, length, file);
    const int write_errno = errno;
    errno = 0;
    int close_ret = fclose(file);
    const int close_errno = errno;
    if (written != length || close_ret != 0) {
        const int io_errno = (write_errno != 0) ? write_errno : close_errno;
        ESP_LOGE(TAG, "Failed to write %s: written=%u expected=%u close=%d errno=%d",
                 full_path.c_str(), static_cast<unsigned>(written), static_cast<unsigned>(length),
                 close_ret, io_errno);
        if (out_errno != nullptr) {
            *out_errno = io_errno;
        }
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Wrote %u bytes to %s", static_cast<unsigned>(written), full_path.c_str());
    return ESP_OK;
}

esp_err_t TfCardStorage::WriteTextFile(const std::string& path, const std::string& content, bool append) {
    return WriteFile(path, reinterpret_cast<const uint8_t*>(content.data()), content.size(), append);
}

esp_err_t TfCardStorage::WriteFormattedFile(const std::string& path, const std::string& content,
                                            TfCardFileFormat format, bool append) {
    if (format == TfCardFileFormat::Base64) {
        std::string decoded;
        ESP_RETURN_ON_ERROR(DecodeBase64(content, decoded), TAG, "base64 decode failed");
        return WriteFile(path, reinterpret_cast<const uint8_t*>(decoded.data()), decoded.size(), append);
    }

    return WriteTextFile(path, content, append);
}

esp_err_t TfCardStorage::ReadTextFile(const std::string& path, size_t max_bytes, std::string& output) {
    if (path.empty()) {
        return ESP_ERR_INVALID_ARG;
    }

    ESP_RETURN_ON_ERROR(Mount(), TAG, "mount failed");

    std::lock_guard<std::mutex> lock(mutex_);
    std::string full_path;
    ESP_RETURN_ON_ERROR(ResolvePath(path, full_path), TAG, "invalid path");

    FILE* file = fopen(full_path.c_str(), "rb");
    if (file == nullptr) {
        ESP_LOGE(TAG, "Failed to open %s: errno=%d", full_path.c_str(), errno);
        return ESP_FAIL;
    }

    std::vector<char> buffer(max_bytes + 1);
    size_t read_len = fread(buffer.data(), 1, max_bytes, file);
    bool read_error = ferror(file);
    fclose(file);
    if (read_error) {
        ESP_LOGE(TAG, "Failed to read %s: errno=%d", full_path.c_str(), errno);
        return ESP_FAIL;
    }

    output.assign(buffer.data(), read_len);
    return ESP_OK;
}

esp_err_t TfCardStorage::ListDirectory(const std::string& path, std::string& output_json, size_t max_entries) {
    ESP_RETURN_ON_ERROR(Mount(), TAG, "mount failed");

    std::lock_guard<std::mutex> lock(mutex_);
    std::string full_path;
    ESP_RETURN_ON_ERROR(ResolvePath(path.empty() ? "/" : path, full_path), TAG, "invalid path");

    DIR* dir = opendir(full_path.c_str());
    if (dir == nullptr) {
        ESP_LOGE(TAG, "Failed to open dir %s: errno=%d", full_path.c_str(), errno);
        return ESP_FAIL;
    }

    output_json = "{\"path\":\"";
    output_json += JsonEscape(path.empty() ? "/" : path);
    output_json += "\",\"entries\":[";

    size_t count = 0;
    bool first = true;
    struct dirent* entry = nullptr;
    while ((entry = readdir(dir)) != nullptr && count < max_entries) {
        std::string child_path = full_path;
        if (!child_path.empty() && child_path.back() != '/') {
            child_path += "/";
        }
        child_path += entry->d_name;

        struct stat st = {};
        bool has_stat = stat(child_path.c_str(), &st) == 0;
        if (!first) {
            output_json += ",";
        }
        first = false;
        output_json += "{\"name\":\"";
        output_json += JsonEscape(entry->d_name);
        output_json += "\",\"type\":\"";
        output_json += (has_stat && S_ISDIR(st.st_mode)) ? "directory" : "file";
        output_json += "\",\"size\":";
        output_json += has_stat ? std::to_string(static_cast<long long>(st.st_size)) : "0";
        output_json += "}";
        count++;
    }
    closedir(dir);

    output_json += "],\"truncated\":";
    output_json += (entry != nullptr) ? "true" : "false";
    output_json += "}";
    return ESP_OK;
}

std::string TfCardStorage::StatusJson() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::string json = "{\"mounted\":";
    json += mounted_ ? "true" : "false";
    json += ",\"mount_point\":\"" TF_CARD_MOUNT_POINT "\"";
    json += ",\"host\":";
    json += std::to_string(static_cast<int>(TF_CARD_SPI_HOST));
    json += ",\"mosi\":";
    json += std::to_string(static_cast<int>(TF_CARD_SPI_MOSI_PIN));
    json += ",\"sclk\":";
    json += std::to_string(static_cast<int>(TF_CARD_SPI_SCLK_PIN));
    json += ",\"miso\":";
    json += std::to_string(static_cast<int>(TF_CARD_SPI_MISO_PIN));
    json += ",\"cs\":";
    json += std::to_string(static_cast<int>(TF_CARD_SPI_CS_PIN));
    if (card_ != nullptr) {
        json += ",\"card_name\":\"";
        json += JsonEscape(card_->cid.name);
        json += "\",\"capacity_mb\":";
        uint64_t sectors = static_cast<uint64_t>(card_->csd.capacity);
        uint64_t sector_size = static_cast<uint64_t>(card_->csd.sector_size);
        json += std::to_string((sectors * sector_size) / (1024 * 1024));
    }
    json += "}";
    return json;
}

TfCardFileFormat TfCardStorage::ParseFormat(const std::string& format) {
    std::string lower = format;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });
    if (lower == "base64" || lower == "jpg" || lower == "jpeg" || lower == "png" || lower == "binary") {
        return TfCardFileFormat::Base64;
    }
    if (lower == "json") {
        return TfCardFileFormat::Json;
    }
    return TfCardFileFormat::Text;
}

const char* TfCardStorage::GuessContentType(const std::string& path) {
    auto dot = path.find_last_of('.');
    if (dot == std::string::npos) {
        return "application/octet-stream";
    }
    std::string ext = path.substr(dot + 1);
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });
    if (ext == "jpg" || ext == "jpeg") return "image/jpeg";
    if (ext == "png") return "image/png";
    if (ext == "json") return "application/json";
    if (ext == "txt" || ext == "log") return "text/plain";
    if (ext == "csv") return "text/csv";
    return "application/octet-stream";
}

esp_err_t TfCardStorage::ResolvePath(const std::string& path, std::string& full_path) const {
    std::string normalized = path;
    std::replace(normalized.begin(), normalized.end(), '\\', '/');

    const std::string mount_point = TF_CARD_MOUNT_POINT;
    if (normalized.rfind(mount_point, 0) == 0) {
        normalized = normalized.substr(mount_point.size());
    }

    while (!normalized.empty() && normalized.front() == '/') {
        normalized.erase(normalized.begin());
    }

    if (!HasSafePathSegments(normalized)) {
        return ESP_ERR_INVALID_ARG;
    }

    full_path = mount_point;
    if (!normalized.empty()) {
        full_path += "/";
        full_path += normalized;
    }
    return ESP_OK;
}

esp_err_t TfCardStorage::EnsureParentDirectory(const std::string& full_path) const {
    const std::string mount_point = TF_CARD_MOUNT_POINT;
    size_t slash = full_path.find('/', mount_point.size() + 1);
    while (slash != std::string::npos) {
        std::string dir = full_path.substr(0, slash);
        if (mkdir(dir.c_str(), 0775) != 0 && errno != EEXIST) {
            ESP_LOGE(TAG, "Failed to create dir %s: errno=%d", dir.c_str(), errno);
            return ESP_FAIL;
        }
        slash = full_path.find('/', slash + 1);
    }
    return ESP_OK;
}

esp_err_t TfCardStorage::DecodeBase64(const std::string& input, std::string& output) const {
    if (input.empty()) {
        output.clear();
        return ESP_OK;
    }

    size_t decoded_len = 0;
    int ret = mbedtls_base64_decode(nullptr, 0, &decoded_len,
                                    reinterpret_cast<const unsigned char*>(input.data()), input.size());
    if (ret != MBEDTLS_ERR_BASE64_BUFFER_TOO_SMALL) {
        ESP_LOGE(TAG, "Failed to measure base64 payload: ret=%d", ret);
        return ESP_ERR_INVALID_ARG;
    }

    output.resize(decoded_len);
    ret = mbedtls_base64_decode(reinterpret_cast<unsigned char*>(output.data()), output.size(), &decoded_len,
                                reinterpret_cast<const unsigned char*>(input.data()), input.size());
    if (ret != 0) {
        ESP_LOGE(TAG, "Failed to decode base64 payload: ret=%d", ret);
        output.clear();
        return ESP_ERR_INVALID_ARG;
    }
    output.resize(decoded_len);
    return ESP_OK;
}
