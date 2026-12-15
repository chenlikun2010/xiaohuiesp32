#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

#include <esp_err.h>
#include <sdmmc_cmd.h>

enum class TfCardFileFormat {
    Text,
    Json,
    Base64,
};

class TfCardStorage {
public:
    TfCardStorage() = default;
    ~TfCardStorage();

    esp_err_t Mount();
    void Unmount();
    bool IsMounted() const;

    // out_errno (optional): POSIX errno from the failing fopen/fwrite/fclose.
    // Zero means the failure happened before file I/O (e.g. mount failed), so
    // callers can distinguish "card gone" from "filesystem rejected write".
    esp_err_t WriteFile(const std::string& path, const uint8_t* data, size_t length,
                        bool append = false, int* out_errno = nullptr);
    esp_err_t WriteTextFile(const std::string& path, const std::string& content, bool append = false);
    esp_err_t WriteFormattedFile(const std::string& path, const std::string& content,
                                 TfCardFileFormat format, bool append = false);
    esp_err_t ReadTextFile(const std::string& path, size_t max_bytes, std::string& output);
    esp_err_t ListDirectory(const std::string& path, std::string& output_json, size_t max_entries = 64);
    std::string StatusJson() const;

    static TfCardFileFormat ParseFormat(const std::string& format);
    static const char* GuessContentType(const std::string& path);

private:
    esp_err_t ResolvePath(const std::string& path, std::string& full_path) const;
    esp_err_t EnsureParentDirectory(const std::string& full_path) const;
    esp_err_t DecodeBase64(const std::string& input, std::string& output) const;

    mutable std::mutex mutex_;
    sdmmc_card_t* card_ = nullptr;
    bool mounted_ = false;
    bool bus_initialized_ = false;
};
