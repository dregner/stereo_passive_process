#pragma once

#include <chrono>
#include <ctime>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace passive_stereo_capture
{

inline std::filesystem::path createCaptureDirectory(const std::filesystem::path & output_dir,
    std::chrono::system_clock::time_point requested_at)
{
    namespace fs = std::filesystem;
    const auto time = std::chrono::system_clock::to_time_t(requested_at);
    std::tm local_time{};
    char timestamp[32]{};
    if (!localtime_r(&time, &local_time) ||
        std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M", &local_time) == 0)
        throw std::runtime_error("Could not format capture timestamp");

    const auto parent = fs::absolute(output_dir);
    fs::create_directories(parent);
    auto dir = parent / timestamp;
    for (unsigned int suffix = 1; ; ++suffix) {
        std::error_code error;
        if (fs::create_directory(dir, error))
            return dir;
        if (error && error != std::errc::file_exists)
            throw fs::filesystem_error("Could not create capture directory", dir, error);
        dir = parent / (std::string(timestamp) + "_" + std::to_string(suffix));
    }
}

}  // namespace passive_stereo_capture
