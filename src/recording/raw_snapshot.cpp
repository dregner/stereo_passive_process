#include "passive_stereo_capture/recording/raw_snapshot.hpp"
#include "passive_stereo_capture/recording/capture_directory.hpp"

#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace passive_stereo_capture
{
namespace
{
namespace fs = std::filesystem;

void writeRawPng(const fs::path & path, const cv::Mat & bayer)
{
    cv::Mat bgr;
    cv::cvtColor(bayer, bgr, cv::COLOR_BayerRGGB2BGR);
    if (!cv::imwrite(path.string(), bgr, {cv::IMWRITE_PNG_COMPRESSION, 0}))
        throw std::runtime_error("Could not write PNG: " + path.string());
}
}  // namespace

RawSnapshotWriter::RawSnapshotWriter(const fs::path & output_dir)
{
    if (output_dir.empty())
        throw std::invalid_argument("raw_image_output_dir must be set");

    directory_ = createCaptureDirectory(output_dir, std::chrono::system_clock::now());
    try {
        fs::create_directory(directory_ / "left");
        fs::create_directory(directory_ / "right");
    } catch (...) {
        std::error_code ignored;
        fs::remove_all(directory_, ignored);
        throw;
    }
}

void RawSnapshotWriter::save(const cv::Mat & left_bayer, const cv::Mat & right_bayer,
    const FrameMetadata & left_metadata, const FrameMetadata & right_metadata)
{
    if (left_bayer.empty() || right_bayer.empty() ||
        left_bayer.type() != CV_8UC1 || right_bayer.type() != CV_8UC1)
        throw std::invalid_argument("Expected a raw BayerRG8 stereo pair");

    fs::path left, right;
    while (true) {
        std::ostringstream name;
        name.imbue(std::locale::classic());
        name << std::setfill('0') << std::setw(3) << next_index_ << ".png";
        const auto filename = name.str();
        left = directory_ / "left" / ("L" + filename);
        right = directory_ / "right" / ("R" + filename);
        if (!fs::exists(fs::symlink_status(left)) && !fs::exists(fs::symlink_status(right)))
            break;
        ++next_index_;
    }

    const auto left_temp = left.parent_path() / (left.stem().string() + ".partial.png");
    const auto right_temp = right.parent_path() / (right.stem().string() + ".partial.png");
    auto left_json = left; left_json.replace_extension(".json");
    auto right_json = right; right_json.replace_extension(".json");
    const fs::path left_json_temp = left_json.string() + ".partial";
    const fs::path right_json_temp = right_json.string() + ".partial";
    auto writeMetadata = [](const fs::path & path, FrameMetadata metadata) {
        metadata["saved_encoding"] = "PNG_color";
        metadata["saved_processing"] = "OpenCV_COLOR_BayerRGGB2BGR_legacy_snapshot";
        std::ofstream output;
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(path);
        output << metadataJson(metadata) << '\n';
        output.close();
    };
    bool left_saved = false, right_saved = false, left_json_saved = false;
    try {
        writeRawPng(left_temp, left_bayer);
        writeRawPng(right_temp, right_bayer);
        writeMetadata(left_json_temp, left_metadata);
        writeMetadata(right_json_temp, right_metadata);
        fs::rename(left_temp, left);
        left_saved = true;
        fs::rename(right_temp, right);
        right_saved = true;
        fs::rename(left_json_temp, left_json);
        left_json_saved = true;
        fs::rename(right_json_temp, right_json);
    } catch (...) {
        std::error_code ignored;
        fs::remove(left_temp, ignored);
        fs::remove(right_temp, ignored);
        fs::remove(left_json_temp, ignored);
        fs::remove(right_json_temp, ignored);
        if (left_saved) fs::remove(left, ignored);
        if (right_saved) fs::remove(right, ignored);
        if (left_json_saved) fs::remove(left_json, ignored);
        throw;
    }
    ++next_index_;
}

}  // namespace passive_stereo_capture
