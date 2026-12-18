#include "passive_stereo_capture/recording/raw_snapshot.hpp"
#include "passive_stereo_capture/recording/capture_directory.hpp"

#include <algorithm>
#include <array>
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

void writePng(const fs::path & path, const cv::Mat & image, int conversion)
{
    cv::Mat bgr;
    cv::cvtColor(image, bgr, conversion);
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
    const FrameMetadata & left_metadata, const FrameMetadata & right_metadata,
    const cv::Mat & left_processed_rgb, const cv::Mat & right_processed_rgb)
{
    if (left_bayer.empty() || right_bayer.empty() ||
        left_bayer.type() != CV_8UC1 || right_bayer.type() != CV_8UC1)
        throw std::invalid_argument("Expected a raw BayerRG8 stereo pair");

    const bool save_processed = !left_processed_rgb.empty() || !right_processed_rgb.empty();
    if (save_processed &&
        (left_processed_rgb.type() != CV_8UC3 || left_processed_rgb.size() != left_bayer.size() ||
         right_processed_rgb.type() != CV_8UC3 || right_processed_rgb.size() != right_bayer.size()))
        throw std::invalid_argument("Expected a native-resolution RGB8 stereo pair");

    std::array<fs::path, 6> paths;
    const size_t count = save_processed ? paths.size() : 4;
    while (true) {
        std::ostringstream name;
        name.imbue(std::locale::classic());
        name << std::setfill('0') << std::setw(3) << next_index_;
        const auto left = directory_ / "left" / ("L" + name.str());
        const auto right = directory_ / "right" / ("R" + name.str());
        paths = {left.string() + ".png", right.string() + ".png",
                 left.string() + ".json", right.string() + ".json",
                 left.string() + "_processed.png", right.string() + "_processed.png"};
        if (std::none_of(paths.begin(), paths.begin() + count, [](const fs::path & path) {
                return fs::exists(fs::symlink_status(path));
            }))
            break;
        ++next_index_;
    }

    std::array<fs::path, 6> temp_paths;
    std::transform(paths.begin(), paths.begin() + count, temp_paths.begin(), [](const fs::path & path) {
        if (path.extension() == ".json")
            return fs::path(path.string() + ".partial");
        return path.parent_path() / (path.stem().string() + ".partial.png");
    });
    auto writeMetadata = [](const fs::path & path, FrameMetadata metadata) {
        metadata["saved_encoding"] = "PNG_color";
        metadata["saved_processing"] = "OpenCV_COLOR_BayerRGGB2BGR_legacy_snapshot";
        std::ofstream output;
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(path);
        output << metadataJson(metadata) << '\n';
        output.close();
    };
    const auto & [left, right, left_json, right_json, left_processed, right_processed] = temp_paths;
    size_t committed = 0;
    try {
        writePng(left, left_bayer, cv::COLOR_BayerRGGB2BGR);
        writePng(right, right_bayer, cv::COLOR_BayerRGGB2BGR);
        writeMetadata(left_json, left_metadata);
        writeMetadata(right_json, right_metadata);
        if (save_processed) {
            writePng(left_processed, left_processed_rgb, cv::COLOR_RGB2BGR);
            writePng(right_processed, right_processed_rgb, cv::COLOR_RGB2BGR);
        }
        for (; committed < count; ++committed)
            fs::rename(temp_paths[committed], paths[committed]);
    } catch (...) {
        std::error_code ignored;
        for (size_t i = committed; i < count; ++i)
            fs::remove(temp_paths[i], ignored);
        for (size_t i = 0; i < committed; ++i)
            fs::remove(paths[i], ignored);
        throw;
    }
    ++next_index_;
}

}  // namespace passive_stereo_capture
