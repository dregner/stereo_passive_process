#pragma once

#include "passive_stereo_capture/common/frame_metadata.hpp"
#include <cstdint>
#include <filesystem>

#include <opencv2/core/mat.hpp>

namespace passive_stereo_capture
{

class RawSnapshotWriter
{
public:
    explicit RawSnapshotWriter(const std::filesystem::path & output_dir);

    const std::filesystem::path & directory() const { return directory_; }
    void save(const cv::Mat & left_bayer, const cv::Mat & right_bayer,
              const FrameMetadata & left_metadata = {}, const FrameMetadata & right_metadata = {},
              const cv::Mat & left_processed_rgb = {}, const cv::Mat & right_processed_rgb = {});

private:
    std::filesystem::path directory_;
    std::uint64_t next_index_{0};
};

}  // namespace passive_stereo_capture
