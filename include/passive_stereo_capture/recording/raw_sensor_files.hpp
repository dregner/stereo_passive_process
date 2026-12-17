#pragma once

#include "passive_stereo_capture/common/stereo_frame.hpp"

#include <filesystem>

#include <sensor_msgs/msg/point_cloud2.hpp>

namespace passive_stereo_capture
{

void writeStereoPair(const std::filesystem::path & directory, const StereoFrame & frame,
    bool save_color = false);
void writeSonarCloud(const std::filesystem::path & directory, const sensor_msgs::msg::PointCloud2 & cloud);

}  // namespace passive_stereo_capture
