#pragma once

#include "passive_stereo_capture/common/bounded_queue.hpp"
#include "passive_stereo_capture/common/stereo_frame.hpp"

#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <variant>

#include <rclcpp/logger.hpp>
#include <rclcpp/subscription.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace rclcpp
{
class Node;
}

namespace passive_stereo_capture
{

class RawSensorRecorder
{
public:
    RawSensorRecorder(rclcpp::Node & node, const std::filesystem::path & output_dir,
        std::size_t capacity, const std::string & sonar_topic);
    ~RawSensorRecorder();

    void push(std::shared_ptr<const StereoFrame> frame);

private:
    using Cloud = sensor_msgs::msg::PointCloud2;
    using Record = std::variant<std::shared_ptr<const StereoFrame>, Cloud::ConstSharedPtr>;

    void writeRecords(std::stop_token stop);

    rclcpp::Logger logger_;
    std::shared_ptr<BoundedQueue<Record>> queue_;
    rclcpp::Subscription<Cloud>::SharedPtr sonar_;
    std::filesystem::path directory_;
    std::jthread worker_;
};

}  // namespace passive_stereo_capture
