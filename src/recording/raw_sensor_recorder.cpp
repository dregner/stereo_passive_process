#include "passive_stereo_capture/recording/raw_sensor_recorder.hpp"
#include "passive_stereo_capture/recording/capture_directory.hpp"
#include "passive_stereo_capture/recording/raw_sensor_files.hpp"

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <utility>

#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>

namespace passive_stereo_capture
{

RawSensorRecorder::RawSensorRecorder(rclcpp::Node & node, const std::filesystem::path & output_dir,
    std::size_t capacity, const std::string & sonar_topic)
: logger_(node.get_logger()), queue_(std::make_shared<BoundedQueue<Record>>(capacity, false))
{
    if (output_dir.empty())
        throw std::invalid_argument("raw_image_output_dir must be set");

    sonar_ = node.create_subscription<Cloud>(sonar_topic, rclcpp::SensorDataQoS(),
        [queue = queue_](Cloud::ConstSharedPtr cloud) { queue->push(std::move(cloud)); });

    directory_ = createCaptureDirectory(output_dir, std::chrono::system_clock::now());
    for (const char * folder : {"left", "right", "sonar"}) {
        std::filesystem::create_directory(directory_ / folder);
    }

    worker_ = std::jthread([this](std::stop_token stop) { writeRecords(stop); });
    RCLCPP_INFO(logger_, "Recording raw stereo and sonar to %s", directory_.c_str());
}

RawSensorRecorder::~RawSensorRecorder()
{
    sonar_.reset();
    queue_->shutdown();
    worker_.request_stop();
    worker_.join();
}

void RawSensorRecorder::push(std::shared_ptr<const StereoFrame> frame)
{
    queue_->push(std::move(frame));
}

void RawSensorRecorder::writeRecords(std::stop_token stop)
{
    rclcpp::Clock steady_clock(RCL_STEADY_TIME);
    uint64_t stereo_pairs = 0;
    uint64_t sonar_clouds = 0;
    uint64_t rejected = 0;
    uint64_t reported_drops = 0;

    try {
        while (!stop.stop_requested() || queue_->size() != 0) {
            Record record;
            if (!queue_->pop(record)) {
                continue;
            }
            try {
                if (const auto * frame = std::get_if<std::shared_ptr<const StereoFrame>>(&record)) {
                    writeStereoPair(directory_, **frame);
                    ++stereo_pairs;
                } else {
                    writeSonarCloud(directory_ / "sonar", *std::get<Cloud::ConstSharedPtr>(record));
                    ++sonar_clouds;
                }
            } catch (const std::invalid_argument & error) {
                ++rejected;
                RCLCPP_WARN_THROTTLE(logger_, steady_clock, 5000,
                    "Skipping invalid raw recording input: %s", error.what());
            }

            const auto dropped = queue_->dropped();
            if (dropped != reported_drops) {
                RCLCPP_WARN_THROTTLE(logger_, steady_clock, 5000,
                    "Recorder queue full. %llu incoming records dropped so far",
                    static_cast<unsigned long long>(dropped));
                reported_drops = dropped;
            }
        }
    } catch (const std::exception & error) {
        queue_->shutdown();
        const auto pending = queue_->size();
        Record discarded;
        while (queue_->pop(discarded)) {}
        RCLCPP_ERROR(logger_, "Recording stopped with %zu queued records discarded: %s",
            pending, error.what());
    }

    RCLCPP_INFO(logger_, "Recording finished with %llu stereo pairs, %llu sonar clouds, %llu rejected records and %llu queue drops",
        static_cast<unsigned long long>(stereo_pairs),
        static_cast<unsigned long long>(sonar_clouds),
        static_cast<unsigned long long>(rejected),
        static_cast<unsigned long long>(queue_->dropped()));
}

}  // namespace passive_stereo_capture
