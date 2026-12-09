#pragma once

#include <memory>
#include <string>
#include <thread>
#include <atomic>
#include <condition_variable>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "spinnaker_grabber.hpp"
#include "stereo_calib.hpp"
#include "slam_worker.hpp"
#include "mavlink_worker.hpp"
#include "disparity_worker.hpp"
#include "preview_worker.hpp"
#include "gpio_trigger.hpp"
#include "pwm_trigger.hpp"
#include "clahe_processor.hpp"
#include "bounded_queue.hpp"

#include <opencv2/imgproc.hpp>

namespace passive_stereo_capture
{

class RawSensorRecorder;
class RawSnapshotWriter;

/// Top-level ROS 2 node for the passive stereo capture pipeline.
class PassiveStereoNode : public rclcpp::Node
{
public:
    explicit PassiveStereoNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});
    ~PassiveStereoNode() override;

private:
    void declareParameters();
    void init();

    void onStereoFrame(const RawFrame & left, const RawFrame & right);
    void preprocessThread();
    void reportTimerCallback();
    void stopPipeline();
    void startMavlink(bool send_vision, bool align_to_ekf);

    void onSlamReset(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> res);
    void onSaveRawImages(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> res);
    void onToggleMavlinkVision(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                               std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    // ── Workers ────────────────────────────────────────────────────────────────
    std::unique_ptr<SpinnakerGrabber>  grabber_;
    std::unique_ptr<StereoCalib>       calib_;
    std::unique_ptr<MavlinkWorker>     mavlink_worker_;
    // Published once, either at startup or on the first toggle. SLAM stops before the worker.
    std::atomic<MavlinkWorker *>       mavlink_worker_for_slam_{nullptr};
    std::unique_ptr<SlamWorker>        slam_worker_;
    std::unique_ptr<DisparityWorker>   disp_worker_;
    std::unique_ptr<PreviewWorker>     prev_worker_;
    std::unique_ptr<RawSensorRecorder> raw_recorder_;
    std::unique_ptr<GpioTrigger>       gpio_trigger_;
    std::unique_ptr<PwmTrigger>        pwm_trigger_;

    bool raw_bayer_mode_{false};
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr raw_left_pub_, raw_right_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr metadata_left_pub_, metadata_right_pub_;
    bool color_correction_enabled_{false};
    bool color_output_srgb_{false};
    cv::Matx33f color_ccm_left_{cv::Matx33f::eye()};
    cv::Matx33f color_ccm_right_{cv::Matx33f::eye()};

    // ── CLAHE ─────────────────────────────────────────────────────────────────
    cv::Ptr<cv::CLAHE> clahe_;

    // ── Preprocess queue ───────────────────────────────────────────────────────
    BoundedQueue<StereoFramePtr> preprocess_queue_{1, /*drop_oldest=*/true};
    std::thread           preprocess_thread_;
    std::atomic<bool>     preprocess_running_{false};

    std::chrono::steady_clock::time_point last_report_{std::chrono::steady_clock::now()};
    uint64_t last_report_pairs_{0};
    rclcpp::TimerBase::SharedPtr report_timer_;

    // ── Services ───────────────────────────────────────────────────────────────
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr toggle_mavlink_vision_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_raw_images_srv_;
    std::unique_ptr<RawSnapshotWriter> raw_snapshot_writer_;
    std::mutex raw_snapshot_mutex_;
    std::condition_variable raw_snapshot_ready_;
    bool raw_snapshot_requested_{false};
    StereoFramePtr raw_snapshot_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr snapshot_sonar_sub_;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr snapshot_sonar_;

    // ── Feature flags ──────────────────────────────────────────────────────────
    bool slam_enabled_{true};
    bool disp_enabled_{true};
    bool prev_enabled_{true};
    bool trigger_enabled_{false};
};

}  // namespace passive_stereo_capture
