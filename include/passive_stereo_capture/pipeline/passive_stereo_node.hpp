#pragma once

#include <array>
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

#include "passive_stereo_capture/capture/spinnaker_grabber.hpp"
#include "passive_stereo_capture/processing/gpu_image_processor.hpp"
#include "passive_stereo_capture/processing/stereo_calib.hpp"
#include "passive_stereo_capture/workers/slam_worker.hpp"
#include "passive_stereo_capture/mavlink/mavlink_worker.hpp"
#include "passive_stereo_capture/workers/disparity_worker.hpp"
#include "passive_stereo_capture/workers/preview_worker.hpp"
#include "passive_stereo_capture/capture/gpio_trigger.hpp"
#include "passive_stereo_capture/capture/pwm_trigger.hpp"
#include "passive_stereo_capture/common/bounded_queue.hpp"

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
    void configureImages();
    void configureTrigger();
    void validateBackends();
    void loadCalibration();
    void readFeatureFlags();
    void startSlam();
    void startDisparity();
    void startPreview();
    void initRawPublishers();
    void startRecording();
    void startCameras();
    void startTriggers();
    void initSnapshots();
    void startReporting();
    std::string topicName(const std::string & topic) const;
    void publishRawFrame(const StereoFramePtr & frame);

    void onStereoFrame(const RawFrame & left, const RawFrame & right);
    void preprocessThread();
    void processSnapshotColor(StereoFrame & frame);
    bool useSdkColorCorrection() const;
    bool convertCpuFrame(StereoFrame & frame, Spinnaker::ImageProcessor & processor);
    void correctCpuFrame(StereoFrame & frame, bool sdk_ccm,
        const Spinnaker::CCMSettings & left_settings, const Spinnaker::CCMSettings & right_settings);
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

    struct ClaheConfig {
        bool enabled{false};
        double clip{2.0};
        int tiles{8};
    } clahe_config_;

    bool raw_bayer_mode_{false};
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr raw_left_pub_, raw_right_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr metadata_left_pub_, metadata_right_pub_;
    bool color_correction_enabled_{false};
    bool color_output_srgb_{false};
    bool slam_output_srgb_{false};
    bool slam_gpu_input_{false};
    cv::Matx33f color_ccm_left_{cv::Matx33f::eye()};
    cv::Matx33f color_ccm_right_{cv::Matx33f::eye()};
    std::array<ShadowCameraProfile, 2> shadow_cameras_;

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
