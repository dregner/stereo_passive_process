#pragma once

#include <thread>
#include <atomic>
#include <memory>
#include <string>
#include <chrono>
#include <functional>
#include <map>
#include <optional>
#include "passive_stereo_capture/mavlink/mavlink_vision.hpp"

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Transform.h>

#include <System.h>

#include <sophus/se3.hpp>
#include <opencv2/imgproc.hpp>

#include "passive_stereo_capture/common/stereo_frame.hpp"
#include "passive_stereo_capture/common/bounded_queue.hpp"
#include "passive_stereo_capture/common/queued_publisher.hpp"
#include "passive_stereo_capture/common/worker_metrics.hpp"
#include "passive_stereo_capture/common/rate_limiter.hpp"

namespace passive_stereo_capture
{

/// Wraps ORB-SLAM3 stereo tracking in a dedicated thread.
///
/// Converts Bayer on CPU when no GPU grayscale input is available.
/// SLAM resizes by scale_factor and optionally applies grayscale CLAHE before tracking.
class SlamWorker
{
public:
    struct Config {
        std::string voc_file;
        std::string settings_file;
        double scale_factor{1.0};
        std::string frame_id{"map"};
        std::string parent_frame_id{"base_link"};
        std::string child_frame_id{"Passive/left_camera_link"};
        bool enu_publish{true};
        bool tf_publish{false};
        double cloud_pub_hz{2.0};
        double path_pub_hz{2.0};
        double tracked_image_hz{10.0};
        double clahe_clip{2.0};
        int    clahe_tiles{8};
        bool   clahe_enabled{false};
        bool   color_correction{false};
        bool   output_srgb{false};
        cv::Matx33f ccm_left{cv::Matx33f::eye()};
        cv::Matx33f ccm_right{cv::Matx33f::eye()};
        std::string profile_left_serial, profile_right_serial;
        std::function<void(VisionSample)> vision_sink;
        std::function<std::optional<Eigen::Isometry3d>(uint64_t)> ekf_pose_at;
        std::string trace_path; ///< Optional tracking timing/state CSV
    };

    using PosePub   = rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr;
    using CloudPub  = rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr;
    using PathPub   = rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr;
    using ImagePub  = rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr;

    SlamWorker(
        rclcpp::Node * node,
        PosePub  pub_pose,
        CloudPub pub_cloud,
        PathPub  pub_path,
        const Config & cfg,
        ImagePub pub_tracked_image = nullptr);

    ~SlamWorker();

    void push(StereoFramePtr frame);
    void start();
    void stop();

    /// Thread-safe reset: applied at the top of the next run() iteration.
    void reset();

    int lastTrackingState() const { return last_tracking_state_.load(); }
    uint64_t processedFrames() const { return processed_frames_.load(); }
    uint64_t receivedFrames() const { return received_frames_.load(); }
    uint64_t inputErrors() const { return input_errors_.load(); }

    uint64_t droppedFrames() const { return queue_.dropped(); }
    uint64_t droppedClouds() const { return pub_cloud_.dropped(); }
    uint64_t droppedPaths() const { return pub_path_.dropped(); }
    uint64_t droppedTrackedImages() const { return tracked_images_.dropped(); }
    const char * poseStatus() const { return pose_status_.load(); }
    double processingMs() const { return metrics_.process_ms.load(); }
    double receiptAgeMs() const { return metrics_.receipt_age_ms.load(); }

private:
    void run();
    const char * publishPose(const Sophus::SE3f & se3, const rclcpp::Time & stamp, int tracking_state);
    void publishCloud(const rclcpp::Time & stamp, ORB_SLAM3::Map * map);
    void queueTrackedImage(const rclcpp::Time & stamp);
    void publishTrackedImages();
    tf2::Transform sophusToTf(const Sophus::SE3f & pose);
    void tryLookupTf();

    static const tf2::Matrix3x3 kOrbToRosEnu;

    rclcpp::Node * node_;
    PosePub  pub_pose_;
    QueuedPublisher<sensor_msgs::msg::PointCloud2> pub_cloud_;
    QueuedPublisher<nav_msgs::msg::Path> pub_path_;
    ImagePub pub_tracked_image_;
    RateLimiter tracked_image_limiter_;
    struct TrackedImage {
        cv::Mat image;
        rclcpp::Time stamp;
    };
    BoundedQueue<TrackedImage> tracked_images_{1};
    std::thread tracked_image_thread_;
    Config   cfg_;
    cv::Size calibrated_input_size_;

    std::shared_ptr<tf2_ros::Buffer>               tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener>    tf_listener_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    struct SlamDeleter {
        void operator()(ORB_SLAM3::System * s) const {
            if (s) { s->Shutdown(); delete s; }
        }
    };
    std::unique_ptr<ORB_SLAM3::System, SlamDeleter> slam_;

    tf2::Transform T_base_cam_;
    tf2::Transform initial_offset_;
    bool tf_cached_{false};
    bool initial_offset_set_{false};
    uint64_t vision_epoch_{0};
    bool vision_tracking_{false};
    std::optional<unsigned long> map_origin_;
    std::map<unsigned long, tf2::Transform> map_alignments_;
    int map_big_change_{0};

    nav_msgs::msg::Path path_msg_;
    RateLimiter path_limiter_;

    rclcpp::Time last_cloud_pub_;
    bool         last_cloud_pub_init_{false};

    std::atomic<bool> reset_requested_{false};
    std::atomic<int>  last_tracking_state_{-1};
    std::atomic<const char *> pose_status_{"starting"};
    std::atomic<uint64_t> processed_frames_{0};
    std::atomic<uint64_t> received_frames_{0};
    std::atomic<uint64_t> input_errors_{0};

    cv::Ptr<cv::CLAHE> clahe_gray_{cv::createCLAHE(cfg_.clahe_clip, cv::Size(cfg_.clahe_tiles, cfg_.clahe_tiles))};

    BoundedQueue<StereoFramePtr> queue_{1, /*drop_oldest=*/true};
    WorkerMetrics metrics_;
    std::thread       thread_;
    std::atomic<bool> running_{false};
};

}  // namespace passive_stereo_capture
