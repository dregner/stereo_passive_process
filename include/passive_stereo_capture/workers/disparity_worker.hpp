#pragma once

#include <thread>
#include <atomic>
#include <memory>
#include <optional>
#include <vector>
#include <cstdint>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <cuda_runtime.h>
#include <retinify/retinify.hpp>
#include "passive_stereo_capture/processing/clahe_processor.hpp"
#include "passive_stereo_capture/common/stereo_frame.hpp"
#include "passive_stereo_capture/common/bounded_queue.hpp"
#include "passive_stereo_capture/common/queued_publisher.hpp"
#include "passive_stereo_capture/common/rate_limiter.hpp"
#include "passive_stereo_capture/common/worker_metrics.hpp"
#include "passive_stereo_capture/processing/stereo_calib.hpp"

namespace passive_stereo_capture
{

/// Runs Retinify GPU stereo in a dedicated thread.
/// Input: RGB8 stereo pair (left/right).
/// Output: dense coloured PointCloud2 and/or compressed disparity visualizer.
class DisparityWorker
{
public:
    struct Config {
        std::string backend{"retinify"};
        std::string depth_mode{"accurate"};   ///< "fast" | "balanced" | "accurate"
        double max_dist{15.0};                 ///< metres; 0 = no limit
        double sampling_factor{1.0};           ///< point cloud decimation (0-1]
        double crop_factor{1.0};               ///< central crop fraction (0-1]
        double min_confidence{0.35};
        int    confidence_radius{2};
        double confidence_alpha{2.0};
        bool   publish_confidence{true};
        std::string frame_id{"Passive/left_camera_link"};
        double clahe_clip{2.0};    ///< Lab luminance CLAHE clip limit (applied after resize)
        int    clahe_tiles{8};     ///< Lab luminance CLAHE tile grid size
        bool   clahe_enabled{false};
        int width{0};                         ///< 0/0 = native; positive pair = software resize
        int height{0};
        double cloud_hz{3.0};       ///< Max frequency to publish pointcloud
        size_t cloud_max_points{40000};  ///< 0 = no point budget
        double process_hz{10.0};   ///< 0 = every available pair; positive = bound inference work
        int nice{5};              ///< Linux CPU scheduling niceness for background depth work
        std::string trace_path;   ///< Optional per-frame CSV profiling
        double image_hz{10.0};     ///< Max frequency to publish disparity visualization
    };

    using PointCloud2Pub     = rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr;
    using CompressedImagePub = rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr;

    DisparityWorker(
        PointCloud2Pub pub_cloud,
        CompressedImagePub pub_disp_img,
        const StereoCalib & rectifier,
        const Config & cfg);

    ~DisparityWorker();

    void push(StereoFramePtr frame);
    void start();
    void stop();

    bool hasSubscribers() const {
        return pub_cloud_.hasSubscribers() || (pub_disp_img_ && pub_disp_img_->get_subscription_count() > 0);
    }
    uint64_t processedFrames() const { return processed_frames_.load(); }

    uint64_t publishedClouds() const { return pub_cloud_.published(); }
    uint64_t droppedClouds() const { return pub_cloud_.dropped(); }
    uint64_t emptyClouds() const { return empty_clouds_.load(); }
    uint64_t droppedFrames() const { return queue_.dropped(); }
    double processingMs() const { return metrics_.process_ms.load(); }
    double receiptAgeMs() const { return metrics_.receipt_age_ms.load(); }

private:
    /// Packed point layouts
    struct PointXYZRGB      { float x, y, z; uint32_t rgb; };
    struct PointXYZRGBConf  { float x, y, z; uint32_t rgb; float conf; };

    bool initPipeline(uint32_t width, uint32_t height);

    size_t compactCloud(
        const float * xyz, const uint8_t * img_rgb,
        uint32_t W, uint32_t H,
        int u0, int v0, int u1, int v1, int step,
        float max_dist_sq, int img_step,
        void * out_buf, bool with_conf,
        const float * disp, int disp_step,
        int conf_radius, float conf_alpha, float min_conf);

    bool prepareInput(const StereoFramePtr & frame, bool device_input,
        cv::Mat & left_rgb, cv::Mat & right_rgb, uint32_t & width, uint32_t & height);
    void publishDisparity(const rclcpp::Time & stamp,
        const float * disparity, uint32_t width, uint32_t height);
    std::optional<size_t> publishPointCloud(const rclcpp::Time & stamp,
        const float * disparity, bool disparity_retrieved, uint32_t width, uint32_t height);
    void run();

    QueuedPublisher<sensor_msgs::msg::PointCloud2> pub_cloud_;
    CompressedImagePub pub_disp_img_;

    Config             cfg_;
    StereoCalib        calib_;
    cv::Ptr<cv::CLAHE> clahe_{cv::createCLAHE(cfg_.clahe_clip, cv::Size(cfg_.clahe_tiles, cfg_.clahe_tiles))};

    retinify::Pipeline pipeline_;
    bool               pipeline_init_{false};
    uint32_t           pipeline_W_{0};  // cached pipeline width — detect resolution changes
    uint32_t           pipeline_H_{0};

    float * h_pinned_disp_{nullptr};
    size_t  pinned_disp_bytes_{0};
    float * h_pinned_xyz_{nullptr};
    size_t  pinned_xyz_bytes_{0};
    std::vector<float>   cpu_disp_buf_;

    // Pre-allocated point output buffer (reused every frame)
    std::vector<uint8_t> cpu_point_buf_;

    // Buffer for rectified left RGB image from Retinify
    uint8_t * h_pinned_rect_left_{nullptr};
    size_t    pinned_rect_left_bytes_{0};
    cv::Mat   rect_left_rgb_;

    // Disparity image preview buffer
    std::vector<uchar> disp_jpeg_buf_;
    RateLimiter cloud_limiter_, image_limiter_, process_limiter_;

    BoundedQueue<StereoFramePtr> queue_{1, /*drop_oldest=*/true};
    WorkerMetrics metrics_;
    std::thread       thread_;
    std::atomic<bool> running_{false};
    std::atomic<uint64_t> processed_frames_{0};
    std::atomic<uint64_t> empty_clouds_{0};
};

}  // namespace passive_stereo_capture
