#include "passive_stereo_capture/pipeline/passive_stereo_node.hpp"
#include "passive_stereo_capture/processing/gpu_image_processor.hpp"
#include "passive_stereo_capture/processing/bayer_preview.hpp"
#include "passive_stereo_capture/processing/clahe_processor.hpp"
#include "passive_stereo_capture/processing/color_correction.hpp"
#include "passive_stereo_capture/processing/spinnaker_color_correction.hpp"
#include <cstring>
#include <algorithm>

namespace passive_stereo_capture
{
namespace
{
Spinnaker::CCMSettings sdkSettings(const cv::Matx33f & matrix)
{
    return spinnakerCcmSettings(std::vector<double>(matrix.val, matrix.val + 9));
}
}  // namespace

void PassiveStereoNode::publishRawFrame(const StereoFramePtr & frame)
{
    // DDS allocation/copy/send stays outside the acquisition and sync threads.
    const auto publish = [&](const cv::Mat & image, const FrameMetadata & metadata, const auto & image_pub,
                             const auto & metadata_pub) {
        if (image_pub->get_subscription_count() > 0) {
            auto message = std::make_unique<sensor_msgs::msg::Image>();
            message->header.stamp = frame->stamp;
            message->header.frame_id = "camera_" + metadata.at("serial") + "_optical_frame";
            // Packed Bayer needs a custom encoding. Consumers of image_raw
            // must unpack; standard viewers can subscribe to the JPEG preview.
            message->encoding = bayerFormat(metadata.at("pixel_format")).encoding;
            message->height = image.rows;
            message->width = std::stoul(metadata.at("width"));
            message->step = image.cols;
            message->is_bigendian = false;
            message->data.resize(image.total());
            for (int row = 0; row < image.rows; ++row)
                std::memcpy(message->data.data() + row * message->step, image.ptr(row), image.cols);
            image_pub->publish(std::move(message));
        }
        if (metadata_pub->get_subscription_count() > 0) {
            std_msgs::msg::String message;
            message.data = metadataJson(metadata);
            metadata_pub->publish(message);
        }
    };
    publish(frame->left_raw, frame->left_metadata, raw_left_pub_, metadata_left_pub_);
    publish(frame->right_raw, frame->right_metadata, raw_right_pub_, metadata_right_pub_);
}

bool PassiveStereoNode::convertCpuFrame(StereoFrame & frame, Spinnaker::ImageProcessor & processor)
{
    if (raw_bayer_mode_) {
        try {
            const auto left_bgr = bayerPreview(frame.left_raw, frame.left_metadata, processor);
            const auto right_bgr = bayerPreview(frame.right_raw, frame.right_metadata, processor);
            cv::cvtColor(left_bgr, frame.left_rgb, cv::COLOR_BGR2RGB);
            cv::cvtColor(right_bgr, frame.right_rgb, cv::COLOR_BGR2RGB);
        } catch (const std::exception & e) {
            RCLCPP_ERROR(get_logger(), "CPU Bayer conversion failed: %s", e.what());
            return false;
        }
    } else {
        cv::cvtColor(frame.left_raw, frame.left_rgb, cv::COLOR_BayerRGGB2RGB);
        cv::cvtColor(frame.right_raw, frame.right_rgb, cv::COLOR_BayerRGGB2RGB);
    }
    return true;
}

void PassiveStereoNode::correctCpuFrame(StereoFrame & frame, bool sdk_ccm,
                                        const Spinnaker::CCMSettings & left_settings,
                                        const Spinnaker::CCMSettings & right_settings)
{
    if (sdk_ccm) {
        correctRgbSpinnaker(frame.left_rgb, left_settings);
        correctRgbSpinnaker(frame.right_rgb, right_settings);
    } else {
        correctRgb(frame.left_rgb, color_correction_enabled_ ? color_ccm_left_ : cv::Matx33f::eye(),
                   color_output_srgb_);
        correctRgb(frame.right_rgb, color_correction_enabled_ ? color_ccm_right_ : cv::Matx33f::eye(),
                   color_output_srgb_);
    }
}

bool PassiveStereoNode::useSdkColorCorrection() const
{
    return color_correction_enabled_ && !color_output_srgb_ &&
           get_parameter("color_correction_backend").as_string() == "spinnaker";
}

void PassiveStereoNode::processSnapshotColor(StereoFrame & frame)
{
    if (get_parameter("color_conversion_backend").as_string() == "cuda") {
        GpuProcessingConfig config;
        config.color_correction = color_correction_enabled_;
        config.output_srgb = color_output_srgb_;
        config.ccm_left = color_ccm_left_;
        config.ccm_right = color_ccm_right_;
        // Request the corrected RGB outputs at native size, before rectification.
        GpuImageProcessor processor(config);
        const auto gpu = processor.process(frame.left_raw, frame.left_metadata,
            frame.right_raw, frame.right_metadata, /*depth=*/true, /*preview=*/false);
        downloadGpuImage(*gpu->left, gpu->ready, frame.left_rgb, cudaStreamPerThread);
        downloadGpuImage(*gpu->right, gpu->ready, frame.right_rgb, cudaStreamPerThread);
    } else {
        Spinnaker::ImageProcessor processor;
        if (!convertCpuFrame(frame, processor))
            throw std::runtime_error("CPU Bayer conversion failed for color snapshot");
        const bool sdk_ccm = useSdkColorCorrection();
        Spinnaker::CCMSettings left_settings, right_settings;
        if (sdk_ccm) {
            left_settings = sdkSettings(color_ccm_left_);
            right_settings = sdkSettings(color_ccm_right_);
        }
        if (color_correction_enabled_ || color_output_srgb_)
            correctCpuFrame(frame, sdk_ccm, left_settings, right_settings);
    }
    if (!raw_bayer_mode_) {
        cv::Ptr<cv::CLAHE> clahe;
        if (clahe_config_.enabled) {
            const auto tiles = clahe_config_.tiles;
            clahe = cv::createCLAHE(clahe_config_.clip, cv::Size(tiles, tiles));
        }
        frame.left_rgb = enhanceRgbLab(frame.left_rgb, clahe, /*denoise_shadows=*/true);
        frame.right_rgb = enhanceRgbLab(frame.right_rgb, clahe, /*denoise_shadows=*/true);
    }
}

void PassiveStereoNode::preprocessThread()
{
    // Packed Bayer is unpacked and color corrected once, then shared by consumers.
    std::unique_ptr<GpuImageProcessor> gpu_processor;
    GpuProcessingConfig gpu_config;
    RateLimiter gpu_depth_limiter, gpu_preview_limiter;
    Spinnaker::ImageProcessor preview_processor;
    bool use_cuda = get_parameter("color_conversion_backend").as_string() == "cuda";
    const bool sdk_ccm = !use_cuda && useSdkColorCorrection();
    Spinnaker::CCMSettings left_settings, right_settings;
    try {
        if (use_cuda) {
            auto & config = gpu_config;
            config.color_correction = color_correction_enabled_;
            config.output_srgb = color_output_srgb_;
            config.slam_output_srgb = slam_output_srgb_;
            config.lab_shadow_preview = !shadow_cameras_[0].serial.empty();
            std::copy(shadow_cameras_.begin(), shadow_cameras_.end(), config.shadow_cameras);
            config.ccm_left = color_ccm_left_;
            config.ccm_right = color_ccm_right_;
            config.clahe = clahe_config_.enabled;
            config.clahe_clip = clahe_config_.clip;
            config.clahe_tiles = clahe_config_.tiles;
            config.depth_width = get_parameter("depth_width").as_int();
            config.depth_height = get_parameter("depth_height").as_int();
            config.preview_width = get_parameter("preview_width").as_int();
            config.preview_height = get_parameter("preview_height").as_int();
        }
        if (sdk_ccm) {
            left_settings = sdkSettings(color_ccm_left_);
            right_settings = sdkSettings(color_ccm_right_);
        }
    } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "Image processing initialization failed: %s", e.what());
        rclcpp::shutdown();
        return;
    }
    while (preprocess_running_.load()) {
        StereoFramePtr raw_frame;
        if (!preprocess_queue_.pop(raw_frame)) continue;
        if (raw_bayer_mode_) {
            try {
                publishRawFrame(raw_frame);
            } catch (const std::exception & e) {
                RCLCPP_WARN(get_logger(), "Raw publish failed: %s", e.what());
            }
        }
        auto color_frame = std::make_shared<StereoFrame>(*raw_frame);
        if (use_cuda) {
            const double stamp = raw_frame->stamp.seconds();
            const double depth_hz = get_parameter("depth_process_hz").as_double();
            const double preview_hz = get_parameter("preview_fps").as_double();
            const bool depth = disp_worker_ && disp_worker_->hasSubscribers() &&
                               (depth_hz <= 0 || gpu_depth_limiter.ready(stamp, depth_hz));
            const bool preview = prev_worker_ && prev_worker_->hasSubscribers() &&
                                 (preview_hz <= 0 || gpu_preview_limiter.ready(stamp, preview_hz));
            if (!depth && !preview && !slam_gpu_input_) continue;
            try {
                if (!gpu_processor) gpu_processor = std::make_unique<GpuImageProcessor>(gpu_config);
                color_frame->gpu = gpu_processor->process(raw_frame->left_raw, raw_frame->left_metadata,
                                                          raw_frame->right_raw, raw_frame->right_metadata,
                                                          depth, preview, slam_gpu_input_);
                if (slam_gpu_input_) slam_worker_->push(color_frame);
                if (depth) disp_worker_->push(color_frame);
                if (preview) prev_worker_->push(color_frame);
                continue;
            } catch (const std::exception & e) {
                RCLCPP_ERROR(get_logger(), "CUDA preprocessing failed, continuing on CPU: %s", e.what());
                gpu_processor.reset();
                use_cuda = false;
            }
        }
        if (slam_gpu_input_) slam_worker_->push(raw_frame);
        if (!disp_worker_ && !prev_worker_) continue;
        try {
            if (!convertCpuFrame(*color_frame, preview_processor)) continue;
            if (color_correction_enabled_ || color_output_srgb_)
                correctCpuFrame(*color_frame, sdk_ccm, left_settings, right_settings);
        } catch (const std::exception & e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                "CPU preview/depth processing failed: %s", e.what());
            continue;
        }
        if (disp_worker_) disp_worker_->push(color_frame);
        if (prev_worker_) prev_worker_->push(color_frame);
    }
}

} // namespace passive_stereo_capture
