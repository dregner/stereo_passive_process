#include "passive_stereo_capture/pipeline/passive_stereo_node.hpp"
#include "passive_stereo_capture/recording/raw_sensor_recorder.hpp"
#include "passive_stereo_capture/recording/raw_snapshot.hpp"
#include "passive_stereo_capture/processing/color_correction.hpp"
#include "passive_stereo_capture/processing/camera_color_profile.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace passive_stereo_capture
{
void PassiveStereoNode::init()
{
    configureImages();
    configureTrigger();
    validateBackends();
    loadCalibration();
    readFeatureFlags();

    const bool send_vision = get_parameter("mavlink_enabled").as_bool();
    const bool align_to_ekf = get_parameter("slam_ekf_alignment").as_bool();
    if (send_vision || align_to_ekf) startMavlink(send_vision, align_to_ekf);
    startSlam();
    startDisparity();
    startPreview();
    initRawPublishers();

    preprocess_running_.store(true);
    preprocess_thread_ = std::thread(&PassiveStereoNode::preprocessThread, this);
    startRecording();
    startCameras();
    startTriggers(); // Both cameras must be armed before emitting pulses.
    initSnapshots();
    startReporting();
}

std::string PassiveStereoNode::topicName(const std::string & topic) const
{
    return "/" + get_parameter("namespace").as_string() + "/" + topic;
}

void PassiveStereoNode::configureImages()
{
    const auto acquisition_mode = get_parameter("acquisition_mode").as_string();
    if (acquisition_mode != "legacy" && acquisition_mode != "raw_bayer")
        throw std::invalid_argument("acquisition_mode must be legacy or raw_bayer");
    raw_bayer_mode_ = acquisition_mode == "raw_bayer";
    color_correction_enabled_ = get_parameter("color_correction_enabled").as_bool();
    const auto left_profile = get_parameter("color_profile_left").as_string();
    const auto right_profile = get_parameter("color_profile_right").as_string();
    const bool profiles = !left_profile.empty() || !right_profile.empty();
    const auto transfer = get_parameter("color_output_transfer").as_string();
    if (transfer != "auto" && transfer != "linear" && transfer != "srgb")
        throw std::invalid_argument("color_output_transfer must be auto, linear or srgb");
    color_output_srgb_ = transfer == "srgb" || (transfer == "auto" && profiles);
    slam_output_srgb_ = color_output_srgb_ || (transfer == "auto" && raw_bayer_mode_);
    if (profiles) {
        if (left_profile.empty())
            throw std::invalid_argument("color_profile_left is required when color_profile_right is set");
        if (right_profile.empty())
            throw std::invalid_argument("color_profile_right is required when color_profile_left is set");
        color_correction_enabled_ = true;
    }
    if (color_correction_enabled_) {
        const auto backend = get_parameter("color_correction_backend").as_string();
        if (backend != "spinnaker" && backend != "opencv")
            throw std::invalid_argument("color_correction_backend must be spinnaker or opencv");
        color_ccm_left_ = colorCorrectionMatrix(get_parameter("color_ccm_left").as_double_array());
        color_ccm_right_ = colorCorrectionMatrix(get_parameter("color_ccm_right").as_double_array());
        if (profiles) {
            auto effective = [&](const std::string & path, const char * side, const char * serial_param) {
                const auto profile = loadCameraColorProfile(path);
                if (profile.side != side || profile.serial != get_parameter(serial_param).as_string())
                    throw std::invalid_argument("Color profile camera/serial mismatch: " + path + "; set " +
                                                serial_param + "=" + profile.serial);
                // WB scales input RGB channels: effective CCM = CCM * diag(WB).
                const auto matrix = profile.effectiveMatrix();
                return colorCorrectionMatrix(std::vector<double>(matrix.begin(), matrix.end()));
            };
            color_ccm_left_ = effective(left_profile, "left", "cam_left_serial");
            color_ccm_right_ = effective(right_profile, "right", "cam_right_serial");
        }
        RCLCPP_INFO(get_logger(),
                    "RGB color matrices enabled (CPU backend=%s; CUDA uses fused per-camera matrices)",
                    color_output_srgb_ ? "opencv_float_srgb" : backend.c_str());
    }
    RCLCPP_INFO(get_logger(), "Processed RGB output transfer=%s (camera RAW unchanged)",
                color_output_srgb_ ? "sRGB" : "linear");

    const auto shadow_path = get_parameter("shadow_preview_profile").as_string();
    if (shadow_path.empty()) return;
    if (get_parameter("color_conversion_backend").as_string() != "cuda" || !raw_bayer_mode_ ||
        get_parameter("raw_pixel_format").as_string() != "BayerRG12p")
        throw std::invalid_argument("shadow_preview_profile requires CUDA raw_bayer and BayerRG12p");
    const auto yaml = YAML::LoadFile(shadow_path);
    for (std::size_t side = 0; side < shadow_cameras_.size(); ++side) {
        const auto camera = yaml[side ? "right" : "left"];
        auto & profile = shadow_cameras_[side];
        profile.serial = camera["serial"].as<std::string>();
        if (profile.serial.empty() ||
            profile.serial != get_parameter(side ? "cam_right_serial" : "cam_left_serial").as_string())
            throw std::invalid_argument("Shadow profile camera serial mismatch");
        const auto read_coefficients = [&](const char * key, float * dst, std::size_t size) {
            const auto values = camera[key].as<std::vector<float>>();
            if (values.size() != size ||
                !std::all_of(values.begin(), values.end(), [](float value) { return std::isfinite(value); }))
                throw std::invalid_argument(std::string("Invalid shadow profile coefficients: ") + key);
            std::copy(values.begin(), values.end(), dst);
        };
        read_coefficients("linear_rgb", profile.linear_rgb.val, 9);
        read_coefficients("chroma", profile.chroma.val, 6);
        profile.denoise_sigma = camera["denoise_sigma"].as<float>();
        if (!std::isfinite(profile.denoise_sigma) || profile.denoise_sigma <= 0 || profile.denoise_sigma > 10)
            throw std::invalid_argument("Invalid shadow profile denoise_sigma");
    }
}

void PassiveStereoNode::configureTrigger()
{
    const auto trigger_generator = get_parameter("trigger_generator").as_string();
    if (trigger_generator != "gpio" && trigger_generator != "pwm" && trigger_generator != "external")
        throw std::invalid_argument("trigger_generator must be gpio, pwm or external");
    if (get_parameter("trigger_mode").as_bool() && trigger_generator == "pwm") {
        const auto channel = get_parameter("pwm_channel").as_int();
        if (channel < 0 || channel > 2147483647)
            throw std::invalid_argument("pwm_channel must be a nonnegative 32-bit integer");
        pwm_trigger_ = std::make_unique<PwmTrigger>(
            get_parameter("pwm_chip").as_string(), static_cast<int>(channel),
            get_parameter("frame_rate").as_double(), get_parameter("pwm_duty_cycle_percent").as_double());
    }
}

void PassiveStereoNode::validateBackends()
{
    const auto color_backend = get_parameter("color_conversion_backend").as_string();
    if (get_parameter("disparity_backend").as_string() != "retinify")
        throw std::invalid_argument("Only disparity_backend=retinify is supported");
    if (color_backend != "cpu" && color_backend != "cuda")
        throw std::invalid_argument("color_conversion_backend must be cpu or cuda");

    const int cv_threads = get_parameter("opencv_threads").as_int();
    if (cv_threads > 0) cv::setNumThreads(cv_threads);
}

void PassiveStereoNode::loadCalibration()
{
    // ── Calibration ───────────────────────────────────────────────────────────
    if (!raw_bayer_mode_ || get_parameter("disparity_enabled").as_bool()) {
        std::string calib_file = get_parameter("calibration_file").as_string();
        if (calib_file.empty()) {
            throw std::runtime_error("passive_stereo_node: 'calibration_file' parameter must be set!");
        }
        calib_ = std::make_unique<StereoCalib>();
        calib_->load(calib_file);
        RCLCPP_INFO(get_logger(), "Calibration loaded: %dx%d, baseline=%.4f m", calib_->width(),
                    calib_->height(), calib_->baseline());
    }
}

void PassiveStereoNode::readFeatureFlags()
{
    // ── Feature flags ──────────────────────────────────────────────────────────
    slam_enabled_ = get_parameter("slam_enabled").as_bool();
    disp_enabled_ = get_parameter("disparity_enabled").as_bool();
    prev_enabled_ = get_parameter("preview_enabled").as_bool();
    trigger_enabled_ = get_parameter("trigger_mode").as_bool();
    clahe_config_.enabled = get_parameter("enable_clahe").as_bool();
    clahe_config_.clip = get_parameter("clahe_clip_limit").as_double();
    clahe_config_.tiles = get_parameter("clahe_tile_size").as_int();
}

void PassiveStereoNode::startSlam()
{
    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
    const bool align_to_ekf = get_parameter("slam_ekf_alignment").as_bool();
    // ── SLAM Worker ────────────────────────────────────────────────────────────
    if (slam_enabled_) {
        auto pub_pose = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            topicName("slam/pose_cov"), sensor_qos);
        auto pub_cloud =
            create_publisher<sensor_msgs::msg::PointCloud2>(topicName("slam/pointcloud"), sensor_qos);
        auto pub_path = create_publisher<nav_msgs::msg::Path>(topicName("slam/path"), 1);
        SlamWorker::ImagePub pub_tracked_image;
        if (get_parameter("slam_publish_tracked_image").as_bool()) {
            const double hz = get_parameter("slam_tracked_image_hz").as_double();
            if (!std::isfinite(hz) || hz <= 0.0)
                throw std::invalid_argument("slam_tracked_image_hz must be finite and positive");
            pub_tracked_image = create_publisher<sensor_msgs::msg::CompressedImage>(
                topicName("slam/tracked/image/compressed"), sensor_qos);
        }

        SlamWorker::Config slam_cfg;
        slam_cfg.voc_file = get_parameter("slam_voc_file").as_string();
        slam_cfg.settings_file = get_parameter("slam_settings_file").as_string();
        slam_cfg.scale_factor = get_parameter("slam_scale_factor").as_double();
        slam_cfg.frame_id = get_parameter("frame_id").as_string();
        slam_cfg.parent_frame_id = get_parameter("parent_frame_id").as_string();
        slam_cfg.child_frame_id = get_parameter("child_frame_id").as_string();
        slam_cfg.enu_publish = get_parameter("slam_enu_publish").as_bool();
        slam_cfg.tf_publish = get_parameter("slam_tf_publish").as_bool();
        slam_cfg.cloud_pub_hz = get_parameter("slam_cloud_hz").as_double();
        slam_cfg.path_pub_hz = get_parameter("slam_path_hz").as_double();
        if (!std::isfinite(slam_cfg.path_pub_hz) || slam_cfg.path_pub_hz < 0.0)
            throw std::invalid_argument("slam_path_hz must be finite and nonnegative");
        slam_cfg.tracked_image_hz = get_parameter("slam_tracked_image_hz").as_double();
        slam_cfg.clahe_clip = clahe_config_.clip;
        slam_cfg.clahe_tiles = clahe_config_.tiles;
        slam_cfg.clahe_enabled = get_parameter("slam_enable_clahe").as_bool();
        slam_gpu_input_ = raw_bayer_mode_ && get_parameter("color_conversion_backend").as_string() == "cuda";
        const bool shadow_profile = !shadow_cameras_[0].serial.empty();
        slam_cfg.color_correction = shadow_profile || color_correction_enabled_;
        slam_cfg.output_srgb = slam_output_srgb_;
        slam_cfg.ccm_left = shadow_profile ? shadow_cameras_[0].linear_rgb : color_ccm_left_;
        slam_cfg.ccm_right = shadow_profile ? shadow_cameras_[1].linear_rgb : color_ccm_right_;
        if (shadow_profile) {
            slam_cfg.profile_left_serial = shadow_cameras_[0].serial;
            slam_cfg.profile_right_serial = shadow_cameras_[1].serial;
        }
        slam_cfg.trace_path = get_parameter("slam_trace_path").as_string();

        if (slam_cfg.enu_publish) {
            slam_cfg.vision_sink = [this](VisionSample sample) {
                if (auto * worker = mavlink_worker_for_slam_.load()) worker->push(std::move(sample));
            };
        }
        if (align_to_ekf) {
            slam_cfg.ekf_pose_at = [this](uint64_t usec) { return mavlink_worker_->ekfPoseAt(usec); };
        }
        slam_worker_ =
            std::make_unique<SlamWorker>(this, pub_pose, pub_cloud, pub_path, slam_cfg, pub_tracked_image);
        slam_worker_->start();
        RCLCPP_INFO(get_logger(), "SLAM worker started (input=%s, WB/CCM=%s, transfer=%s, CLAHE=%s)",
                    slam_gpu_input_ ? "CUDA with CPU fallback" : "direct CPU",
                    shadow_profile ? "shadow profile" : color_correction_enabled_ ? "configured" : "camera",
                    slam_cfg.output_srgb ? "sRGB" : "as captured",
                    slam_cfg.clahe_enabled ? "on" : "off");

        reset_srv_ = create_service<std_srvs::srv::Trigger>(
            topicName("slam/reset"),
            std::bind(&PassiveStereoNode::onSlamReset, this, std::placeholders::_1, std::placeholders::_2));
        if (slam_cfg.enu_publish) {
            toggle_mavlink_vision_srv_ = create_service<std_srvs::srv::Trigger>(
                topicName("slam/toggle_mavlink_vision"),
                std::bind(&PassiveStereoNode::onToggleMavlinkVision, this, std::placeholders::_1,
                          std::placeholders::_2));
        }
    }
}

void PassiveStereoNode::startDisparity()
{
    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
    auto best_effort_qos = rclcpp::QoS(2).best_effort();
    // ── Disparity Worker ───────────────────────────────────────────────────────
    if (disp_enabled_) {
        DisparityWorker::PointCloud2Pub pub_cloud;
        if (get_parameter("disp_publish_cloud").as_bool())
            pub_cloud = create_publisher<sensor_msgs::msg::PointCloud2>(topicName("disparity/pointcloud"),
                                                                        sensor_qos);
        auto pub_disp_img = create_publisher<sensor_msgs::msg::CompressedImage>(
            topicName("disparity/image/compressed"), best_effort_qos);

        DisparityWorker::Config disp_cfg;
        disp_cfg.backend = get_parameter("disparity_backend").as_string();
        disp_cfg.depth_mode = get_parameter("depth_mode").as_string();
        disp_cfg.max_dist = get_parameter("max_dist").as_double();
        disp_cfg.sampling_factor = get_parameter("sampling_factor").as_double();
        disp_cfg.crop_factor = get_parameter("crop_factor").as_double();
        disp_cfg.min_confidence = get_parameter("min_confidence").as_double();
        disp_cfg.confidence_radius = get_parameter("confidence_radius").as_int();
        disp_cfg.confidence_alpha = get_parameter("confidence_alpha").as_double();
        disp_cfg.publish_confidence = get_parameter("publish_confidence").as_bool();
        disp_cfg.frame_id = get_parameter("disp_frame_id").as_string();
        disp_cfg.clahe_clip = clahe_config_.clip;
        disp_cfg.clahe_tiles = clahe_config_.tiles;
        disp_cfg.clahe_enabled = clahe_config_.enabled;
        disp_cfg.width = get_parameter("depth_width").as_int();
        disp_cfg.height = get_parameter("depth_height").as_int();
        if (disp_cfg.width < 0 || disp_cfg.height < 0 || ((disp_cfg.width == 0) != (disp_cfg.height == 0))) {
            throw std::invalid_argument("depth_width/depth_height must both be zero or both positive");
        }
        disp_cfg.process_hz = get_parameter("depth_process_hz").as_double();
        disp_cfg.nice = get_parameter("disparity_nice").as_int();
        if (disp_cfg.nice < 0 || disp_cfg.nice > 19)
            throw std::invalid_argument("disparity_nice must be in [0, 19]");
        disp_cfg.trace_path = get_parameter("disparity_trace_path").as_string();
        if (!std::isfinite(disp_cfg.process_hz) || disp_cfg.process_hz < 0)
            throw std::invalid_argument("Depth processing rate must be finite and nonnegative");
        disp_cfg.cloud_hz = get_parameter("disp_cloud_hz").as_double();
        const auto max_points = get_parameter("disp_cloud_max_points").as_int();
        if (max_points < 0) throw std::invalid_argument("disp_cloud_max_points must be nonnegative");
        disp_cfg.cloud_max_points = static_cast<size_t>(max_points);
        disp_cfg.image_hz = get_parameter("disp_image_hz").as_double();

        disp_worker_ = std::make_unique<DisparityWorker>(pub_cloud, pub_disp_img, *calib_, disp_cfg);
        disp_worker_->start();
        RCLCPP_INFO(get_logger(), "Disparity worker started (%s)", disp_cfg.backend.c_str());
    }
}

void PassiveStereoNode::startPreview()
{
    auto best_effort_qos = rclcpp::QoS(2).best_effort();
    // ── Preview Worker ─────────────────────────────────────────────────────────
    if (prev_enabled_) {
        auto pub_left = create_publisher<sensor_msgs::msg::CompressedImage>(
            topicName("left/preview/image/compressed"), best_effort_qos);
        auto pub_right = create_publisher<sensor_msgs::msg::CompressedImage>(
            topicName("right/preview/image/compressed"), best_effort_qos);

        PreviewWorker::Config prev_cfg;
        prev_cfg.preview_width = get_parameter("preview_width").as_int();
        prev_cfg.preview_height = get_parameter("preview_height").as_int();
        prev_cfg.jpeg_quality = get_parameter("preview_quality").as_int();
        prev_cfg.max_fps = get_parameter("preview_fps").as_double();
        prev_cfg.clahe_clip = clahe_config_.clip;
        prev_cfg.clahe_tiles = clahe_config_.tiles;
        prev_cfg.clahe_enabled =
            clahe_config_.enabled; // GPU frames are already enhanced; worker skips CPU CLAHE.

        prev_worker_ = std::make_unique<PreviewWorker>(pub_left, pub_right, prev_cfg);
        prev_worker_->start();
        RCLCPP_INFO(get_logger(), "Preview worker started (%dx%d, q=%d, max_fps=%.1f)",
                    prev_cfg.preview_width, prev_cfg.preview_height, prev_cfg.jpeg_quality, prev_cfg.max_fps);
    }
}

void PassiveStereoNode::initRawPublishers()
{
    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
    if (raw_bayer_mode_) {
        RCLCPP_INFO(get_logger(), "raw_bayer: snapshot bytes preserved; SLAM consumes processed grayscale; "
                                  "GPU preview/Retinify follow their enable flags");
        raw_left_pub_ = create_publisher<sensor_msgs::msg::Image>(topicName("left/image_raw"), sensor_qos);
        raw_right_pub_ = create_publisher<sensor_msgs::msg::Image>(topicName("right/image_raw"), sensor_qos);
        metadata_left_pub_ =
            create_publisher<std_msgs::msg::String>(topicName("left/raw_metadata"), sensor_qos);
        metadata_right_pub_ =
            create_publisher<std_msgs::msg::String>(topicName("right/raw_metadata"), sensor_qos);
    }
}

void PassiveStereoNode::startRecording()
{
    // Raw acquisition persists only explicit service snapshots, never a stream.
    if (raw_bayer_mode_ && get_parameter("record_raw_enabled").as_bool())
        RCLCPP_WARN(get_logger(), "raw_bayer saves only through save_raw_images; record_raw_enabled ignored");
    if (!raw_bayer_mode_ && get_parameter("record_raw_enabled").as_bool()) {
        const auto capacity = get_parameter("record_queue_capacity").as_int();
        if (capacity <= 0) throw std::invalid_argument("record_queue_capacity must be positive");
        raw_recorder_ =
            std::make_unique<RawSensorRecorder>(*this, get_parameter("raw_image_output_dir").as_string(),
                                                capacity, get_parameter("sonar_pointcloud").as_string());
    }
}

void PassiveStereoNode::startCameras()
{
    // ── Spinnaker Grabber ──────────────────────────────────────────────────────
    CameraConfig cam_cfg;
    cam_cfg.acquisition_mode = get_parameter("acquisition_mode").as_string();
    cam_cfg.raw_pixel_format = get_parameter("raw_pixel_format").as_string();
    cam_cfg.serial_left = get_parameter("cam_left_serial").as_string();
    cam_cfg.serial_right = get_parameter("cam_right_serial").as_string();
    cam_cfg.frame_rate = get_parameter("frame_rate").as_double();
    cam_cfg.exposure_time_us = get_parameter("exposure_time").as_double();
    cam_cfg.gain_db = get_parameter("gain").as_double();
    cam_cfg.gain_auto = get_parameter("gain_auto").as_bool();
    cam_cfg.host_color_correction = color_correction_enabled_;
    cam_cfg.derived_output_srgb = color_output_srgb_;
    cam_cfg.color_profile_left = get_parameter("color_profile_left").as_string();
    cam_cfg.color_profile_right = get_parameter("color_profile_right").as_string();
    cam_cfg.balance_white_auto = get_parameter("balance_white_auto").as_bool();
    cam_cfg.trigger_mode = trigger_enabled_;
    cam_cfg.trigger_source = get_parameter("trigger_source").as_string();
    cam_cfg.trigger_activation = get_parameter("trigger_activation").as_string();
    cam_cfg.trigger_delay_us = get_parameter("trigger_delay_us").as_int();
    cam_cfg.binning = get_parameter("binning").as_int();
    cam_cfg.max_consecutive_errors = get_parameter("max_consec_errors").as_int();
    cam_cfg.sync_tolerance_ms = get_parameter("sync_tolerance_ms").as_double();

    grabber_ = std::make_unique<SpinnakerGrabber>(cam_cfg);
    grabber_->setCallback([this](const RawFrame & l, const RawFrame & r) { this->onStereoFrame(l, r); });
    grabber_->start();
}

void PassiveStereoNode::startTriggers()
{
    const auto trigger_generator = get_parameter("trigger_generator").as_string();
    // Trigger outputs start only AFTER both cameras are armed.
    if (pwm_trigger_) {
        pwm_trigger_->start();
        RCLCPP_INFO(get_logger(), "Hardware PWM trigger started: %s/pwm%ld @%.3f Hz, %.3f%% duty",
                    get_parameter("pwm_chip").as_string().c_str(),
                    static_cast<long>(get_parameter("pwm_channel").as_int()),
                    get_parameter("frame_rate").as_double(),
                    get_parameter("pwm_duty_cycle_percent").as_double());
    }
    if (trigger_enabled_ && trigger_generator == "gpio") {
        std::string chip = get_parameter("gpio_chip").as_string();
        int line = get_parameter("gpio_line").as_int();
        double fps = get_parameter("frame_rate").as_double();

        gpio_trigger_ = std::make_unique<GpioTrigger>(chip, static_cast<unsigned int>(line), fps);
        gpio_trigger_->start();
        RCLCPP_INFO(get_logger(), "GPIO PWM trigger started: chip=%s line=%d @%.1f Hz", chip.c_str(), line,
                    fps);
    }
}

void PassiveStereoNode::initSnapshots()
{
    raw_snapshot_writer_ =
        std::make_unique<RawSnapshotWriter>(get_parameter("raw_image_output_dir").as_string());
    RCLCPP_INFO(get_logger(), "Raw snapshots will be saved to %s", raw_snapshot_writer_->directory().c_str());
    const auto sonar_topic = get_parameter("sonar_pointcloud").as_string();
    snapshot_sonar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        sonar_topic, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
            std::lock_guard lock(raw_snapshot_mutex_);
            snapshot_sonar_ = std::move(cloud);
        });
    RCLCPP_INFO(get_logger(), "Snapshot sonar subscription: %s", snapshot_sonar_sub_->get_topic_name());
    save_raw_images_srv_ = create_service<std_srvs::srv::Trigger>(
        topicName("save_raw_images"),
        std::bind(&PassiveStereoNode::onSaveRawImages, this, std::placeholders::_1, std::placeholders::_2));
}

void PassiveStereoNode::startReporting()
{
    report_timer_ =
        create_wall_timer(std::chrono::seconds(10), std::bind(&PassiveStereoNode::reportTimerCallback, this));

    RCLCPP_INFO(get_logger(), "Spinnaker cameras started (left=%s, right=%s, trigger=%s, sync_tol=%.1f ms)",
                grabber_->serialLeft().c_str(), grabber_->serialRight().c_str(),
                trigger_enabled_ ? "HW" : "continuous", grabber_->syncToleranceMs());
}

} // namespace passive_stereo_capture
