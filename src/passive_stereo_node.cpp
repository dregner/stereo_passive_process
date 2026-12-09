#include "passive_stereo_node.hpp"
#include "raw_sensor_recorder.hpp"
#include "raw_snapshot.hpp"
#include "raw_sensor_files.hpp"
#include <cstring>

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <iomanip>
#include <sstream>

#include <opencv2/imgproc.hpp>
#include "gpu_image_processor.hpp"
#include "bayer_preview.hpp"
#include "color_correction.hpp"
#include "camera_color_profile.hpp"
#include "spinnaker_color_correction.hpp"
#include <rclcpp_components/register_node_macro.hpp>
namespace passive_stereo_capture
{

PassiveStereoNode::PassiveStereoNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("passive_stereo_node", options)
{
    declareParameters();
    try { init(); }
    catch (...) {
        stopPipeline();
        throw;
    }
}

PassiveStereoNode::~PassiveStereoNode()
{
    stopPipeline();
}

void PassiveStereoNode::stopPipeline()
{
    // Stop trigger outputs before tearing down acquisition.
    if (pwm_trigger_) pwm_trigger_->stop();
    if (gpio_trigger_) gpio_trigger_->stop();
    if (grabber_) grabber_->stop();
    raw_recorder_.reset();

    // 2. Drain and stop preprocess thread
    preprocess_running_.store(false);
    preprocess_queue_.shutdown();
    if (preprocess_thread_.joinable()) preprocess_thread_.join();

    // 3. Stop workers
    if (slam_worker_)  slam_worker_->stop();
    if (mavlink_worker_) mavlink_worker_->stop();
    if (disp_worker_)  disp_worker_->stop();
    if (prev_worker_)  prev_worker_->stop();
}

void PassiveStereoNode::declareParameters()
{
    // Camera
    declare_parameter("acquisition_mode", std::string("legacy"));
    declare_parameter("raw_pixel_format", std::string("BayerRG12p"));
    declare_parameter("cam_left_serial",    "23267852");
    declare_parameter("cam_right_serial",   "23267854");
    declare_parameter("frame_rate",         30.0);
    declare_parameter("exposure_time",      33333.84);
    declare_parameter("gain",               0.0);
    declare_parameter("gain_auto",          false);
    declare_parameter("balance_white_auto", true);
    declare_parameter("color_correction_enabled", false);
    declare_parameter("color_output_transfer", std::string("auto")); // auto | linear | srgb
    declare_parameter("color_profile_left", std::string(""));
    declare_parameter("color_profile_right", std::string(""));
    declare_parameter("color_correction_backend", std::string("spinnaker"));
    declare_parameter("color_ccm_left", std::vector<double>{1,0,0,0,1,0,0,0,1});
    declare_parameter("color_ccm_right", std::vector<double>{1,0,0,0,1,0,0,0,1});
    declare_parameter("binning",            1);
    declare_parameter("trigger_mode",       false);
    declare_parameter("trigger_delay_us",   29);
    declare_parameter("trigger_source", std::string("Line3"));
    declare_parameter("trigger_activation", std::string("RisingEdge"));
    declare_parameter("trigger_generator", std::string("gpio")); // gpio | pwm | external
    declare_parameter("pwm_chip", std::string("/sys/class/pwm/pwmchip2"));
    declare_parameter("pwm_channel", 0);
    declare_parameter("pwm_duty_cycle_percent", 50.0);
    declare_parameter("max_consec_errors",  10);
    declare_parameter("sync_tolerance_ms",  0.0);

    // GPIO
    declare_parameter("gpio_chip",         std::string("gpiochip0"));
    declare_parameter("gpio_line",         (int)85);   // PN.01 = GPIO27 = trigger line

    // Calibration
    declare_parameter("calibration_file",  std::string(""));

    // CLAHE
    declare_parameter("clahe_clip_limit",  2.0);
    declare_parameter("clahe_tile_size",   8);
    declare_parameter("enable_clahe",       false);

    // SLAM
    declare_parameter("slam_enabled",       true);
    declare_parameter("slam_voc_file",       std::string(""));
    declare_parameter("slam_settings_file",  std::string(""));
    declare_parameter("slam_scale_factor",   1.0);
    declare_parameter("slam_enu_publish",    true);
    declare_parameter("slam_tf_publish",     false);
    declare_parameter("slam_cloud_hz",       2.0);
    declare_parameter("slam_path_hz",        2.0);
    declare_parameter("slam_publish_tracked_image", false);
    declare_parameter("slam_tracked_image_hz", 10.0);
    declare_parameter("frame_id",            std::string("map"));
    declare_parameter("parent_frame_id",     std::string("base_link"));
    declare_parameter("child_frame_id",      std::string("Passive/left_camera_link"));

    // Disparity
    declare_parameter("disparity_backend", std::string("retinify"));
    declare_parameter("color_conversion_backend", std::string("cuda"));
    declare_parameter("disparity_enabled",   true);
    declare_parameter("disp_publish_cloud", false);
    declare_parameter("depth_mode",          std::string("accurate"));
    declare_parameter("max_dist",            15.0);
    declare_parameter("sampling_factor",     1.0);
    declare_parameter("crop_factor",         1.0);
    declare_parameter("min_confidence",      0.35);
    declare_parameter("confidence_radius",   2);
    declare_parameter("confidence_alpha",    2.0);
    declare_parameter("publish_confidence",  true);
    declare_parameter("disp_frame_id",       std::string("Passive/left_camera_link"));
    declare_parameter("depth_process_hz", 10.0);
    declare_parameter("disparity_nice", 5);
    declare_parameter("slam_trace_path", std::string(""));
    declare_parameter("disparity_trace_path", std::string(""));
    declare_parameter("opencv_threads", 0);
    declare_parameter("disp_cloud_hz",       3.0);
    declare_parameter("disp_cloud_max_points", 40000);
    declare_parameter("depth_width",         0);
    declare_parameter("depth_height",        0);
    declare_parameter("disp_image_hz",       10.0);

    // MAVLink: opening a connection is opt-in, independent of preview/depth.
    declare_parameter("mavlink_enabled", false);
    declare_parameter("mavlink_bridge_url", std::string("udp://:14555@127.0.0.1:14550"));
    declare_parameter("mavlink_message", std::string("estimate"));
    declare_parameter("mavlink_system_id", 1);
    declare_parameter("mavlink_component_id", 197);
    declare_parameter("mavlink_max_gap_sec", 0.5);
    declare_parameter("mavlink_map_yaw_deg", 0.0);
    declare_parameter("mavlink_position_variance", 0.05);
    declare_parameter("mavlink_angle_variance", 0.1);
    declare_parameter("mavlink_confidence", 100.0);
    declare_parameter("slam_ekf_alignment", false);
    declare_parameter("mavlink_autopilot_system_id", 1);
    declare_parameter("mavlink_ekf_max_skew_sec", 0.15);

    // Preview
    declare_parameter("preview_enabled",  true);
    declare_parameter("preview_width",    612);
    declare_parameter("preview_height",   512);
    declare_parameter("preview_quality",  50);
    declare_parameter("preview_fps",      10.0);

    declare_parameter("raw_image_output_dir", std::string("data"));
    declare_parameter("record_raw_enabled", false);
    declare_parameter("record_queue_capacity", 16);
    declare_parameter("sonar_pointcloud", std::string("/wlsonar/pointcloud"));
    declare_parameter("namespace",        std::string("Passive"));
}

void PassiveStereoNode::init()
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
    if (profiles) {
        if (left_profile.empty() || right_profile.empty() || !raw_bayer_mode_)
            throw std::invalid_argument("Color profiles require both files and acquisition_mode=raw_bayer");
        color_correction_enabled_ = true;
    }
    if (color_correction_enabled_) {
        const auto backend = get_parameter("color_correction_backend").as_string();
        if (backend != "spinnaker" && backend != "opencv")
            throw std::invalid_argument("color_correction_backend must be spinnaker or opencv");
        color_ccm_left_ = colorCorrectionMatrix(get_parameter("color_ccm_left").as_double_array());
        color_ccm_right_ = colorCorrectionMatrix(get_parameter("color_ccm_right").as_double_array());
        if (profiles) {
            auto effective = [&](const std::string &path, const char *side, const char *serial_param) {
                const auto profile = loadCameraColorProfile(path);
                if (profile.side != side || profile.serial != get_parameter(serial_param).as_string())
                    throw std::invalid_argument("Color profile camera/serial mismatch: " + path +
                        "; set " + serial_param + "=" + profile.serial);
                // WB scales input RGB channels: effective CCM = CCM * diag(WB).
                const auto matrix = profile.effectiveMatrix();
                return colorCorrectionMatrix(std::vector<double>(matrix.begin(), matrix.end()));
            };
            color_ccm_left_ = effective(left_profile, "left", "cam_left_serial");
            color_ccm_right_ = effective(right_profile, "right", "cam_right_serial");
        }
        RCLCPP_INFO(get_logger(), "RGB color matrices enabled (CPU backend=%s; CUDA uses fused per-camera matrices)",
            color_output_srgb_ ? "opencv_float_srgb" : backend.c_str());
    }
    RCLCPP_INFO(get_logger(), "Processed RGB output transfer=%s (camera RAW unchanged)",
        color_output_srgb_ ? "sRGB" : "linear");

    const auto trigger_generator = get_parameter("trigger_generator").as_string();
    if (trigger_generator != "gpio" && trigger_generator != "pwm" && trigger_generator != "external")
        throw std::invalid_argument("trigger_generator must be gpio, pwm or external");
    if (get_parameter("trigger_mode").as_bool() && trigger_generator == "pwm") {
        const auto channel = get_parameter("pwm_channel").as_int();
        if (channel < 0 || channel > 2147483647)
            throw std::invalid_argument("pwm_channel must be a nonnegative 32-bit integer");
        pwm_trigger_ = std::make_unique<PwmTrigger>(
            get_parameter("pwm_chip").as_string(), static_cast<int>(channel),
            get_parameter("frame_rate").as_double(),
            get_parameter("pwm_duty_cycle_percent").as_double());
    }
    const auto color_backend = get_parameter("color_conversion_backend").as_string();
    if (get_parameter("disparity_backend").as_string() != "retinify")
        throw std::invalid_argument("Only disparity_backend=retinify is supported");
    if (color_backend != "cpu" && color_backend != "cuda")
        throw std::invalid_argument("color_conversion_backend must be cpu or cuda");

    const int cv_threads = get_parameter("opencv_threads").as_int();
    if (cv_threads > 0) cv::setNumThreads(cv_threads);
    const std::string ns = get_parameter("namespace").as_string();
    auto mk = [&](const std::string & topic) -> std::string {
        return "/" + ns + "/" + topic;
    };

    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
    rclcpp::QoS best_effort_qos(2);
    best_effort_qos.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);

    // ── Calibration ───────────────────────────────────────────────────────────
    if (!raw_bayer_mode_ || get_parameter("disparity_enabled").as_bool()) {
        std::string calib_file = get_parameter("calibration_file").as_string();
        if (calib_file.empty()) {
            throw std::runtime_error("passive_stereo_node: 'calibration_file' parameter must be set!");
        }
        calib_ = std::make_unique<StereoCalib>();
        calib_->load(calib_file);
        RCLCPP_INFO(get_logger(), "Calibration loaded: %dx%d, baseline=%.4f m",
            calib_->width(), calib_->height(), calib_->baseline());
    }

    // ── Feature flags ──────────────────────────────────────────────────────────
    slam_enabled_    = get_parameter("slam_enabled").as_bool();
    disp_enabled_    = get_parameter("disparity_enabled").as_bool();
    prev_enabled_    = get_parameter("preview_enabled").as_bool();
    trigger_enabled_ = get_parameter("trigger_mode").as_bool();

    int clahe_tiles_val = get_parameter("clahe_tile_size").as_int();
    double clahe_clip_val = get_parameter("clahe_clip_limit").as_double();
    bool enable_clahe_val = get_parameter("enable_clahe").as_bool();

    const bool send_vision = get_parameter("mavlink_enabled").as_bool();
    const bool align_to_ekf = get_parameter("slam_ekf_alignment").as_bool();
    if (send_vision || align_to_ekf) startMavlink(send_vision, align_to_ekf);

    // ── SLAM Worker ────────────────────────────────────────────────────────────
    if (slam_enabled_) {
        auto pub_pose  = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            mk("slam/pose_cov"), sensor_qos);
        auto pub_cloud = create_publisher<sensor_msgs::msg::PointCloud2>(
            mk("slam/pointcloud"), sensor_qos);
        auto pub_path  = create_publisher<nav_msgs::msg::Path>(
            mk("slam/path"), 1);
        SlamWorker::ImagePub pub_tracked_image;
        if (get_parameter("slam_publish_tracked_image").as_bool()) {
            const double hz = get_parameter("slam_tracked_image_hz").as_double();
            if (!std::isfinite(hz) || hz <= 0.0)
                throw std::invalid_argument("slam_tracked_image_hz must be finite and positive");
            pub_tracked_image = create_publisher<sensor_msgs::msg::CompressedImage>(
                mk("slam/tracked/image/compressed"), sensor_qos);
        }

        SlamWorker::Config slam_cfg;
        slam_cfg.voc_file        = get_parameter("slam_voc_file").as_string();
        slam_cfg.settings_file   = get_parameter("slam_settings_file").as_string();
        slam_cfg.scale_factor    = get_parameter("slam_scale_factor").as_double();
        slam_cfg.frame_id        = get_parameter("frame_id").as_string();
        slam_cfg.parent_frame_id = get_parameter("parent_frame_id").as_string();
        slam_cfg.child_frame_id  = get_parameter("child_frame_id").as_string();
        slam_cfg.enu_publish     = get_parameter("slam_enu_publish").as_bool();
        slam_cfg.tf_publish      = get_parameter("slam_tf_publish").as_bool();
        slam_cfg.cloud_pub_hz    = get_parameter("slam_cloud_hz").as_double();
        slam_cfg.path_pub_hz     = get_parameter("slam_path_hz").as_double();
        if (!std::isfinite(slam_cfg.path_pub_hz) || slam_cfg.path_pub_hz < 0.0)
            throw std::invalid_argument("slam_path_hz must be finite and nonnegative");
        slam_cfg.tracked_image_hz = get_parameter("slam_tracked_image_hz").as_double();
        slam_cfg.clahe_clip      = clahe_clip_val;
        slam_cfg.clahe_tiles     = clahe_tiles_val;
        slam_cfg.clahe_enabled   = enable_clahe_val;
        slam_cfg.trace_path      = get_parameter("slam_trace_path").as_string();

        if (slam_cfg.enu_publish) {
            slam_cfg.vision_sink = [this](VisionSample sample) {
                if (auto * worker = mavlink_worker_for_slam_.load()) worker->push(std::move(sample));
            };
        }
        if (align_to_ekf) {
            slam_cfg.ekf_pose_at = [this](uint64_t usec) { return mavlink_worker_->ekfPoseAt(usec); };
        }
        slam_worker_ = std::make_unique<SlamWorker>(
            this, pub_pose, pub_cloud, pub_path, slam_cfg, pub_tracked_image);
        slam_worker_->start();
        RCLCPP_INFO(get_logger(), "SLAM worker started");

        reset_srv_ = create_service<std_srvs::srv::Trigger>(
            mk("slam/reset"),
            std::bind(&PassiveStereoNode::onSlamReset, this,
                      std::placeholders::_1, std::placeholders::_2));
        if (slam_cfg.enu_publish) {
            toggle_mavlink_vision_srv_ = create_service<std_srvs::srv::Trigger>(
                mk("slam/toggle_mavlink_vision"),
                std::bind(&PassiveStereoNode::onToggleMavlinkVision, this,
                          std::placeholders::_1, std::placeholders::_2));
        }
    }

    // ── Disparity Worker ───────────────────────────────────────────────────────
    if (disp_enabled_) {
        DisparityWorker::PointCloud2Pub pub_cloud;
        if (get_parameter("disp_publish_cloud").as_bool())
            pub_cloud = create_publisher<sensor_msgs::msg::PointCloud2>(
                mk("disparity/pointcloud"), sensor_qos);
        auto pub_disp_img = create_publisher<sensor_msgs::msg::CompressedImage>(
            mk("disparity/image/compressed"), best_effort_qos);

        DisparityWorker::Config disp_cfg;
        disp_cfg.backend = get_parameter("disparity_backend").as_string();
        disp_cfg.depth_mode          = get_parameter("depth_mode").as_string();
        disp_cfg.max_dist            = get_parameter("max_dist").as_double();
        disp_cfg.sampling_factor     = get_parameter("sampling_factor").as_double();
        disp_cfg.crop_factor         = get_parameter("crop_factor").as_double();
        disp_cfg.min_confidence      = get_parameter("min_confidence").as_double();
        disp_cfg.confidence_radius   = get_parameter("confidence_radius").as_int();
        disp_cfg.confidence_alpha    = get_parameter("confidence_alpha").as_double();
        disp_cfg.publish_confidence  = get_parameter("publish_confidence").as_bool();
        disp_cfg.frame_id            = get_parameter("disp_frame_id").as_string();
        disp_cfg.clahe_clip          = clahe_clip_val;
        disp_cfg.clahe_tiles         = clahe_tiles_val;
        disp_cfg.clahe_enabled       = enable_clahe_val;
        disp_cfg.width               = get_parameter("depth_width").as_int();
        disp_cfg.height              = get_parameter("depth_height").as_int();
        if (disp_cfg.width < 0 || disp_cfg.height < 0 ||
            ((disp_cfg.width == 0) != (disp_cfg.height == 0))) {
            throw std::invalid_argument("depth_width/depth_height must both be zero or both positive");
        }
        disp_cfg.process_hz = get_parameter("depth_process_hz").as_double();
        disp_cfg.nice = get_parameter("disparity_nice").as_int();
        if (disp_cfg.nice < 0 || disp_cfg.nice > 19)
            throw std::invalid_argument("disparity_nice must be in [0, 19]");
        disp_cfg.trace_path = get_parameter("disparity_trace_path").as_string();
        if (!std::isfinite(disp_cfg.process_hz) || disp_cfg.process_hz < 0)
            throw std::invalid_argument("Depth processing rate must be finite and nonnegative");
        disp_cfg.cloud_hz            = get_parameter("disp_cloud_hz").as_double();
        const auto max_points = get_parameter("disp_cloud_max_points").as_int();
        if (max_points < 0)
            throw std::invalid_argument("disp_cloud_max_points must be nonnegative");
        disp_cfg.cloud_max_points = static_cast<size_t>(max_points);
        disp_cfg.image_hz            = get_parameter("disp_image_hz").as_double();

        disp_worker_ = std::make_unique<DisparityWorker>(pub_cloud, pub_disp_img, *calib_, disp_cfg);
        disp_worker_->start();
        RCLCPP_INFO(get_logger(), "Disparity worker started (%s)", disp_cfg.backend.c_str());
    }

    // ── Preview Worker ─────────────────────────────────────────────────────────
    if (prev_enabled_) {
        auto pub_left  = create_publisher<sensor_msgs::msg::CompressedImage>(
            mk("left/preview/image/compressed"), best_effort_qos);
        auto pub_right = create_publisher<sensor_msgs::msg::CompressedImage>(
            mk("right/preview/image/compressed"), best_effort_qos);

        PreviewWorker::Config prev_cfg;
        prev_cfg.preview_width  = get_parameter("preview_width").as_int();
        prev_cfg.preview_height = get_parameter("preview_height").as_int();
        prev_cfg.jpeg_quality   = get_parameter("preview_quality").as_int();
        prev_cfg.max_fps        = get_parameter("preview_fps").as_double();
        prev_cfg.clahe_clip     = clahe_clip_val;
        prev_cfg.clahe_tiles    = clahe_tiles_val;
        prev_cfg.clahe_enabled  = enable_clahe_val; // GPU frames are already enhanced; worker skips CPU CLAHE.

        prev_worker_ = std::make_unique<PreviewWorker>(pub_left, pub_right, prev_cfg);
        prev_worker_->start();
        RCLCPP_INFO(get_logger(), "Preview worker started (%dx%d, q=%d, max_fps=%.1f)",
            prev_cfg.preview_width, prev_cfg.preview_height, prev_cfg.jpeg_quality, prev_cfg.max_fps);
    }

    if (raw_bayer_mode_) {
        RCLCPP_INFO(get_logger(), "raw_bayer: snapshot bytes preserved; SLAM consumes processed grayscale; GPU preview/Retinify follow their enable flags");
        raw_left_pub_ = create_publisher<sensor_msgs::msg::Image>(mk("left/image_raw"), sensor_qos);
        raw_right_pub_ = create_publisher<sensor_msgs::msg::Image>(mk("right/image_raw"), sensor_qos);
        metadata_left_pub_ = create_publisher<std_msgs::msg::String>(mk("left/raw_metadata"), sensor_qos);
        metadata_right_pub_ = create_publisher<std_msgs::msg::String>(mk("right/raw_metadata"), sensor_qos);
    }

    // ── Preprocess Thread ──────────────────────────────────────────────────────
    preprocess_running_.store(true);
    preprocess_thread_ = std::thread(&PassiveStereoNode::preprocessThread, this);

    // Raw acquisition persists only explicit service snapshots, never a stream.
    if (raw_bayer_mode_ && get_parameter("record_raw_enabled").as_bool())
        RCLCPP_WARN(get_logger(), "raw_bayer saves only through save_raw_images; record_raw_enabled ignored");
    if (!raw_bayer_mode_ && get_parameter("record_raw_enabled").as_bool()) {
        const auto capacity = get_parameter("record_queue_capacity").as_int();
        if (capacity <= 0)
            throw std::invalid_argument("record_queue_capacity must be positive");
        raw_recorder_ = std::make_unique<RawSensorRecorder>(*this,
            get_parameter("raw_image_output_dir").as_string(), capacity,
            get_parameter("sonar_pointcloud").as_string());
    }

    // ── Spinnaker Grabber ──────────────────────────────────────────────────────
    CameraConfig cam_cfg;
    cam_cfg.acquisition_mode = acquisition_mode;
    cam_cfg.raw_pixel_format = get_parameter("raw_pixel_format").as_string();
    cam_cfg.serial_left            = get_parameter("cam_left_serial").as_string();
    cam_cfg.serial_right           = get_parameter("cam_right_serial").as_string();
    cam_cfg.frame_rate             = get_parameter("frame_rate").as_double();
    cam_cfg.exposure_time_us       = get_parameter("exposure_time").as_double();
    cam_cfg.gain_db                = get_parameter("gain").as_double();
    cam_cfg.gain_auto              = get_parameter("gain_auto").as_bool();
    cam_cfg.host_color_correction  = color_correction_enabled_;
    cam_cfg.derived_output_srgb = color_output_srgb_;
    cam_cfg.color_profile_left = left_profile;
    cam_cfg.color_profile_right = right_profile;
    cam_cfg.balance_white_auto     = get_parameter("balance_white_auto").as_bool();
    cam_cfg.trigger_mode           = trigger_enabled_;
    cam_cfg.trigger_source = get_parameter("trigger_source").as_string();
    cam_cfg.trigger_activation = get_parameter("trigger_activation").as_string();
    cam_cfg.trigger_delay_us       = get_parameter("trigger_delay_us").as_int();
    cam_cfg.binning                = get_parameter("binning").as_int();
    cam_cfg.max_consecutive_errors = get_parameter("max_consec_errors").as_int();
    cam_cfg.sync_tolerance_ms      = get_parameter("sync_tolerance_ms").as_double();

    grabber_ = std::make_unique<SpinnakerGrabber>(cam_cfg);
    grabber_->setCallback([this](const RawFrame & l, const RawFrame & r) {
        this->onStereoFrame(l, r);
    });
    grabber_->start();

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
        int line         = get_parameter("gpio_line").as_int();
        double fps       = get_parameter("frame_rate").as_double();

        gpio_trigger_ = std::make_unique<GpioTrigger>(
            chip, static_cast<unsigned int>(line), fps);
        gpio_trigger_->start();
        RCLCPP_INFO(get_logger(), "GPIO PWM trigger started: chip=%s line=%d @%.1f Hz",
            chip.c_str(), line, fps);
    }

    raw_snapshot_writer_ = std::make_unique<RawSnapshotWriter>(
        get_parameter("raw_image_output_dir").as_string());
    RCLCPP_INFO(get_logger(), "Raw snapshots will be saved to %s",
        raw_snapshot_writer_->directory().c_str());
    const auto sonar_topic = get_parameter("sonar_pointcloud").as_string();
    snapshot_sonar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        sonar_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
            std::lock_guard lock(raw_snapshot_mutex_);
            snapshot_sonar_ = std::move(cloud);
        });
    RCLCPP_INFO(get_logger(), "Snapshot sonar subscription: %s",
        snapshot_sonar_sub_->get_topic_name());
    save_raw_images_srv_ = create_service<std_srvs::srv::Trigger>(
        mk("save_raw_images"),
        std::bind(&PassiveStereoNode::onSaveRawImages, this,
                  std::placeholders::_1, std::placeholders::_2));

    report_timer_ = create_wall_timer(
        std::chrono::seconds(10),
        std::bind(&PassiveStereoNode::reportTimerCallback, this));

    RCLCPP_INFO(get_logger(),
        "Spinnaker cameras started (left=%s, right=%s, trigger=%s, sync_tol=%.1f ms)",
        grabber_->serialLeft().c_str(), grabber_->serialRight().c_str(),
        trigger_enabled_ ? "HW" : "continuous",
        grabber_->syncToleranceMs());
}

void PassiveStereoNode::reportTimerCallback()
{
    if (!grabber_) return;
    if (trigger_enabled_ && gpio_trigger_ && !gpio_trigger_->isRunning()) {
        RCLCPP_ERROR(get_logger(), "GPIO trigger failed; stopping acquisition instead of waiting for missing pulses");
        rclcpp::shutdown();
        return;
    }
    auto s = grabber_->stats();

    const auto report_now = std::chrono::steady_clock::now();
    const double report_seconds = std::chrono::duration<double>(report_now - last_report_).count();
    const double pairs_hz = (s.pairs - last_report_pairs_) / report_seconds;
    last_report_ = report_now;
    last_report_pairs_ = s.pairs;
    std::stringstream ss;
    ss << "[Pipeline Status] Grabbed: L=" << s.left_frames << " R=" << s.right_frames
       << " | Pairs=" << s.pairs << " | DroppedUnmatched=" << s.dropped_unmatched
       << " | Incomplete=" << s.incomplete
       << " | PairsHz=" << pairs_hz;

    if (disp_worker_) {
        ss << " | DispFrames=" << disp_worker_->processedFrames()
           << " clouds=" << disp_worker_->publishedClouds()
           << " cloud_queue_dropped=" << disp_worker_->droppedClouds()
           << " empty_clouds=" << disp_worker_->emptyClouds()
           << " dropped=" << disp_worker_->droppedFrames()
           << " process_ms=" << disp_worker_->processingMs()
           << " receipt_age_ms=" << disp_worker_->receiptAgeMs();
    }
    if (slam_worker_) {
        ss << " | SlamFrames=" << slam_worker_->processedFrames()
           << " (State: " << slam_worker_->lastTrackingState() << ")"
           << " cloud_queue_dropped=" << slam_worker_->droppedClouds()
           << " path_queue_dropped=" << slam_worker_->droppedPaths()
           << " dropped=" << slam_worker_->droppedFrames()
           << " process_ms=" << slam_worker_->processingMs()
           << " receipt_age_ms=" << slam_worker_->receiptAgeMs();
    }

    ss << (raw_bayer_mode_ ? " | RawOutputDropped=" : " | ColorDropped=") << preprocess_queue_.dropped();
    RCLCPP_INFO(get_logger(), "%s", ss.str().c_str());
}

void PassiveStereoNode::onStereoFrame(
    const RawFrame & left_raw, const RawFrame & right_raw)
{
    auto frame = std::make_shared<StereoFrame>();
    frame->left_metadata = left_raw.metadata;
    frame->right_metadata = right_raw.metadata;
    const auto pair_key = std::to_string(left_raw.host_ns);
    frame->left_metadata["pair_key"] = pair_key;
    frame->right_metadata["pair_key"] = pair_key;
    frame->left_metadata["pairing_tolerance_ms"] = frame->right_metadata["pairing_tolerance_ms"] =
        std::to_string(grabber_->syncToleranceMs());
    frame->left_metadata["pairing"] = frame->right_metadata["pairing"] =
        trigger_enabled_ ? "hardware_frame_id_or_steady_arrival" : "steady_arrival_approximate";
    frame->left_raw = left_raw.image;
    frame->right_raw = right_raw.image;
    frame->received_at = std::min(left_raw.received_at, right_raw.received_at);
    // Receipt timestamp is a fallback until camera-to-host clock mapping is available.
    frame->stamp = rclcpp::Time(static_cast<int64_t>(left_raw.host_ns), RCL_ROS_TIME);
    frame->timestamp_ns = left_raw.timestamp_ns;
    frame->timestamp_sec = static_cast<double>(left_raw.timestamp_ns) * 1e-9;
    frame->frame_id = left_raw.frame_id;

    {
        std::lock_guard lock(raw_snapshot_mutex_);
        if (raw_snapshot_requested_) {
            raw_snapshot_ = frame;
            raw_snapshot_requested_ = false;
            raw_snapshot_ready_.notify_one();
        }
    }

    // Legacy SLAM consumes Bayer8 directly; packed RAW SLAM follows preprocessing.
    if (raw_recorder_) raw_recorder_->push(frame);
    if (slam_worker_ && !raw_bayer_mode_) slam_worker_->push(frame);
    if (raw_bayer_mode_ || disp_worker_ || prev_worker_) preprocess_queue_.push(std::move(frame));
}

void PassiveStereoNode::preprocessThread()
{
    // Packed Bayer is unpacked and color corrected once, then shared by consumers.
    std::unique_ptr<GpuImageProcessor> gpu_processor;
    GpuProcessingConfig gpu_config;
    RateLimiter gpu_depth_limiter, gpu_preview_limiter;
    Spinnaker::ImageProcessor preview_processor;
    const bool use_cuda = get_parameter("color_conversion_backend").as_string() == "cuda";
    const bool sdk_ccm = !use_cuda && !color_output_srgb_ && color_correction_enabled_ &&
        get_parameter("color_correction_backend").as_string() == "spinnaker";
    Spinnaker::CCMSettings left_settings, right_settings;
    try {
        if (use_cuda) {
            auto &config = gpu_config;
            config.color_correction = color_correction_enabled_;
            config.output_srgb = color_output_srgb_;
            config.ccm_left = color_ccm_left_; config.ccm_right = color_ccm_right_;
            config.clahe = get_parameter("enable_clahe").as_bool();
            config.clahe_clip = get_parameter("clahe_clip_limit").as_double();
            config.clahe_tiles = get_parameter("clahe_tile_size").as_int();
            config.depth_width = get_parameter("depth_width").as_int();
            config.depth_height = get_parameter("depth_height").as_int();
            config.preview_width = get_parameter("preview_width").as_int();
            config.preview_height = get_parameter("preview_height").as_int();
        }
        if (sdk_ccm) {
            left_settings = spinnakerCcmSettings(std::vector<double>(color_ccm_left_.val, color_ccm_left_.val + 9));
            right_settings = spinnakerCcmSettings(std::vector<double>(color_ccm_right_.val, color_ccm_right_.val + 9));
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
            // DDS allocation/copy/send stays outside the acquisition and sync threads.
            const auto publish = [&](const cv::Mat & image, const FrameMetadata & metadata,
                const auto & image_pub, const auto & metadata_pub) {
                if (image_pub->get_subscription_count() > 0) {
                    auto message = std::make_unique<sensor_msgs::msg::Image>();
                    message->header.stamp = raw_frame->stamp;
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
            try {
                publish(raw_frame->left_raw, raw_frame->left_metadata, raw_left_pub_, metadata_left_pub_);
                publish(raw_frame->right_raw, raw_frame->right_metadata, raw_right_pub_, metadata_right_pub_);
            } catch (const std::exception & e) {
                RCLCPP_WARN(get_logger(), "Raw publish failed: %s", e.what());
            }
        }
        // Separate frame metadata prevents races with the already running SLAM worker.
        auto color_frame = std::make_shared<StereoFrame>(*raw_frame);
        if (use_cuda) {
            const double stamp = raw_frame->stamp.seconds();
            const double depth_hz = get_parameter("depth_process_hz").as_double();
            const double preview_hz = get_parameter("preview_fps").as_double();
            const bool depth = disp_worker_ && disp_worker_->hasSubscribers() &&
                (depth_hz <= 0 || gpu_depth_limiter.ready(stamp,depth_hz));
            const bool preview = prev_worker_ && prev_worker_->hasSubscribers() &&
                (preview_hz <= 0 || gpu_preview_limiter.ready(stamp,preview_hz));
            const bool slam = raw_bayer_mode_ && slam_worker_;
            if (!depth && !preview && !slam) continue;
            try {
                if (!gpu_processor) gpu_processor = std::make_unique<GpuImageProcessor>(gpu_config);
                color_frame->gpu = gpu_processor->process(raw_frame->left_raw,raw_frame->left_metadata,
                    raw_frame->right_raw,raw_frame->right_metadata,depth,preview,slam);
                if (slam) slam_worker_->push(color_frame);
                if (depth) disp_worker_->push(color_frame);
                if (preview) prev_worker_->push(color_frame);
            } catch (const std::exception &e) {
                RCLCPP_ERROR(get_logger(), "CUDA preprocessing failed: %s",e.what());
                rclcpp::shutdown(); return;
            }
            continue;
        } else if (raw_bayer_mode_) {
            try {
                const auto left_bgr=bayerPreview(raw_frame->left_raw,raw_frame->left_metadata,preview_processor);
                const auto right_bgr=bayerPreview(raw_frame->right_raw,raw_frame->right_metadata,preview_processor);
                cv::cvtColor(left_bgr,color_frame->left_rgb,cv::COLOR_BGR2RGB);
                cv::cvtColor(right_bgr,color_frame->right_rgb,cv::COLOR_BGR2RGB);
            } catch (const std::exception &e) {
                RCLCPP_ERROR(get_logger(), "CPU Bayer conversion failed: %s",e.what());continue;
            }
        } else {
            cv::cvtColor(raw_frame->left_raw, color_frame->left_rgb, cv::COLOR_BayerRGGB2RGB);
            cv::cvtColor(raw_frame->right_raw, color_frame->right_rgb, cv::COLOR_BayerRGGB2RGB);
        }
        if (color_correction_enabled_ || color_output_srgb_) {
            try {
                if (sdk_ccm) {
                    correctRgbSpinnaker(color_frame->left_rgb, left_settings);
                    correctRgbSpinnaker(color_frame->right_rgb, right_settings);
                } else {
                    correctRgb(color_frame->left_rgb, color_correction_enabled_ ? color_ccm_left_ : cv::Matx33f::eye(), color_output_srgb_);
                    correctRgb(color_frame->right_rgb, color_correction_enabled_ ? color_ccm_right_ : cv::Matx33f::eye(), color_output_srgb_);
                }
            } catch (const std::exception & e) {
                RCLCPP_ERROR(get_logger(), "Color correction failed: %s", e.what());
                rclcpp::shutdown();
                return;
            }
        }
        if (raw_bayer_mode_ && slam_worker_) slam_worker_->push(color_frame);
        if (disp_worker_) disp_worker_->push(color_frame);
        if (prev_worker_) prev_worker_->push(color_frame);
    }
}

void PassiveStereoNode::startMavlink(bool send_vision, bool align_to_ekf)
{
    if (!slam_enabled_ || !get_parameter("slam_enu_publish").as_bool())
        throw std::invalid_argument("MAVLink requires slam_enabled and slam_enu_publish");
    MavlinkWorker::Config cfg;
    cfg.bridge_url = get_parameter("mavlink_bridge_url").as_string();
    cfg.message = get_parameter("mavlink_message").as_string();
    cfg.system_id = get_parameter("mavlink_system_id").as_int();
    cfg.component_id = get_parameter("mavlink_component_id").as_int();
    cfg.max_gap_sec = get_parameter("mavlink_max_gap_sec").as_double();
    cfg.map_yaw_deg = get_parameter("mavlink_map_yaw_deg").as_double();
    cfg.position_variance = get_parameter("mavlink_position_variance").as_double();
    cfg.angle_variance = get_parameter("mavlink_angle_variance").as_double();
    cfg.confidence = get_parameter("mavlink_confidence").as_double();
    cfg.receive_ekf = align_to_ekf;
    cfg.send_vision = send_vision;
    cfg.autopilot_system_id = get_parameter("mavlink_autopilot_system_id").as_int();
    cfg.ekf_max_skew_sec = get_parameter("mavlink_ekf_max_skew_sec").as_double();
    mavlink_worker_ = std::make_unique<MavlinkWorker>(cfg,
        [this] { return static_cast<uint64_t>(now().nanoseconds() / 1000); },
        [this](const std::string & error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                "Direct MAVLink I/O failed: %s", error.c_str());
        });
    mavlink_worker_for_slam_.store(mavlink_worker_.get());
    if (send_vision)
        RCLCPP_INFO(get_logger(), "MAVLink vision waits for camera-to-base TF before sending");
}

void PassiveStereoNode::onSlamReset(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
    if (slam_worker_) slam_worker_->reset();
    res->success = true;
    res->message = "SLAM reset";
}

void PassiveStereoNode::onToggleMavlinkVision(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
    try {
        bool enabled = true;
        if (mavlink_worker_) {
            enabled = mavlink_worker_->toggleVision();
        } else {
            startMavlink(true, false);
        }
        res->success = true;
        res->message = enabled ? "MAVLink vision enabled" : "MAVLink vision disabled";
    } catch (const std::exception & ex) {
        res->success = false;
        res->message = ex.what();
    }
}

void PassiveStereoNode::onSaveRawImages(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
    StereoFramePtr frame;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr sonar;
    {
        std::unique_lock lock(raw_snapshot_mutex_);
        raw_snapshot_.reset();
        raw_snapshot_requested_ = true;
        if (!raw_snapshot_ready_.wait_for(lock, std::chrono::seconds(2),
                [this] { return static_cast<bool>(raw_snapshot_); })) {
            raw_snapshot_requested_ = false;
            res->success = false;
            res->message = "No synchronized stereo pair arrived within 2 seconds";
            return;
        }
        frame = std::move(raw_snapshot_);
        sonar = snapshot_sonar_;
    }

    try {
        if (raw_bayer_mode_) writeStereoPair(raw_snapshot_writer_->directory(), *frame);
        else raw_snapshot_writer_->save(frame->left_raw, frame->right_raw,
                                        frame->left_metadata, frame->right_metadata);
        const auto directory = raw_snapshot_writer_->directory();
        if (!sonar) {
            res->success = true;
            res->message = "Stereo images saved to " + directory.string() +
                "; sonar unavailable on " + snapshot_sonar_sub_->get_topic_name();
            return;
        }
        std::filesystem::create_directories(directory / "sonar");
        writeSonarCloud(directory / "sonar", *sonar);
        res->message = directory.string();
        res->success = true;
    } catch (const std::exception & e) {
        res->success = false;
        res->message = e.what();
    }
}

}  // namespace passive_stereo_capture
RCLCPP_COMPONENTS_REGISTER_NODE(passive_stereo_capture::PassiveStereoNode)
