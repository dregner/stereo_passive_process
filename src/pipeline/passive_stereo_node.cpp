#include "passive_stereo_capture/pipeline/passive_stereo_node.hpp"
#include "passive_stereo_capture/recording/raw_sensor_recorder.hpp"
#include "passive_stereo_capture/recording/raw_snapshot.hpp"
#include "passive_stereo_capture/recording/raw_sensor_files.hpp"

#include <chrono>
#include <stdexcept>
#include <sstream>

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

    // Stop preprocessing before its consumers.
    preprocess_running_.store(false);
    preprocess_queue_.shutdown();
    if (preprocess_thread_.joinable()) preprocess_thread_.join();

    // Stop SLAM before MAVLink, which receives its pose samples.
    if (slam_worker_)  slam_worker_->stop();
    if (mavlink_worker_) mavlink_worker_->stop();
    if (disp_worker_)  disp_worker_->stop();
    if (prev_worker_)  prev_worker_->stop();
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
           << " inputs=" << slam_worker_->receivedFrames()
           << " input_errors=" << slam_worker_->inputErrors()
           << " pose=" << slam_worker_->poseStatus()
           << " tracked_image_dropped=" << slam_worker_->droppedTrackedImages()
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

    if (raw_recorder_) raw_recorder_->push(frame);
    if (slam_worker_ && !slam_gpu_input_) slam_worker_->push(frame);
    if (raw_bayer_mode_ || slam_gpu_input_ || disp_worker_ || prev_worker_)
        preprocess_queue_.push(std::move(frame));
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
        if (!raw_snapshot_writer_) {
            raw_snapshot_writer_ =
                std::make_unique<RawSnapshotWriter>(get_parameter("raw_image_output_dir").as_string());
            RCLCPP_INFO(get_logger(), "Saving raw snapshots to %s", raw_snapshot_writer_->directory().c_str());
        }
        const auto & directory = raw_snapshot_writer_->directory();
        if (raw_bayer_mode_ && color_correction_enabled_) {
            StereoFrame snapshot = *frame;
            processSnapshotColor(snapshot);
            writeStereoPair(directory, snapshot, /*save_color=*/true);
        } else if (raw_bayer_mode_) {
            writeStereoPair(directory, *frame);
        } else {
            StereoFrame snapshot = *frame;
            processSnapshotColor(snapshot);
            raw_snapshot_writer_->save(snapshot.left_raw, snapshot.right_raw,
                snapshot.left_metadata, snapshot.right_metadata, snapshot.left_rgb, snapshot.right_rgb);
        }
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
