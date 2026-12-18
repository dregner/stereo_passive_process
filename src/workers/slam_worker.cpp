#include "passive_stereo_capture/workers/slam_worker.hpp"
#include "passive_stereo_capture/processing/bayer_preview.hpp"
#include "passive_stereo_capture/processing/color_correction.hpp"
#include "passive_stereo_capture/processing/gpu_image_processor.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <cmath>
#include <fstream>
#include <mutex>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>

namespace passive_stereo_capture
{

// ORB-SLAM3: Z=forward, X=right, Y=down  -->  ROS ENU: X=forward, Y=left, Z=up
const tf2::Matrix3x3 SlamWorker::kOrbToRosEnu(
    0.0,  0.0,  1.0,
    -1.0,  0.0,  0.0,
    0.0, -1.0,  0.0);

SlamWorker::SlamWorker(
    rclcpp::Node * node,
    PosePub  pub_pose,
    CloudPub pub_cloud,
    PathPub  pub_path,
    const Config & cfg,
    ImagePub pub_tracked_image)
: node_(node),
  pub_pose_(std::move(pub_pose)),
  pub_cloud_(std::move(pub_cloud)),
  pub_path_(std::move(pub_path)),
  pub_tracked_image_(std::move(pub_tracked_image)),
  cfg_(cfg)
{
    if (!std::isfinite(cfg_.scale_factor) || cfg_.scale_factor <= 0.0)
        throw std::invalid_argument("slam_scale_factor must be finite and positive");
    const cv::FileStorage settings(cfg_.settings_file, cv::FileStorage::READ);
    if (!settings.isOpened())
        throw std::invalid_argument("Cannot open ORB-SLAM3 settings: " + cfg_.settings_file);
    calibrated_input_size_ = cv::Size(
        static_cast<int>(settings["Camera.width"]), static_cast<int>(settings["Camera.height"]));

    tf_buffer_      = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_    = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);

    slam_.reset(new ORB_SLAM3::System(
        cfg_.voc_file,
        cfg_.settings_file,
        ORB_SLAM3::System::STEREO,
        false));  // Run without the ORB-SLAM3 viewer.

    path_msg_.header.frame_id = cfg_.frame_id;

    RCLCPP_INFO(node_->get_logger(), "SlamWorker: ORB-SLAM3 initialised");
}

SlamWorker::~SlamWorker()
{
    stop();
}

void SlamWorker::push(StereoFramePtr frame)
{
    ++received_frames_;
    queue_.push(std::move(frame));
}

void SlamWorker::start()
{
    if (running_.load()) return;
    pub_cloud_.start();
    pub_path_.start();
    running_.store(true);
    if (pub_tracked_image_)
        tracked_image_thread_ = std::thread(&SlamWorker::publishTrackedImages, this);
    thread_ = std::thread(&SlamWorker::run, this);
}

void SlamWorker::stop()
{
    running_.store(false);
    queue_.shutdown();
    tracked_images_.shutdown();
    if (thread_.joinable()) thread_.join();
    if (tracked_image_thread_.joinable()) tracked_image_thread_.join();
    pub_cloud_.stop();
    pub_path_.stop();
}

void SlamWorker::reset()
{
    reset_requested_.store(true);
}

void SlamWorker::tryLookupTf()
{
    if (tf_cached_) return;
    try {
        auto t = tf_buffer_->lookupTransform(
            cfg_.parent_frame_id, cfg_.child_frame_id, tf2::TimePointZero);
        tf2::fromMsg(t.transform, T_base_cam_);
        tf_cached_ = true;
        RCLCPP_INFO(node_->get_logger(),
            "SlamWorker: TF [%s -> %s] cached",
            cfg_.parent_frame_id.c_str(), cfg_.child_frame_id.c_str());
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
            "SlamWorker: waiting for camera-to-base TF [%s -> %s]: %s",
            cfg_.parent_frame_id.c_str(), cfg_.child_frame_id.c_str(), ex.what());
    }
}

tf2::Transform SlamWorker::sophusToTf(const Sophus::SE3f & pose)
{
    Eigen::Matrix3d R = pose.rotationMatrix().cast<double>();
    Eigen::Vector3d t = pose.translation().cast<double>();

    tf2::Matrix3x3 Rm(R(0,0),R(0,1),R(0,2),
                      R(1,0),R(1,1),R(1,2),
                      R(2,0),R(2,1),R(2,2));
    tf2::Vector3 tv(t(0), t(1), t(2));
    if (cfg_.enu_publish) {
        Rm = kOrbToRosEnu * Rm;// * kOrbToRosEnu.transpose();
        tv = kOrbToRosEnu * tv;
    }
    return tf2::Transform(Rm, tv);
}

const char * SlamWorker::publishPose(
    const Sophus::SE3f & se3, const rclcpp::Time & stamp, int state)
{
    tf2::Transform T_map_cam = sophusToTf(se3.inverse());

    tf2::Transform T_map_body = T_map_cam;
    tf2::Transform T_vision = T_map_cam;
    if (tf_cached_) {
        T_map_body = T_map_cam * T_base_cam_.inverse();

        if (!initial_offset_set_) {
            initial_offset_.setIdentity();
            initial_offset_.setOrigin(T_map_body.getOrigin());
            initial_offset_set_ = true;
        }
        T_vision = initial_offset_.inverse() * T_map_body;
    }

    const auto usec = stamp.nanoseconds() / 1000;
    if (cfg_.vision_sink && tf_cached_ && cfg_.enu_publish && usec > 0) {
        VisionSample sample;
        sample.usec = static_cast<uint64_t>(usec);
        const auto & p = T_vision.getOrigin();
        const auto q = T_vision.getRotation();
        sample.position = Eigen::Vector3d(p.x(), p.y(), p.z());
        sample.orientation = Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z());
        sample.epoch = vision_epoch_;
        cfg_.vision_sink(std::move(sample));
    }

    tf2::Transform T_output = T_vision;
    if (cfg_.ekf_pose_at) {
        if (!tf_cached_) return "waiting_tf";
        if (!map_origin_) return "waiting_map";
        if (usec <= 0) return "invalid_stamp";
        auto alignment = map_alignments_.find(*map_origin_);
        if (alignment == map_alignments_.end()) {
            const auto pose = cfg_.ekf_pose_at(static_cast<uint64_t>(usec));
            if (!pose) {
                RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                    "SlamWorker: map origin %lu awaiting synchronized, healthy MAVLink EKF pose",
                    *map_origin_);
                return "waiting_ekf";
            }
            const Eigen::Quaterniond q(pose->linear());
            const auto p = pose->translation();
            const tf2::Transform T_enu_body(
                tf2::Quaternion(q.x(), q.y(), q.z(), q.w()), tf2::Vector3(p.x(), p.y(), p.z()));
            const auto T_enu_map = T_enu_body * T_map_body.inverse();
            alignment = map_alignments_.emplace(*map_origin_, T_enu_map).first;
            const auto & t = T_enu_map.getOrigin();
            RCLCPP_INFO(node_->get_logger(),
                "SlamWorker: aligned map origin %lu to EKF ENU (translation %.2f, %.2f, %.2f m)",
                *map_origin_, t.x(), t.y(), t.z());
        }
        T_output = alignment->second * T_map_body;
    }
    if (cfg_.tf_publish) {
        if(!tf_cached_) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                "SlamWorker: TF [%s -> %s] not yet available; publishing pose in "
                "camera frame until TF arrives",
                cfg_.parent_frame_id.c_str(), cfg_.child_frame_id.c_str());
        }
        geometry_msgs::msg::TransformStamped ts;
        ts.header.stamp    = stamp;
        ts.header.frame_id = cfg_.frame_id;
        ts.child_frame_id  = tf_cached_ ? cfg_.parent_frame_id : cfg_.child_frame_id;
        tf2::toMsg(T_output, ts.transform);
        tf_broadcaster_->sendTransform(ts);
    }

    auto msg = std::make_unique<geometry_msgs::msg::PoseWithCovarianceStamped>();
    msg->header.stamp    = stamp;
    msg->header.frame_id = cfg_.frame_id;
    tf2::toMsg(T_output, msg->pose.pose);

    std::fill(msg->pose.covariance.begin(), msg->pose.covariance.end(), 0.0);
    if (state == 2 || state == 5) {
        msg->pose.covariance[0]  = 0.05;
        msg->pose.covariance[7]  = 0.05;
        msg->pose.covariance[14] = 0.05;
        msg->pose.covariance[21] = 0.1;
        msg->pose.covariance[28] = 0.1;
        msg->pose.covariance[35] = 0.1;
    } else if (state == 3) {
        msg->pose.covariance.fill(1.0);
    } else {
        msg->pose.covariance.fill(-1.0);
    }

    if (pub_pose_) {
        pub_pose_->publish(*msg);
    }

    // Accumulate path and publish if subscribed
    if (cfg_.path_pub_hz > 0.0 && pub_path_.hasSubscribers()) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = msg->header;
        ps.pose = msg->pose.pose;
        path_msg_.header.stamp = stamp;
        path_msg_.poses.push_back(ps);
        if (path_msg_.poses.size() > 5000) {
            path_msg_.poses.erase(path_msg_.poses.begin(), path_msg_.poses.begin() + 1000);
        }
        if (path_limiter_.ready(stamp.seconds(), cfg_.path_pub_hz)) {
            pub_path_.push(std::make_unique<nav_msgs::msg::Path>(path_msg_));
        }
    }
    return "published";
}

void SlamWorker::publishCloud(const rclcpp::Time & stamp, ORB_SLAM3::Map * map)
{
    tf2::Transform T_output_map = tf2::Transform::getIdentity();
    std::unique_lock<std::mutex> map_lock;
    if (cfg_.ekf_pose_at) {
        if (!map || !map_origin_) return;
        const auto alignment = map_alignments_.find(*map_origin_);
        if (alignment == map_alignments_.end()) return;
        map_lock = std::unique_lock(map->mMutexMapUpdate, std::try_to_lock);
        if (!map_lock || map->GetInitKFid() != *map_origin_) return;
        T_output_map = alignment->second;
    } else if (initial_offset_set_) {
        T_output_map = initial_offset_.inverse();
    }
    auto pts = slam_->GetAllMapPoints();
    std::vector<std::array<float,3>> valid_pts;
    valid_pts.reserve(pts.size());

    for (auto * p : pts) {
        if (!p || p->isBad() || (map && p->GetMap() != map)) continue;
        Eigen::Vector3f wp = p->GetWorldPos();
        tf2::Vector3 pt_orb(wp(0), wp(1), wp(2));
        tf2::Vector3 pt_ros = T_output_map * (cfg_.enu_publish ? kOrbToRosEnu * pt_orb : pt_orb);
        valid_pts.push_back({static_cast<float>(pt_ros.x()),
                             static_cast<float>(pt_ros.y()),
                             static_cast<float>(pt_ros.z())});
    }
    if (map_lock) map_lock.unlock();
    if (map && valid_pts.empty()) return;

    if (valid_pts.empty()) return;

    auto cloud = std::make_unique<sensor_msgs::msg::PointCloud2>();
    cloud->header.stamp    = stamp;
    cloud->header.frame_id = cfg_.frame_id;
    cloud->height = 1;
    cloud->width  = static_cast<uint32_t>(valid_pts.size());
    cloud->is_dense = true;
    cloud->is_bigendian = false;
    cloud->fields.resize(3);
    for (int i = 0; i < 3; ++i) {
        cloud->fields[i].name     = std::string(1, "xyz"[i]);
        cloud->fields[i].offset   = i * 4;
        cloud->fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
        cloud->fields[i].count    = 1;
    }
    cloud->point_step = 12;
    cloud->row_step   = 12 * cloud->width;
    cloud->data.resize(cloud->row_step);
    std::memcpy(cloud->data.data(), valid_pts.data(), cloud->row_step);
    pub_cloud_.push(std::move(cloud));
}

void SlamWorker::queueTrackedImage(const rclcpp::Time & stamp)
{
    if (!pub_tracked_image_ || pub_tracked_image_->get_subscription_count() == 0) return;
    if (!tracked_image_limiter_.ready(stamp.seconds(), cfg_.tracked_image_hz)) return;

    // ORB's drawer uses the actual tracking image (including internal rectification
    // and resizing) and excludes outliers. Raw input pixels can be misaligned.
    try {
        auto image = slam_->GetTrackingImage();
        if (!image.empty()) tracked_images_.push({std::move(image), stamp});
    } catch (const cv::Exception & ex) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
            "SLAM tracked image rendering failed: %s", ex.what());
    }
}

void SlamWorker::publishTrackedImages()
{
    rclcpp::Clock clock(RCL_STEADY_TIME);
    while (running_.load()) {
        TrackedImage frame;
        if (!tracked_images_.pop(frame) || !running_.load()) continue;
        if (pub_tracked_image_->get_subscription_count() == 0) continue;
        try {
            sensor_msgs::msg::CompressedImage msg;
            msg.header.stamp = frame.stamp;
            msg.header.frame_id = cfg_.child_frame_id;
            msg.format = "bgr8; jpeg compressed bgr8";
            if (cv::imencode(".jpg", frame.image, msg.data, {cv::IMWRITE_JPEG_QUALITY, 80}))
                pub_tracked_image_->publish(std::move(msg));
        } catch (const std::exception & ex) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), clock, 5000,
                "SLAM tracked image publication failed: %s", ex.what());
        }
    }
}

void SlamWorker::run()
{
    cudaStream_t download_stream = nullptr;
    struct StreamCleanup {
        cudaStream_t &stream;
        ~StreamCleanup() { if(stream) cudaStreamDestroy(stream); }
    } stream_cleanup{download_stream};
    std::ofstream trace;
    if (!cfg_.trace_path.empty()) {
        trace.open(cfg_.trace_path);
        if (!trace) RCLCPP_WARN(node_->get_logger(), "Cannot open SLAM trace file");
        else trace << "frame_id,stamp_ns,frame_gap,queue_ms,track_ms,total_ms,state,prepare_ms,"
                      "publish_ms,release_ms,camera_dt_ms,slam_queue_drops,pose_status\n";
    }
    uint64_t previous_frame_id = 0;
    double previous_timestamp_sec = 0.0;
    bool have_previous_frame = false;
    std::unique_ptr<Spinnaker::ImageProcessor> bayer_processor;
    const auto cpuGray = [&](const cv::Mat & raw, const FrameMetadata & metadata,
                             const cv::Matx33f & ccm, const std::string & profile_serial,
                             cv::Mat & gray) {
        const auto & format = metadata.at("pixel_format");
        if (!profile_serial.empty() &&
            (format != "BayerRG12p" || metadata.at("serial") != profile_serial))
            throw std::invalid_argument("SLAM shadow profile requires the calibrated RG12p stereo pair");
        if (format == "BayerRG8" && !cfg_.color_correction && !cfg_.output_srgb) {
            cv::cvtColor(raw, gray, cv::COLOR_BayerRGGB2GRAY);
            return;
        }

        cv::Mat rgb;
        if (format == "BayerRG8") {
            cv::cvtColor(raw, rgb, cv::COLOR_BayerRGGB2RGB);
        } else {
            if (!bayer_processor) bayer_processor = std::make_unique<Spinnaker::ImageProcessor>();
            const auto bgr = bayerPreview(raw, metadata, *bayer_processor);
            cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
        }
        if (cfg_.color_correction || cfg_.output_srgb) correctRgb(rgb, ccm, cfg_.output_srgb);
        cv::cvtColor(rgb, gray, cv::COLOR_RGB2GRAY);
    };
    while (running_.load()) {
        StereoFramePtr frame;
        if (!queue_.pop(frame)) continue;
        const auto processing_start = std::chrono::steady_clock::now();

        if (reset_requested_.exchange(false)) {
            slam_->Reset();
            slam_->ResetActiveMap();
            initial_offset_set_ = false;
            ++vision_epoch_;
            map_origin_.reset();
            map_alignments_.clear();
            path_msg_.poses.clear();
            RCLCPP_INFO(node_->get_logger(), "SlamWorker: SLAM reset applied");
        }

        tryLookupTf();

        cv::Mat left_small, right_small;
        try {
            cv::Mat left_gray, right_gray;
            if (frame->gpu && frame->gpu->slam_left && frame->gpu->slam_right) {
                try {
                    if (!download_stream) {
                        const auto status = cudaStreamCreateWithFlags(&download_stream, cudaStreamNonBlocking);
                        if (status != cudaSuccess) throw std::runtime_error(cudaGetErrorString(status));
                    }
                    downloadGpuImage(*frame->gpu->slam_left, frame->gpu->ready, left_gray, download_stream);
                    downloadGpuImage(*frame->gpu->slam_right, frame->gpu->ready, right_gray, download_stream);
                } catch (const std::exception & e) {
                    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                        "SLAM CUDA download failed, converting this pair on CPU: %s", e.what());
                    left_gray.release();
                    right_gray.release();
                }
            }
            if (left_gray.empty() || right_gray.empty()) {
                if (!frame->left_rgb.empty() && !frame->right_rgb.empty()) {
                    cv::cvtColor(frame->left_rgb, left_gray, cv::COLOR_RGB2GRAY);
                    cv::cvtColor(frame->right_rgb, right_gray, cv::COLOR_RGB2GRAY);
                } else {
                    cpuGray(frame->left_raw, frame->left_metadata, cfg_.ccm_left, cfg_.profile_left_serial, left_gray);
                    cpuGray(frame->right_raw, frame->right_metadata, cfg_.ccm_right, cfg_.profile_right_serial, right_gray);
                }
            }
            if (left_gray.empty() || left_gray.size() != right_gray.size())
                throw std::invalid_argument("SLAM stereo input requires two nonempty images of equal size");

            if (cfg_.scale_factor != 1.0 && cfg_.scale_factor > 0.0) {
                cv::resize(left_gray, left_small, cv::Size(), cfg_.scale_factor, cfg_.scale_factor, cv::INTER_LINEAR);
                cv::resize(right_gray, right_small, cv::Size(), cfg_.scale_factor, cfg_.scale_factor, cv::INTER_LINEAR);
            } else {
                left_small = left_gray;
                right_small = right_gray;
            }
            if (calibrated_input_size_.width > 0 && calibrated_input_size_.height > 0 &&
                left_small.size() != calibrated_input_size_) {
                throw std::invalid_argument(
                    "SLAM input is " + std::to_string(left_small.cols) + "x" +
                    std::to_string(left_small.rows) + " after scaling, but the ORB settings expect " +
                    std::to_string(calibrated_input_size_.width) + "x" +
                    std::to_string(calibrated_input_size_.height) +
                    "; check slam_scale_factor and slam_settings_file");
            }
            if (cfg_.clahe_enabled) {
                clahe_gray_->apply(left_small, left_small);
                clahe_gray_->apply(right_small, right_small);
            }
        } catch (const std::exception &e) {
            ++input_errors_;
            pose_status_.store("input_error");
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                "SLAM input preparation failed for pair %lu: %s", frame->frame_id, e.what());
            continue;
        }

        const auto tracking_start = std::chrono::steady_clock::now();
        auto se3  = slam_->TrackStereo(left_small, right_small, frame->timestamp_sec);
        const auto tracking_finish = std::chrono::steady_clock::now();
        int state = slam_->GetTrackingState();
        last_tracking_state_.store(state);
        processed_frames_++;
        queueTrackedImage(frame->stamp);

        const bool visual_tracking = state == 2 || state == 5;
        bool tracking = visual_tracking;
        ORB_SLAM3::Map * map = nullptr;
        if (tracking && cfg_.ekf_pose_at) {
            for (auto * point : slam_->GetTrackedMapPoints()) {
                if (!point || point->isBad()) continue;
                map = point->GetMap();
                if (map) break;
            }
            if (map) {
                const auto origin = map->GetInitKFid();
                const int big_change = map->GetLastBigChangeIdx();
                if (map_origin_ && *map_origin_ != origin) {
                    ++vision_epoch_;
                    // A merge can switch maps while TrackStereo returns. A just
                    // initialized stereo map has one keyframe and a valid pose.
                    tracking = map->KeyFramesInMap() == 1;
                    if (map_alignments_.contains(origin)) {
                        path_msg_.poses.clear();
                        RCLCPP_INFO(node_->get_logger(),
                            "SlamWorker: returning to aligned map origin %lu", origin);
                    }
                } else if (map_origin_ && big_change != map_big_change_) {
                    ++vision_epoch_;
                }
                map_origin_ = origin;
                map_big_change_ = big_change;
            } else {
                tracking = false;
            }
        }
        if (!tracking && vision_tracking_) ++vision_epoch_;
        vision_tracking_ = tracking;
        const char * pose_status = visual_tracking ? "waiting_map" : "no_tracking";
        if (tracking) pose_status = publishPose(se3, frame->stamp, state);
        pose_status_.store(pose_status);

        // Throttle map cloud publishing & check subscriptions
        bool pub_cloud_now = false;
        if (pub_cloud_.hasSubscribers()) {
            if (!last_cloud_pub_init_) {
                pub_cloud_now = true;
                last_cloud_pub_init_ = true;
                last_cloud_pub_ = frame->stamp;
            } else if ((frame->stamp - last_cloud_pub_).seconds() >= (1.0 / std::max(0.1, cfg_.cloud_pub_hz))) {
                pub_cloud_now = true;
                last_cloud_pub_ = frame->stamp;
            }
        }
        if (pub_cloud_now && (tracking || !cfg_.ekf_pose_at)) {
            publishCloud(frame->stamp, map);
        }
        const auto received_at = frame->received_at;
        const auto frame_id = frame->frame_id;
        const auto stamp_ns = frame->stamp.nanoseconds();
        const auto timestamp_sec = frame->timestamp_sec;
        const auto publishing_finish = std::chrono::steady_clock::now();
        frame.reset(); // Include storage reclamation in frame latency metrics.
        const auto finish = std::chrono::steady_clock::now();
        metrics_.record(processing_start, received_at);
        if (trace) {
            const auto ms = [](auto a, auto b) {
                return std::chrono::duration<double, std::milli>(b-a).count();
            };
            const auto gap = have_previous_frame && frame_id >= previous_frame_id
                ? frame_id - previous_frame_id : 0;
            trace << frame_id << ',' << stamp_ns << ',' << gap << ','
                  << ms(received_at, processing_start) << ','
                  << ms(tracking_start, tracking_finish) << ','
                  << ms(processing_start, finish) << ',' << state << ','
                  << ms(processing_start, tracking_start) << ','
                  << ms(tracking_finish, publishing_finish) << ','
                  << ms(publishing_finish, finish) << ','
                  << (have_previous_frame ? (timestamp_sec - previous_timestamp_sec) * 1000.0 : 0.0)
                  << ',' << queue_.dropped() << ',' << pose_status << '\n';
        }
        previous_frame_id = frame_id;
        previous_timestamp_sec = timestamp_sec;
        have_previous_frame = true;
    }
}

}  // namespace passive_stereo_capture
