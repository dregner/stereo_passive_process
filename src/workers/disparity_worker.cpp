#include "passive_stereo_capture/workers/disparity_worker.hpp"
#include "passive_stereo_capture/processing/gpu_image_processor.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <fstream>
#include <cerrno>
#ifdef __linux__
#include <sys/resource.h>
#endif
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace passive_stereo_capture
{

DisparityWorker::DisparityWorker(PointCloud2Pub pub_cloud, CompressedImagePub pub_disp_img,
                                 const StereoCalib & calib, const Config & cfg)
    : pub_cloud_(std::move(pub_cloud)), pub_disp_img_(std::move(pub_disp_img)), cfg_(cfg), calib_(calib)
{
    if (cfg_.backend != "retinify")
        throw std::invalid_argument("Only the retinify disparity backend is supported");
    if (!calib_.isLoaded()) throw std::invalid_argument("Retinify needs loaded calibration");
    if (cfg_.depth_mode != "fast" && cfg_.depth_mode != "balanced" && cfg_.depth_mode != "accurate")
        throw std::invalid_argument("depth_mode must be fast, balanced or accurate");
}

DisparityWorker::~DisparityWorker()
{
    stop();
    if (h_pinned_disp_) {
        cudaFreeHost(h_pinned_disp_);
    }
    if (h_pinned_xyz_) {
        cudaFreeHost(h_pinned_xyz_);
    }
    if (h_pinned_rect_left_) {
        cudaFreeHost(h_pinned_rect_left_);
    }
}

void DisparityWorker::push(StereoFramePtr frame)
{
    queue_.push(std::move(frame));
}

void DisparityWorker::start()
{
    if (running_.load()) return;
    pub_cloud_.start();
    running_.store(true);
    thread_ = std::thread(&DisparityWorker::run, this);
}

void DisparityWorker::stop()
{
    running_.store(false);
    queue_.shutdown();
    if (thread_.joinable()) thread_.join();
    pub_cloud_.stop();
}

bool DisparityWorker::initPipeline(uint32_t W, uint32_t H)
{
    retinify::DepthMode mode = retinify::DepthMode::ACCURATE;
    if (cfg_.depth_mode == "fast")
        mode = retinify::DepthMode::FAST;
    else if (cfg_.depth_mode == "balanced")
        mode = retinify::DepthMode::BALANCED;

    retinify::CalibrationParameters calib{};
    calib.imageWidth = W;
    calib.imageHeight = H;

    // Scale calibration intrinsics if actual image resolution differs from calib file
    double sx = (calib_.width() > 0) ? (static_cast<double>(W) / calib_.width()) : 1.0;
    double sy = (calib_.height() > 0) ? (static_cast<double>(H) / calib_.height()) : 1.0;

    if (std::abs(sx - 1.0) > 1e-3 || std::abs(sy - 1.0) > 1e-3) {
        std::cout << "[DisparityWorker] Scaling calibration parameters by (" << sx << ", " << sy
                  << ") to match frame size " << W << "x" << H << std::endl;
    } else
        std::cout << "[DisparityWorker] No scaling factor: " << sx << ", " << sy << std::endl;
    // Retinify owns rectification: give it RAW images and RAW calibration.
    // Never combine raw pixels with rectified P matrices / identity extrinsics.
    calib.leftIntrinsics.fx = calib_.fx_l() * sx;
    calib.leftIntrinsics.fy = calib_.fy_l() * sy;
    calib.leftIntrinsics.cx = (calib_.cx_l() + 0.5) * sx - 0.5;
    calib.leftIntrinsics.cy = (calib_.cy_l() + 0.5) * sy - 0.5;
    calib.rightIntrinsics.fx = calib_.fx_r() * sx;
    calib.rightIntrinsics.fy = calib_.fy_r() * sy;
    calib.rightIntrinsics.cx = (calib_.cx_r() + 0.5) * sx - 0.5;
    calib.rightIntrinsics.cy = (calib_.cy_r() + 0.5) * sy - 0.5;
    calib.leftDistortion = calib_.toRetinifyDistortion(calib_.leftDistortions());
    calib.rightDistortion = calib_.toRetinifyDistortion(calib_.rightDistortions());
    calib.rotation = calib_.rot();
    calib.translation = calib_.trans();

    auto status = pipeline_.Initialize(W, H, retinify::PixelFormat::RGB8, mode, calib);
    if (!status.IsOK()) {
        std::cerr << "[DisparityWorker] Retinify Initialize failed with code "
                  << static_cast<int>(status.Code()) << std::endl;
        return false;
    }

    // ── Disparity pinned buffer ───────────────────────────────────────────────
    size_t disp_bytes = static_cast<size_t>(W) * H * sizeof(float);
    if (pinned_disp_bytes_ < disp_bytes) {
        if (h_pinned_disp_) {
            cudaFreeHost(h_pinned_disp_);
            h_pinned_disp_ = nullptr;
        }
        if (cudaHostAlloc(&h_pinned_disp_, disp_bytes, cudaHostAllocDefault) == cudaSuccess) {
            pinned_disp_bytes_ = disp_bytes;
        } else {
            h_pinned_disp_ = nullptr;
            cpu_disp_buf_.resize(static_cast<size_t>(W) * H);
        }
    }

    if (pub_cloud_.enabled()) {
        // ── XYZ pinned buffer ─────────────────────────────────────────────────────
        size_t xyz_bytes = static_cast<size_t>(W) * H * 3 * sizeof(float);
        if (pinned_xyz_bytes_ < xyz_bytes) {
            if (h_pinned_xyz_) {
                cudaFreeHost(h_pinned_xyz_);
                h_pinned_xyz_ = nullptr;
            }
            if (cudaHostAlloc(&h_pinned_xyz_, xyz_bytes, cudaHostAllocDefault) != cudaSuccess) {
                h_pinned_xyz_ = nullptr;
                return false;
            }
            pinned_xyz_bytes_ = xyz_bytes;
        }

        // ── Rectified Left RGB pinned buffer ──────────────────────────────────────
        size_t rect_left_bytes = static_cast<size_t>(W) * H * 3 * sizeof(uint8_t);
        if (pinned_rect_left_bytes_ < rect_left_bytes) {
            if (h_pinned_rect_left_) {
                cudaFreeHost(h_pinned_rect_left_);
                h_pinned_rect_left_ = nullptr;
            }
            if (cudaHostAlloc(&h_pinned_rect_left_, rect_left_bytes, cudaHostAllocDefault) == cudaSuccess) {
                pinned_rect_left_bytes_ = rect_left_bytes;
                rect_left_rgb_ =
                    cv::Mat(static_cast<int>(H), static_cast<int>(W), CV_8UC3, h_pinned_rect_left_);
            } else {
                h_pinned_rect_left_ = nullptr;
                rect_left_rgb_.create(static_cast<int>(H), static_cast<int>(W), CV_8UC3);
            }
        }

        if (h_pinned_rect_left_) {
            rect_left_rgb_ = cv::Mat(static_cast<int>(H), static_cast<int>(W), CV_8UC3, h_pinned_rect_left_);
        }

    } // Cloud-only buffers are unnecessary for compressed disparity output.

    pipeline_W_ = W;
    pipeline_H_ = H;
    pipeline_init_ = true;
    return true;
}

size_t DisparityWorker::compactCloud(const float * xyz, const uint8_t * img_rgb, uint32_t W, uint32_t H,
                                     int u0, int v0, int u1, int v1, int step, float max_dist_sq,
                                     int img_step, void * out_buf, bool with_conf, const float * disp,
                                     int disp_step, int conf_radius, float conf_alpha, float min_conf)
{
    auto * dst = static_cast<uint8_t *>(out_buf);
    size_t total_pts = 0;
    for (int v = v0; v < v1; v += step) {
        const float * xyz_row = xyz + v * static_cast<int>(W) * 3;
        const uint8_t * img_row = img_rgb + v * img_step;

        for (int u = u0; u < u1; u += step) {
            float X = xyz_row[u * 3 + 0], Y = xyz_row[u * 3 + 1], Z = xyz_row[u * 3 + 2];
            if (Z <= 0.05f || !std::isfinite(X) || !std::isfinite(Y) || !std::isfinite(Z)) continue;
            if (max_dist_sq > 0.f && (X * X + Y * Y + Z * Z) > max_dist_sq) continue;

            float conf = 1.f;
            if (with_conf && disp && conf_radius > 0) {
                float sum = 0.f, sum_sq = 0.f;
                int nb = 0;
                for (int dv = -conf_radius; dv <= conf_radius; ++dv) {
                    int vv = v + dv;
                    if (vv < 0 || vv >= (int)H) continue;
                    const float * nb_row = reinterpret_cast<const float *>(
                        reinterpret_cast<const char *>(disp) + vv * disp_step);
                    for (int du = -conf_radius; du <= conf_radius; ++du) {
                        int uu = u + du;
                        if (uu < 0 || uu >= (int)W) continue;
                        float dn = nb_row[uu];
                        if (std::isfinite(dn) && dn > 0.f) {
                            sum += dn;
                            sum_sq += dn * dn;
                            nb++;
                        }
                    }
                }
                if (nb > 1) {
                    float mean = sum / nb;
                    float sigma = std::sqrt(std::max((sum_sq / nb) - mean * mean, 0.f));
                    conf = 1.f / (1.f + conf_alpha * sigma);
                    if (conf < min_conf) continue;
                } else {
                    continue;
                }
            }

            uint8_t r = img_row[u * 3 + 0], g = img_row[u * 3 + 1], b = img_row[u * 3 + 2]; // RGB8 contract
            uint32_t rgb = (uint32_t(r) << 16) | (uint32_t(g) << 8) | uint32_t(b);

            if (with_conf) {
                const PointXYZRGBConf point{X, Y, Z, rgb, conf};
                std::memcpy(dst + total_pts * sizeof(point), &point, sizeof(point));
            } else {
                const PointXYZRGB point{X, Y, Z, rgb};
                std::memcpy(dst + total_pts * sizeof(point), &point, sizeof(point));
            }
            ++total_pts;
        }
    }
    return total_pts;
}

bool DisparityWorker::prepareInput(const StereoFramePtr & frame, bool device_input, cv::Mat & left_rgb,
                                   cv::Mat & right_rgb, uint32_t & W, uint32_t & H)
{
    if (device_input) {
        W = frame->gpu->left->width;
        H = frame->gpu->left->height;
        if (frame->gpu->right->width != static_cast<int>(W) ||
            frame->gpu->right->height != static_cast<int>(H)) {
            RCLCPP_ERROR(rclcpp::get_logger("DisparityWorker"), "GPU stereo geometry mismatch");
            return false;
        }
    } else {
        // CPU compatibility input still uses the same Retinify matcher.
        left_rgb = frame->left_rgb;
        right_rgb = frame->right_rgb;
        if (left_rgb.empty() || right_rgb.empty()) return false;
        if (cfg_.width > 0 && cfg_.height > 0 && left_rgb.size() != cv::Size(cfg_.width, cfg_.height)) {
            cv::resize(left_rgb, left_rgb, cv::Size(cfg_.width, cfg_.height), 0, 0, cv::INTER_AREA);
            cv::resize(right_rgb, right_rgb, cv::Size(cfg_.width, cfg_.height), 0, 0, cv::INTER_AREA);
        }
        if (cfg_.clahe_enabled) {
            left_rgb = applyClaheRGB(left_rgb, clahe_);
            right_rgb = applyClaheRGB(right_rgb, clahe_);
        }
        W = left_rgb.cols;
        H = left_rgb.rows;
    }
    return true;
}

void DisparityWorker::publishDisparity(const rclcpp::Time & stamp, const float * disp_ptr, uint32_t W,
                                       uint32_t H)
{
    cv::Mat disp_colored(static_cast<size_t>(H), static_cast<size_t>(W), CV_8UC3);
    const auto col_status = retinify::ColorizeDisparity(
        disp_ptr, W * sizeof(float), disp_colored.ptr<uint8_t>(), disp_colored.step[0], W, H, 256.0f);
    const bool colorized = col_status.IsOK();
    if (colorized) cv::cvtColor(disp_colored, disp_colored, cv::COLOR_RGB2BGR);
    if (colorized) {
        cv::imencode(".jpg", disp_colored, disp_jpeg_buf_, {cv::IMWRITE_JPEG_QUALITY, 20});

        sensor_msgs::msg::CompressedImage img_msg;
        img_msg.header.stamp = stamp;
        img_msg.header.frame_id = cfg_.frame_id;
        img_msg.format = "jpeg";
        img_msg.data = disp_jpeg_buf_;
        pub_disp_img_->publish(img_msg);
    }
}

std::optional<size_t> DisparityWorker::publishPointCloud(const rclcpp::Time & stamp, const float * disp_ptr,
                                                         bool disp_retrieved, uint32_t W, uint32_t H)
{
    const auto pc_status =
        pipeline_.RetrievePointCloud(h_pinned_xyz_, static_cast<size_t>(W) * 3 * sizeof(float));
    if (!pc_status.IsOK()) return std::nullopt;
    const float * xyz_ptr = h_pinned_xyz_;
    uint8_t * color_ptr = rect_left_rgb_.ptr<uint8_t>();
    const size_t color_stride = rect_left_rgb_.step;
    const auto rect_status = pipeline_.RetrieveRectifiedLeftImage(color_ptr, color_stride);
    if (!rect_status.IsOK()) return std::nullopt;

    float sampling = static_cast<float>(std::clamp(cfg_.sampling_factor, 0.01, 1.0));
    int step_px = std::max(1, static_cast<int>(1.f / sampling));
    double crop = std::clamp(cfg_.crop_factor, 0.01, 1.0);
    int cw = static_cast<int>(W * crop), ch = static_cast<int>(H * crop);
    int u0 = (static_cast<int>(W) - cw) / 2, v0 = (static_cast<int>(H) - ch) / 2;
    int u1 = u0 + cw, v1 = v0 + ch;
    float mdsq = (cfg_.max_dist > 0) ? static_cast<float>(cfg_.max_dist * cfg_.max_dist) : -1.f;

    bool wconf = cfg_.publish_confidence && disp_retrieved;
    const auto sample_count = [cw, ch](int stride) -> size_t {
        return ((size_t(cw) + stride - 1) / stride) * ((size_t(ch) + stride - 1) / stride);
    };
    // Increase the stride uniformly across the image to fit the budget.
    while (cfg_.cloud_max_points > 0 && sample_count(step_px) > cfg_.cloud_max_points) {
        ++step_px;
    }
    const uint32_t pt_step = wconf ? sizeof(PointXYZRGBConf) : sizeof(PointXYZRGB);
    cpu_point_buf_.resize(sample_count(step_px) * pt_step);

    size_t valid = compactCloud(
        xyz_ptr, color_ptr, W, H, u0, v0, u1, v1, step_px, mdsq, static_cast<int>(color_stride),
        cpu_point_buf_.data(), wconf, disp_ptr, static_cast<int>(W * sizeof(float)), cfg_.confidence_radius,
        static_cast<float>(cfg_.confidence_alpha), static_cast<float>(cfg_.min_confidence));

    if (valid > 0) {
        size_t data_sz = valid * pt_step;

        auto cloud = std::make_unique<sensor_msgs::msg::PointCloud2>();
        cloud->header.stamp = stamp;
        cloud->header.frame_id = cfg_.frame_id;
        cloud->height = 1;
        cloud->width = static_cast<uint32_t>(valid);
        cloud->is_dense = false;
        cloud->is_bigendian = false;

        sensor_msgs::PointCloud2Modifier mod(*cloud);
        if (wconf) {
            mod.setPointCloud2Fields(5, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                                     sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                                     sensor_msgs::msg::PointField::FLOAT32, "rgb", 1,
                                     sensor_msgs::msg::PointField::UINT32, "confidence", 1,
                                     sensor_msgs::msg::PointField::FLOAT32);
        } else {
            mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                                     sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                                     sensor_msgs::msg::PointField::FLOAT32, "rgb", 1,
                                     sensor_msgs::msg::PointField::UINT32);
        }
        cloud->point_step = pt_step;
        cloud->row_step = cloud->width * pt_step;

        cloud->data.resize(data_sz);
        std::memcpy(cloud->data.data(), cpu_point_buf_.data(), data_sz);

        pub_cloud_.push(std::move(cloud));
    } else {
        empty_clouds_++;
    }
    return valid;
}

void DisparityWorker::run()
{
#ifdef __linux__
    // On Linux PRIO_PROCESS with id=0 addresses this thread. Keep acquisition
    // and tracking at their existing priority, and never increase our priority.
    if (cfg_.nice > 0) {
        errno = 0;
        const int current = getpriority(PRIO_PROCESS, 0);
        if (errno || setpriority(PRIO_PROCESS, 0, std::max(current, cfg_.nice)) != 0)
            std::cerr << "[DisparityWorker] Could not lower depth thread CPU priority\n";
    }
#endif
    std::ofstream trace;
    if (!cfg_.trace_path.empty()) {
        trace.open(cfg_.trace_path);
        if (!trace) std::cerr << "Cannot open disparity trace file; profiling disabled\n";
        trace << "frame_id,stamp_ns,queue_ms,prepare_ms,execute_ms,output_ms,total_ms,points\n";
    }
    while (running_.load()) {
        StereoFramePtr frame;
        if (!queue_.pop(frame)) continue;
        // No output consumer: avoid rectification, inference and image enhancement.
        // Capture and SLAM continue independently at their configured rates.
        const bool has_cloud_sub = pub_cloud_.hasSubscribers();
        const bool has_img_sub = pub_disp_img_ && pub_disp_img_->get_subscription_count() > 0;
        if (!has_cloud_sub && !has_img_sub) continue;
        if (cfg_.process_hz > 0.0 && !process_limiter_.ready(frame->stamp.seconds(), cfg_.process_hz))
            continue;
        const double stamp_sec = frame->stamp.seconds();
        const bool pub_cloud_now = has_cloud_sub && cloud_limiter_.ready(stamp_sec, cfg_.cloud_hz);
        const bool pub_img_now = has_img_sub && image_limiter_.ready(stamp_sec, cfg_.image_hz);
        if (!pub_cloud_now && !pub_img_now) continue;
        const auto processing_start = std::chrono::steady_clock::now();
        cv::Mat left_rgb, right_rgb;
        const bool device_input = frame->gpu && frame->gpu->left && frame->gpu->right;
        uint32_t W, H;
        if (!prepareInput(frame, device_input, left_rgb, right_rgb, W, H)) continue;
        if (!pipeline_init_ || pipeline_W_ != W || pipeline_H_ != H) {
            if (!initPipeline(W, H)) continue;
        }
        const auto prepared = std::chrono::steady_clock::now();
        retinify::Status status;
        if (device_input) {
            status =
                pipeline_.ExecuteDevice(frame->gpu->left->data, frame->gpu->left->pitch,
                                        frame->gpu->right->data, frame->gpu->right->pitch, frame->gpu->ready);
        } else {
            status = pipeline_.Execute(left_rgb.ptr<uint8_t>(), left_rgb.step, right_rgb.ptr<uint8_t>(),
                                       right_rgb.step);
        }
        // Drain both device and host inputs, including partial/error submissions,
        // before releasing their storage. No image download is performed here.
        const auto completion = pipeline_.Synchronize();
        if (!completion.IsOK()) {
            RCLCPP_ERROR(rclcpp::get_logger("DisparityWorker"),
                         "Retinify execution failed during synchronization");
            continue;
        }
        if (!status.IsOK()) {
            RCLCPP_ERROR(rclcpp::get_logger("DisparityWorker"), "Retinify Execute failed: %d",
                         static_cast<int>(status.Code()));
            continue;
        }
        const auto executed = std::chrono::steady_clock::now();
        size_t cloud_points = 0;
        processed_frames_++;
        metrics_.record(processing_start, frame->received_at);

        // Retrieve disparity if needed for pointcloud confidence gating OR for image publishing
        float * disp_ptr = h_pinned_disp_ ? h_pinned_disp_ : cpu_disp_buf_.data();
        bool disp_retrieved = false;
        if (pub_img_now || (pub_cloud_now && cfg_.publish_confidence)) {
            auto disp_status = pipeline_.RetrieveDisparity(disp_ptr, W * sizeof(float));
            disp_retrieved = disp_status.IsOK();
        }

        // 1. Lightweight Disparity Image Visualizer (Colormap Jet)
        if (pub_img_now && disp_retrieved) {
            publishDisparity(frame->stamp, disp_ptr, W, H);
        }

        // 2. Heavy Dense PointCloud2 (only computed when someone is subscribed and throttled)
        if (pub_cloud_now && h_pinned_xyz_) {
            const auto points = publishPointCloud(frame->stamp, disp_ptr, disp_retrieved, W, H);
            if (!points) continue;
            cloud_points = *points;
        }
        if (trace) {
            const auto finish = std::chrono::steady_clock::now();
            const auto ms = [](auto a, auto b) {
                return std::chrono::duration<double, std::milli>(b - a).count();
            };
            trace << frame->frame_id << ',' << frame->stamp.nanoseconds() << ','
                  << ms(frame->received_at, processing_start) << ',' << ms(processing_start, prepared) << ','
                  << ms(prepared, executed) << ',' << ms(executed, finish) << ','
                  << ms(processing_start, finish) << ',' << cloud_points << '\n';
        }
        metrics_.record(processing_start, frame->received_at);
    }
}

} // namespace passive_stereo_capture
