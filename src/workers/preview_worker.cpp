#include "passive_stereo_capture/workers/preview_worker.hpp"
#include "passive_stereo_capture/processing/gpu_image_processor.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

namespace passive_stereo_capture
{

PreviewWorker::PreviewWorker(
    Publisher pub_left,
    Publisher pub_right,
    const Config & cfg)
: pub_left_(std::move(pub_left)),
  pub_right_(std::move(pub_right)),
  cfg_(cfg)
{}

PreviewWorker::~PreviewWorker() { stop(); }

void PreviewWorker::push(StereoFramePtr frame)
{
    queue_.push(std::move(frame));
}

void PreviewWorker::start()
{
    if (running_.load()) return;
    running_.store(true);
    thread_ = std::thread(&PreviewWorker::run, this);
}

void PreviewWorker::stop()
{
    running_.store(false);
    queue_.shutdown();
    if (thread_.joinable()) thread_.join();
}

void PreviewWorker::encodeAndPublish(
    const cv::Mat & rgb_img,
    Publisher & pub,
    std::vector<uchar> & buf,
    const rclcpp::Time & stamp,
    const std::string & frame_id)
{
    if (rgb_img.empty() || !pub || pub->get_subscription_count() == 0) return;

    cv::Mat resized;
    if (rgb_img.cols != cfg_.preview_width || rgb_img.rows != cfg_.preview_height) {
        cv::resize(rgb_img, resized, cv::Size(cfg_.preview_width, cfg_.preview_height),
                   0, 0, cv::INTER_LINEAR);
    } else {
        resized = rgb_img;
    }

    cv::Mat bgr;
    if (cfg_.clahe_enabled && !gpu_input_) {
        bgr = applyClaheRGB(resized, clahe_);
    } else {
        bgr = resized;
    }

    cv::Mat encoded_bgr;
    cv::cvtColor(bgr,encoded_bgr,cv::COLOR_RGB2BGR);
    cv::imencode(".jpg", encoded_bgr, buf, {cv::IMWRITE_JPEG_QUALITY, cfg_.jpeg_quality});

    sensor_msgs::msg::CompressedImage msg;
    msg.header.stamp    = stamp;
    msg.header.frame_id = frame_id;
    msg.format          = "jpeg";
    msg.data            = buf;
    pub->publish(msg);
}

void PreviewWorker::run()
{
    cudaStream_t download_stream = nullptr;
    while (running_.load()) {
        StereoFramePtr frame;
        if (!queue_.pop(frame)) continue;

        bool has_left_sub  = (pub_left_ && pub_left_->get_subscription_count() > 0);
        bool has_right_sub = (pub_right_ && pub_right_->get_subscription_count() > 0);

        // If no one is listening to preview, skip heavy resize and JPEG compression completely!
        if (!has_left_sub && !has_right_sub) {
            continue;
        }

        if (cfg_.max_fps > 0.0 && !limiter_.ready(frame->stamp.seconds(), cfg_.max_fps)) continue;

        try {
            gpu_input_ = static_cast<bool>(frame->gpu);
            cv::Mat left=frame->left_rgb,right=frame->right_rgb;
            if (gpu_input_) {
                if (!download_stream) {
                    const auto error=cudaStreamCreateWithFlags(&download_stream,cudaStreamNonBlocking);
                    if(error!=cudaSuccess)throw std::runtime_error(cudaGetErrorString(error));
                }
                if(has_left_sub && frame->gpu->preview_left)
                    downloadGpuImage(*frame->gpu->preview_left,frame->gpu->ready,left,download_stream);
                if(has_right_sub && frame->gpu->preview_right)
                    downloadGpuImage(*frame->gpu->preview_right,frame->gpu->ready,right,download_stream);
            }
            if(has_left_sub)encodeAndPublish(left,pub_left_,buf_left_,frame->stamp,"Passive/left_camera_link");
            if(has_right_sub)encodeAndPublish(right,pub_right_,buf_right_,frame->stamp,"Passive/right_camera_link");
        } catch(const std::exception &e) {
            RCLCPP_ERROR(rclcpp::get_logger("PreviewWorker"),"GPU preview download/encoding failed: %s",e.what());
        }

    }
    if(download_stream){cudaStreamSynchronize(download_stream);cudaStreamDestroy(download_stream);}
}

}  // namespace passive_stereo_capture
