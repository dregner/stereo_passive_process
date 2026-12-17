#pragma once
#include "passive_stereo_capture/common/frame_metadata.hpp"
#include <cuda_runtime.h>
#include <opencv2/core.hpp>
#include <memory>

namespace passive_stereo_capture {
// Immutable RGB8 device image. pitch is bytes. Never pass this data to host Execute().
struct DeviceImage {
    unsigned char *data{nullptr};
    size_t pitch{0};
    int width{0}, height{0}, channels{0};
    DeviceImage(int w, int h, int c);
    ~DeviceImage();
    DeviceImage(const DeviceImage &) = delete;
    DeviceImage &operator=(const DeviceImage &) = delete;
};
struct GpuStereoFrame {
    std::shared_ptr<DeviceImage> left, right; // Unrectified RGB8 for Retinify.
    std::shared_ptr<DeviceImage> preview_left, preview_right; // Sized RGB8.
    std::shared_ptr<DeviceImage> slam_left, slam_right; // Native GRAY8 after GPU color correction.
    cudaEvent_t ready{nullptr};
    // Upload sources must outlive the producer event (including dropped queue entries).
    cv::Mat host_left_owner, host_right_owner;
    GpuStereoFrame();
    ~GpuStereoFrame();
    GpuStereoFrame(const GpuStereoFrame &) = delete;
    GpuStereoFrame &operator=(const GpuStereoFrame &) = delete;
};
struct ShadowCameraProfile {
    std::string serial;
    cv::Matx33f linear_rgb{cv::Matx33f::eye()};
    cv::Vec<float,6> chroma{1,0,0,1,0,0};
    float denoise_sigma{.5f};
};
struct GpuProcessingConfig {
    cv::Matx33f ccm_left{cv::Matx33f::eye()}, ccm_right{cv::Matx33f::eye()};
    bool color_correction{false}, clahe{false};
    bool output_srgb{false}; // Encode linear corrected RGB before RGB8/CLAHE.
    bool slam_output_srgb{false};
    bool lab_shadow_preview{false};
    ShadowCameraProfile shadow_cameras[2];
    double clahe_clip{2.0};
    int clahe_tiles{8};
    int depth_width{0}, depth_height{0};
    int preview_width{612}, preview_height{512};
};
// Single producer-thread owner. Native CUDA: no CUDA-enabled OpenCV dependency.
// Input packed Bayer remains unchanged. Kernels unpack/demosaic/CCM before final
// 8-bit quantization. Rectification belongs exclusively to Retinify.
class GpuImageProcessor {
public:
    explicit GpuImageProcessor(const GpuProcessingConfig &config);
    ~GpuImageProcessor();
    std::shared_ptr<GpuStereoFrame> process(const cv::Mat &left, const FrameMetadata &left_meta,
        const cv::Mat &right, const FrameMetadata &right_meta, bool depth, bool preview, bool slam = false);
    GpuImageProcessor(const GpuImageProcessor &) = delete;
    GpuImageProcessor &operator=(const GpuImageProcessor &) = delete;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
// Caller owns stream; host output is complete on return. Downloads only this output.
void downloadGpuImage(const DeviceImage &image, cudaEvent_t ready, cv::Mat &rgb, cudaStream_t stream);
}
