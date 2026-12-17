#pragma once

#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace passive_stereo_capture
{

inline void denoiseLabShadows(cv::Mat & lab)
{
    cv::Mat filtered;
    cv::bilateralFilter(lab, filtered, 5, 12.0, 1.5);

    // OpenCV encodes L* 0–100 as 0–255. Fade out the filter as texture
    // becomes better exposed so the brighter areas retain their fine detail.
    constexpr float shadow = 80.0f;
    constexpr float midtone = 145.0f;
    for (int y = 0; y < lab.rows; ++y) {
        auto * pixels = lab.ptr<cv::Vec3b>(y);
        const auto * smoothed = filtered.ptr<cv::Vec3b>(y);
        for (int x = 0; x < lab.cols; ++x) {
            auto & pixel = pixels[x];
            const float weight = std::clamp((midtone - pixel[0]) / (midtone - shadow), 0.0f, 1.0f);
            for (int channel = 0; channel < 3; ++channel)
                pixel[channel] = cv::saturate_cast<uchar>(
                    pixel[channel] + weight * (smoothed[x][channel] - pixel[channel]));
        }
    }
}

/// Enhance an RGB8 image in Lab. An empty CLAHE pointer skips equalization.
inline cv::Mat enhanceRgbLab(const cv::Mat & rgb, const cv::Ptr<cv::CLAHE> & clahe, bool denoise_shadows)
{
    cv::Mat lab;
    cv::cvtColor(rgb, lab, cv::COLOR_RGB2Lab);
    if (denoise_shadows)
        denoiseLabShadows(lab);

    if (clahe) {
        std::vector<cv::Mat> channels(3);
        cv::split(lab, channels);
        clahe->apply(channels[0], channels[0]);
        cv::merge(channels, lab);
    }

    cv::Mat out_rgb;
    cv::cvtColor(lab, out_rgb, cv::COLOR_Lab2RGB);
    return out_rgb;
}

inline cv::Mat applyClaheRGB(const cv::Mat & rgb, cv::Ptr<cv::CLAHE> & clahe)
{
    return enhanceRgbLab(rgb, clahe, /*denoise_shadows=*/false);
}

inline cv::Mat applyClaheBGR(const cv::Mat & rgb, cv::Ptr<cv::CLAHE> & clahe)
{
    cv::Mat lab;
    cv::cvtColor(rgb, lab, cv::COLOR_RGB2Lab);

    std::vector<cv::Mat> channels(3);
    cv::split(lab, channels);
    clahe->apply(channels[0], channels[0]);

    cv::Mat merged_lab;
    cv::merge(channels, merged_lab);

    cv::Mat out_bgr;
    cv::cvtColor(merged_lab, out_bgr, cv::COLOR_Lab2BGR);
    return out_bgr;
}

}  // namespace passive_stereo_capture
