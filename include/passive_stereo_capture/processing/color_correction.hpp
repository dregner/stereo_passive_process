#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <opencv2/core.hpp>

namespace passive_stereo_capture {
// Gainij maps input channel j to output channel i; channels are RGB.
inline cv::Matx33f colorCorrectionMatrix(const std::vector<double> & gains) {
    if (gains.size() != 9)
        throw std::invalid_argument("Color correction requires nine row-major RGB gains");
    cv::Matx33f matrix;
    for (int i = 0; i < 9; ++i) {
        if (!std::isfinite(gains[i]) || std::abs(gains[i]) > 1e6)
            throw std::invalid_argument("Invalid color correction gain");
        matrix.val[i] = static_cast<float>(gains[i]);
    }
    return matrix;
}
inline void correctRgb(cv::Mat & rgb, const cv::Matx33f & matrix, bool output_srgb = false) {
    // Float intermediate preserves negative cross-channel contributions before
    // final rounding/clipping to the output's 8-bit [0,255] range.
    cv::Mat corrected;
    rgb.convertTo(corrected, CV_32F);
    cv::transform(corrected, corrected, matrix);
    if (output_srgb) {
        for (int y = 0; y < corrected.rows; ++y) {
            auto *row = corrected.ptr<float>(y);
            for (int x = 0; x < corrected.cols * 3; ++x) {
                const float value = std::max(0.f, std::min(1.f, row[x] / 255.f));
                row[x] = 255.f * (value <= .0031308f ? 12.92f * value :
                    1.055f * std::pow(value, 1.f / 2.4f) - .055f);
            }
        }
    }
    corrected.convertTo(rgb, CV_8U);
}
}
