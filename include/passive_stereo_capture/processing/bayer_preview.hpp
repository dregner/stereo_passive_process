#pragma once
#include "passive_stereo_capture/processing/bayer_format.hpp"
#include "passive_stereo_capture/common/frame_metadata.hpp"
#include <Spinnaker.h>
#include <opencv2/imgproc.hpp>

namespace passive_stereo_capture {
inline Spinnaker::PixelFormatEnums sdkBayerFormat(const std::string & name) {
    if (name == "BayerRG8") return Spinnaker::PixelFormat_BayerRG8;
    if (name == "BayerRG10p") return Spinnaker::PixelFormat_BayerRG10p;
    if (name == "BayerRG12p") return Spinnaker::PixelFormat_BayerRG12p;
    if (name == "BayerRG10Packed") return Spinnaker::PixelFormat_BayerRG10Packed;
    if (name == "BayerRG12Packed") return Spinnaker::PixelFormat_BayerRG12Packed;
    throw std::invalid_argument("Unsupported SDK Bayer format: " + name);
}
// Worker-only conversion. Input is immutable packed bytes; SDK intermediate
// remains alive through demosaicing. Returned BGR pixels belong to OpenCV.
inline cv::Mat bayerPreview(const cv::Mat & bytes, const FrameMetadata & metadata,
                            Spinnaker::ImageProcessor & processor) {
    const auto format = bayerFormat(metadata.at("pixel_format"));
    const auto width = std::stoul(metadata.at("width"));
    const auto height = std::stoul(metadata.at("height"));
    if (bytes.type() != CV_8UC1 || bytes.rows != static_cast<int>(height) ||
        bytes.cols != static_cast<int>(format.rowBytes(width)))
        throw std::invalid_argument("Bayer preview geometry mismatch");
    cv::Mat bgr;
    if (format.bits == 8) {
        cv::cvtColor(bytes, bgr, cv::COLOR_BayerRGGB2BGR);
    } else {
        // Acquisition storage is contiguous. Only copy if an external caller
        // supplies padded rows; Image::Create does not take a stride argument.
        const cv::Mat tight = bytes.isContinuous() ? bytes : bytes.clone();
        auto source = Spinnaker::Image::Create(width,height,0,0,sdkBayerFormat(format.name),tight.data);
        auto normalized = processor.Convert(source,Spinnaker::PixelFormat_BayerRG8);
        cv::Mat mosaic(height,width,CV_8UC1,normalized->GetData(),normalized->GetStride());
        cv::cvtColor(mosaic,bgr,cv::COLOR_BayerRGGB2BGR);
    }
    return bgr;
}
}
