// Offline comparison only: no CCM, WB, gamma or changes to the capture pipeline.
#include <Spinnaker.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <functional>

int main(int argc, char ** argv) {
    try {
        cv::Mat bayer;
        const bool synthetic = argc == 1;
        if (synthetic) {
            bayer.create(2048, 2448, CV_8UC1);
            for (int y = 0; y < bayer.rows; ++y)
                for (int x = 0; x < bayer.cols; ++x)
                    bayer.at<unsigned char>(y,x) = y % 2 ? (x % 2 ? 30 : 100) : (x % 2 ? 100 : 220);
        } else {
            bayer = cv::imread(argv[1], cv::IMREAD_UNCHANGED);
        }
        if (bayer.empty() || bayer.type() != CV_8UC1) throw std::runtime_error("Expected single-channel BayerRG8 PNG");
        // This Mat is contiguous; Image::Create borrows its storage until all conversions finish.
        auto image = Spinnaker::Image::Create(bayer.cols, bayer.rows, 0, 0,
            Spinnaker::PixelFormat_BayerRG8, bayer.data);
        Spinnaker::ImageProcessor processor;
        cv::Mat rgb;
        bool correct = true;
        auto measure = [&](const char * name, const std::function<void()> & convert, bool verify) {
            convert(); // warm-up
            const auto start = std::chrono::steady_clock::now();
            for (int i = 0; i < 10; ++i) convert();
            const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-start).count()/10;
            auto mean = cv::mean(rgb(cv::Rect(16,16,rgb.cols-32,rgb.rows-32)));
            std::cout << name << " ms/image=" << ms << " serial_ms/pair=" << 2*ms
                      << " RGB_mean=" << mean << '\n';
            if (synthetic && verify && (std::abs(mean[0]-220)>1 || std::abs(mean[1]-100)>1 || std::abs(mean[2]-30)>1)) correct = false;
            if (argc > 2) {
                std::filesystem::create_directories(argv[2]);
                cv::Mat bgr; cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
                cv::imwrite((std::filesystem::path(argv[2])/(std::string(name)+".png")).string(), bgr);
            }
        };
        measure("legacy_opencv", [&]{cv::cvtColor(bayer,rgb,cv::COLOR_BayerRG2RGB);}, false);
        measure("opencv_bilinear", [&]{cv::cvtColor(bayer,rgb,cv::COLOR_BayerRGGB2RGB);}, true);
        measure("opencv_ea", [&]{cv::demosaicing(bayer,rgb,cv::COLOR_BayerRGGB2RGB_EA);}, true);
        measure("opencv_vng", [&]{cv::demosaicing(bayer,rgb,cv::COLOR_BayerRGGB2RGB_VNG);}, true);
        Spinnaker::ImagePtr converted;
        auto sdk = [&](Spinnaker::ColorProcessingAlgorithm algorithm) {
            processor.SetColorProcessing(algorithm);
            converted = processor.Convert(image, Spinnaker::PixelFormat_RGB8);
            rgb = cv::Mat(converted->GetHeight(), converted->GetWidth(), CV_8UC3,
                          converted->GetData(), converted->GetStride());
        };
        measure("spinnaker_hq_linear", [&]{sdk(Spinnaker::SPINNAKER_COLOR_PROCESSING_ALGORITHM_HQ_LINEAR);}, true);
        measure("spinnaker_directional", [&]{sdk(Spinnaker::SPINNAKER_COLOR_PROCESSING_ALGORITHM_DIRECTIONAL_FILTER);}, true);
        if (synthetic) std::cout << "CFA RGGB/channel-order check: " << (correct ? "PASS" : "FAIL") << '\n';
        return correct ? 0 : 1;
    } catch (const std::exception & e) { std::cerr << e.what() << '\n'; return 1; }
}
