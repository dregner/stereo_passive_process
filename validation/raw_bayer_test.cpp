#include "raw_sensor_files.hpp"
#include "raw_snapshot.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unistd.h>

int main() {
    namespace fs = std::filesystem;
    const auto directory = fs::temp_directory_path() / ("raw_bayer_test_" + std::to_string(getpid()));
    try {
        fs::create_directories(directory / "left");
        fs::create_directories(directory / "right");
        // Non-contiguous SDK-like view: padding must not become image pixels.
        cv::Mat padded(6, 12, CV_8UC1, cv::Scalar(255));
        cv::Mat view = padded(cv::Rect(0, 0, 8, 6));
        for (int y=0; y<view.rows; ++y)
            for (int x=0; x<view.cols; ++x) view.at<uint8_t>(y,x)=y*10+x;
        passive_stereo_capture::StereoFrame frame;
        frame.left_raw = view;
        frame.right_raw = view;
        frame.stamp = rclcpp::Time(1234567890);
        frame.left_metadata = {{"serial", "test\"\\\n"}, {"frame_id", "18446744073709551615"}};
        frame.right_metadata = {{"serial", "right"}};
        passive_stereo_capture::writeStereoPair(directory, frame);
        for (const char * side : {"left", "right"}) {
            int pngs = 0, jsons = 0;
            for (const auto & file : fs::directory_iterator(directory / side)) {
                if (file.path().extension() == ".png") {
                    const auto image = cv::imread(file.path().string(), cv::IMREAD_UNCHANGED);
                    if (image.type() != CV_8UC1 || image.size() != view.size() || cv::norm(image,view,cv::NORM_INF) != 0)
                        throw std::runtime_error("Bayer pixels changed in recording");
                    ++pngs;
                } else if (file.path().extension() == ".json") {
                    cv::FileStorage metadata(file.path().string(), cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
                    std::string serial; metadata["serial"] >> serial;
                    if (serial != (std::string(side)=="left" ? "test\"\\\n" : "right"))
                        throw std::runtime_error("JSON escaping/metadata mismatch");
                    if (std::string(side)=="left") {
                        std::string id; metadata["frame_id"] >> id;
                        if (id != "18446744073709551615") throw std::runtime_error("64-bit ID lost");
                    }
                    ++jsons;
                } else throw std::runtime_error("Partial file left behind");
            }
            if (pngs != 1 || jsons != 1) throw std::runtime_error("Missing image/sidecar");
        }
        // The legacy snapshot must retain its previous debayered pixels.
        passive_stereo_capture::RawSnapshotWriter legacy(directory);
        legacy.save(view, view, frame.left_metadata, frame.right_metadata);
        const auto legacy_png = cv::imread((legacy.directory() / "left/L000.png").string(), cv::IMREAD_UNCHANGED);
        cv::Mat expected;
        cv::cvtColor(view, expected, cv::COLOR_BayerRGGB2BGR);
        if (legacy_png.type() != CV_8UC3 || cv::norm(legacy_png, expected, cv::NORM_INF) != 0 ||
            !fs::exists(legacy.directory() / "left/L000.json"))
            throw std::runtime_error("Legacy snapshot behavior changed or metadata missing");
        // Packed 12p must be written byte-for-byte, including all low/high bits,
        // without copying padding. Pairs: (0,4095), (0xabc,0x123).
        const std::vector<uint8_t> packed_bytes{0x00,0xf0,0xff,0xbc,0x3a,0x12};
        cv::Mat packed_padding(2, 10, CV_8UC1, cv::Scalar(0xee));
        auto packed_view = packed_padding(cv::Rect(0,0,6,2));
        for (int row=0; row<2; ++row)
            std::copy(packed_bytes.begin(), packed_bytes.end(), packed_view.ptr<uint8_t>(row));
        const auto packed_dir = directory / "packed";
        fs::create_directories(packed_dir / "left");
        fs::create_directories(packed_dir / "right");
        frame.left_raw = frame.right_raw = packed_view;
        frame.left_metadata = frame.right_metadata = {{"pixel_format", "BayerRG12p"},
            {"width", "4"}, {"height", "2"}, {"valid_bits", "12"}};
        passive_stereo_capture::writeStereoPair(packed_dir, frame);
        for (const char * side : {"left", "right"}) {
            const auto raw_path = packed_dir / side / "1.234567890.bayer12p";
            std::ifstream input(raw_path, std::ios::binary);
            const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(input)), {});
            std::vector<uint8_t> expected_bytes = packed_bytes;
            expected_bytes.insert(expected_bytes.end(), packed_bytes.begin(), packed_bytes.end());
            if (bytes != expected_bytes) throw std::runtime_error("Packed 12-bit samples changed or padding leaked");
            cv::FileStorage metadata((packed_dir / side / "1.234567890.json").string(), cv::FileStorage::READ);
            std::string value; metadata["saved_encoding"] >> value;
            if (value != "PFNC_BayerRG12p_binary") throw std::runtime_error("Incorrect packed encoding");
            metadata["saved_stride_bytes"] >> value;
            if (value != "6") throw std::runtime_error("Incorrect saved packed stride");
        }
        frame.right_metadata["width"] = "6";
        bool rejected = false;
        try { passive_stereo_capture::writeStereoPair(packed_dir, frame); }
        catch (const std::invalid_argument &) { rejected = true; }
        if (!rejected) throw std::runtime_error("Invalid packed geometry accepted");
        // Rejected input must not create partial files.
        frame.right_raw = cv::Mat();
        try { passive_stereo_capture::writeStereoPair(directory, frame); return 2; }
        catch (const std::invalid_argument &) {}
        fs::remove_all(directory);
        std::cout << "Padded Bayer8/12p roundtrip, legacy snapshot, metadata escaping and uint64 preservation: PASS\n";
        return 0;
    } catch (const std::exception & e) {
        fs::remove_all(directory);
        std::cerr << e.what() << '\n'; return 1;
    }
}
