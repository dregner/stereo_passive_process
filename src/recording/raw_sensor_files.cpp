#include "passive_stereo_capture/recording/raw_sensor_files.hpp"
#include "passive_stereo_capture/processing/bayer_format.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <opencv2/imgcodecs.hpp>

namespace passive_stereo_capture
{
namespace
{
namespace fs = std::filesystem;
using Field = sensor_msgs::msg::PointField;

constexpr bool host_big_endian = std::endian::native == std::endian::big;

fs::path stampedPath(const fs::path & directory, const builtin_interfaces::msg::Time & stamp,
    const char * extension)
{
    std::ostringstream name;
    name.imbue(std::locale::classic());
    name << stamp.sec << '.' << std::setfill('0') << std::setw(9) << stamp.nanosec;
    const auto stem = name.str();
    auto path = directory / (stem + extension);
    for (unsigned int suffix = 1; fs::exists(path); ++suffix)
        path = directory / (stem + "_" + std::to_string(suffix) + extension);
    return path;
}

fs::path temporaryPath(const fs::path & path)
{
    return path.parent_path() / (path.stem().string() + ".partial" + path.extension().string());
}

void writePng(const fs::path & path, const cv::Mat & bayer)
{
    if (!cv::imwrite(path.string(), bayer, {cv::IMWRITE_PNG_COMPRESSION, 1}))
        throw std::runtime_error("Could not write PNG: " + path.string());
}

template<class T>
void writeValue(std::ostream & output, const uint8_t * data, bool swap_bytes)
{
    std::array<uint8_t, sizeof(T)> bytes;
    std::copy_n(data, bytes.size(), bytes.begin());
    if (swap_bytes)
        std::reverse(bytes.begin(), bytes.end());
    output << +std::bit_cast<T>(bytes);
}

struct FieldWriter
{
    std::size_t size;
    void (*write)(std::ostream &, const uint8_t *, bool);
};

FieldWriter fieldWriter(const Field & field)
{
    switch (field.datatype) {
        case Field::INT8: return {sizeof(int8_t), writeValue<int8_t>};
        case Field::UINT8: return {sizeof(uint8_t), writeValue<uint8_t>};
        case Field::INT16: return {sizeof(int16_t), writeValue<int16_t>};
        case Field::UINT16: return {sizeof(uint16_t), writeValue<uint16_t>};
        case Field::INT32: return {sizeof(int32_t), writeValue<int32_t>};
        case Field::UINT32: return {sizeof(uint32_t), writeValue<uint32_t>};
        case Field::FLOAT32: return {sizeof(float), writeValue<float>};
        case Field::FLOAT64: return {sizeof(double), writeValue<double>};
        default: throw std::invalid_argument("Unsupported sonar field datatype: " + field.name);
    }
}
}  // namespace

void writeStereoPair(const fs::path & directory, const StereoFrame & frame)
{
    if (frame.left_raw.empty() || frame.right_raw.empty() ||
        frame.left_raw.type() != CV_8UC1 || frame.right_raw.type() != CV_8UC1)
        throw std::invalid_argument("Expected raw Bayer byte rows");

    const auto formatOf = [](const FrameMetadata & metadata) {
        const auto found = metadata.find("pixel_format");
        return bayerFormat(found == metadata.end() ? "BayerRG8" : found->second);
    };
    const auto format = formatOf(frame.left_metadata);
    if (formatOf(frame.right_metadata).name != format.name)
        throw std::invalid_argument("Stereo raw formats must match");
    if (format.bits > 8) {
        for (const auto & side : {std::make_pair(&frame.left_raw,&frame.left_metadata),
                                 std::make_pair(&frame.right_raw,&frame.right_metadata)}) {
            if (format.rowBytes(std::stoull(side.second->at("width"))) != static_cast<size_t>(side.first->cols) ||
                std::stoull(side.second->at("height")) != static_cast<size_t>(side.first->rows))
                throw std::invalid_argument("Packed Bayer geometry mismatch");
        }
    }
    const bool packed = format.bits > 8;
    const auto left = stampedPath(directory / "left", frame.stamp, format.extension.c_str());
    const auto right = directory / "right" / left.filename();
    const auto left_temp = temporaryPath(left);
    const auto right_temp = temporaryPath(right);
    auto left_json = left; left_json.replace_extension(".json");
    auto right_json = right; right_json.replace_extension(".json");
    const auto left_json_temp = temporaryPath(left_json);
    const auto right_json_temp = temporaryPath(right_json);
    auto writeMetadata = [packed,format](const fs::path & path, FrameMetadata metadata, const cv::Mat & image) {
        metadata["saved_encoding"] = packed ? "PFNC_" + format.name + "_binary" : "PNG_mono8_BayerRG8";
        metadata["saved_processing"] = "none";
        metadata["saved_stride_bytes"] = std::to_string(image.cols);
        metadata["saved_size_bytes"] = std::to_string(image.total());
        std::ofstream output;
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(path);
        output << metadataJson(metadata) << '\n';
        output.close();
    };
    auto writeImage = [packed](const fs::path & path, const cv::Mat & image) {
        if (!packed) { writePng(path, image); return; }
        std::ofstream output;
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(path, std::ios::binary);
        // Preserve original packed pixel bytes, removing only transport row padding.
        for (int row = 0; row < image.rows; ++row)
            output.write(reinterpret_cast<const char *>(image.ptr(row)), image.cols);
        output.close();
    };
    bool left_committed = false;
    bool right_committed = false;
    bool left_json_committed = false;
    try {
        writeImage(left_temp, frame.left_raw);
        writeImage(right_temp, frame.right_raw);
        writeMetadata(left_json_temp, frame.left_metadata, frame.left_raw);
        writeMetadata(right_json_temp, frame.right_metadata, frame.right_raw);
        fs::rename(left_temp, left);
        left_committed = true;
        fs::rename(right_temp, right);
        right_committed = true;
        fs::rename(left_json_temp, left_json);
        left_json_committed = true;
        fs::rename(right_json_temp, right_json);
    } catch (...) {
        std::error_code ignored;
        fs::remove(left_temp, ignored);
        fs::remove(right_temp, ignored);
        fs::remove(left_json_temp, ignored);
        fs::remove(right_json_temp, ignored);
        if (left_committed) fs::remove(left, ignored);
        if (right_committed) fs::remove(right, ignored);
        if (left_json_committed) fs::remove(left_json, ignored);
        throw;
    }
}

void writeSonarCloud(const fs::path & directory, const sensor_msgs::msg::PointCloud2 & cloud)
{
    if ((cloud.width != 0 && cloud.height != 0 && cloud.fields.empty()) ||
        uint64_t{cloud.width} * cloud.point_step > cloud.row_step ||
        uint64_t{cloud.row_step} * cloud.height > cloud.data.size())
        throw std::invalid_argument("Invalid sonar dimensions, strides or data size");

    std::vector<FieldWriter> writers;
    writers.reserve(cloud.fields.size());
    for (const auto & field : cloud.fields) {
        const auto writer = fieldWriter(field);
        if (field.count == 0 || uint64_t{field.offset} + uint64_t{field.count} * writer.size > cloud.point_step)
            throw std::invalid_argument("Invalid sonar field layout: " + field.name);
        writers.push_back(writer);
    }

    const auto path = stampedPath(directory, cloud.header.stamp, ".txt");
    const auto temporary = temporaryPath(path);
    try {
        std::ofstream output;
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.imbue(std::locale::classic());
        output.open(temporary);
        output << std::setprecision(std::numeric_limits<double>::max_digits10)
               << "# width=" << cloud.width << " height=" << cloud.height
               << " frame_id=" << cloud.header.frame_id << '\n' << '#';
        for (const auto & field : cloud.fields) {
            for (uint32_t element = 0; element < field.count; ++element) {
                output << ' ' << field.name;
                if (field.count > 1)
                    output << '[' << element << ']';
            }
        }
        output << '\n';

        const bool swap_bytes = cloud.is_bigendian != host_big_endian;
        for (uint32_t row = 0; row < cloud.height; ++row) {
            for (uint32_t col = 0; col < cloud.width; ++col) {
                const auto * point = cloud.data.data() +
                    std::size_t{row} * cloud.row_step + std::size_t{col} * cloud.point_step;
                for (std::size_t i = 0; i < writers.size(); ++i) {
                    const auto & field = cloud.fields[i];
                    const auto & writer = writers[i];
                    for (uint32_t element = 0; element < field.count; ++element) {
                        if (i != 0 || element != 0)
                            output << ' ';
                        writer.write(output, point + field.offset + element * writer.size, swap_bytes);
                    }
                }
                output << '\n';
            }
        }
        output.close();
        fs::rename(temporary, path);
    } catch (...) {
        std::error_code ignored;
        fs::remove(temporary, ignored);
        throw;
    }
}

}  // namespace passive_stereo_capture
