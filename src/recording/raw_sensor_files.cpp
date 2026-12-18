#include "passive_stereo_capture/recording/raw_sensor_files.hpp"
#include "passive_stereo_capture/processing/bayer_format.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace passive_stereo_capture
{
namespace
{
namespace fs = std::filesystem;
using Field = sensor_msgs::msg::PointField;

std::string stampedStem(const builtin_interfaces::msg::Time & stamp)
{
    std::ostringstream name;
    name.imbue(std::locale::classic());
    name << stamp.sec << '.' << std::setfill('0') << std::setw(9) << stamp.nanosec;
    return name.str();
}

fs::path stampedPath(const fs::path & directory, const builtin_interfaces::msg::Time & stamp,
    const char * extension)
{
    const auto stem = stampedStem(stamp);
    auto path = directory / (stem + extension);
    for (unsigned int suffix = 1; fs::exists(path); ++suffix)
        path = directory / (stem + "_" + std::to_string(suffix) + extension);
    return path;
}

fs::path temporaryPath(const fs::path & path)
{
    return path.parent_path() / (path.stem().string() + ".partial" + path.extension().string());
}

void writePng(const fs::path & path, const cv::Mat & image)
{
    if (!cv::imwrite(path.string(), image, {cv::IMWRITE_PNG_COMPRESSION, 1}))
        throw std::runtime_error("Could not write PNG: " + path.string());
}

void writeColorPng(const fs::path & path, const cv::Mat & rgb)
{
    cv::Mat bgr;
    cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
    writePng(path, bgr);
}

struct PlyType
{
    const char * name;
    std::size_t size;
};

PlyType plyType(const Field & field)
{
    switch (field.datatype) {
        case Field::INT8: return {"char", 1};
        case Field::UINT8: return {"uchar", 1};
        case Field::INT16: return {"short", 2};
        case Field::UINT16: return {"ushort", 2};
        case Field::INT32: return {"int", 4};
        case Field::UINT32: return {"uint", 4};
        case Field::FLOAT32: return {"float", 4};
        case Field::FLOAT64: return {"double", 8};
        default: throw std::invalid_argument("Unsupported sonar field datatype: " + field.name);
    }
}
}  // namespace

void writeStereoPair(const fs::path & directory, const StereoFrame & frame, bool save_color)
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
    const bool packed = format.bits > 8;
    const auto validateGeometry = [&](const cv::Mat & raw, const FrameMetadata & metadata,
                                      const cv::Mat & rgb) {
        const auto width = packed ? std::stoull(metadata.at("width")) : raw.cols;
        if (packed && (format.rowBytes(width) != static_cast<size_t>(raw.cols) ||
                       std::stoull(metadata.at("height")) != static_cast<size_t>(raw.rows)))
            throw std::invalid_argument("Packed Bayer geometry mismatch");
        if (save_color && (rgb.type() != CV_8UC3 || rgb.rows != raw.rows ||
                           static_cast<size_t>(rgb.cols) != width))
            throw std::invalid_argument("Expected a native-resolution RGB8 stereo pair");
    };
    validateGeometry(frame.left_raw, frame.left_metadata, frame.left_rgb);
    validateGeometry(frame.right_raw, frame.right_metadata, frame.right_rgb);

    const auto left_dir = directory / "left";
    const auto right_dir = directory / "right";
    const auto stem = stampedStem(frame.stamp);
    std::array<fs::path, 6> paths;
    const size_t count = save_color ? paths.size() : 4;
    for (unsigned int suffix = 0;; ++suffix) {
        const auto name = suffix == 0 ? stem : stem + "_" + std::to_string(suffix);
        paths = {left_dir / (name + format.extension), right_dir / (name + format.extension),
                 left_dir / (name + ".json"), right_dir / (name + ".json"),
                 left_dir / (name + "_color.png"), right_dir / (name + "_color.png")};
        if (std::none_of(paths.begin(), paths.begin() + count, [](const fs::path & path) {
                return fs::exists(fs::symlink_status(path));
            }))
            break;
    }

    std::array<fs::path, 6> temp_paths;
    std::transform(paths.begin(), paths.begin() + count, temp_paths.begin(), temporaryPath);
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
    const auto & [left, right, left_json, right_json, left_color, right_color] = temp_paths;
    size_t committed = 0;
    try {
        writeImage(left, frame.left_raw);
        writeImage(right, frame.right_raw);
        writeMetadata(left_json, frame.left_metadata, frame.left_raw);
        writeMetadata(right_json, frame.right_metadata, frame.right_raw);
        if (save_color) {
            writeColorPng(left_color, frame.left_rgb);
            writeColorPng(right_color, frame.right_rgb);
        }
        for (; committed < count; ++committed)
            fs::rename(temp_paths[committed], paths[committed]);
    } catch (...) {
        std::error_code ignored;
        for (size_t i = committed; i < count; ++i)
            fs::remove(temp_paths[i], ignored);
        for (size_t i = 0; i < committed; ++i)
            fs::remove(paths[i], ignored);
        throw;
    }
}

void writeSonarCloud(const fs::path & directory, const sensor_msgs::msg::PointCloud2 & cloud)
{
    if ((cloud.width != 0 && cloud.height != 0 && cloud.fields.empty()) ||
        uint64_t{cloud.width} * cloud.point_step > cloud.row_step ||
        uint64_t{cloud.row_step} * cloud.height > cloud.data.size())
        throw std::invalid_argument("Invalid sonar dimensions, strides or data size");

    struct PlyProperty {
        std::string name;
        PlyType type;
        std::size_t offset;
    };
    std::vector<PlyProperty> properties;
    std::unordered_set<std::string> names;
    for (const auto & field : cloud.fields) {
        const auto type = plyType(field);
        if (field.count == 0 || uint64_t{field.offset} + uint64_t{field.count} * type.size > cloud.point_step)
            throw std::invalid_argument("Invalid sonar field layout: " + field.name);
        if (field.name.empty() || std::any_of(field.name.begin(), field.name.end(), [](unsigned char c) {
                return c <= ' ' || c >= 127;
            }))
            throw std::invalid_argument("Invalid PLY property name: " + field.name);
        for (uint32_t element = 0; element < field.count; ++element) {
            const auto name = field.count == 1 ? field.name : field.name + "_" + std::to_string(element);
            if (!names.insert(name).second)
                throw std::invalid_argument("Duplicate PLY property name: " + name);
            properties.push_back({name, type, field.offset + element * type.size});
        }
    }

    const auto path = stampedPath(directory, cloud.header.stamp, ".ply");
    const auto temporary = temporaryPath(path);
    try {
        std::ofstream output;
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.imbue(std::locale::classic());
        output.open(temporary, std::ios::binary);
        auto frame_id = cloud.header.frame_id;
        std::replace_if(frame_id.begin(), frame_id.end(), [](unsigned char c) {
            return c < ' ' || c >= 127;
        }, ' ');
        output << "ply\nformat binary_little_endian 1.0\n"
               << "comment frame_id " << frame_id << '\n'
               << "comment width " << cloud.width << " height " << cloud.height << '\n'
               << "element vertex " << uint64_t{cloud.width} * cloud.height << '\n';
        for (const auto & property : properties)
            output << "property " << property.type.name << ' ' << property.name << '\n';
        output << "end_header\n";

        std::array<char, 8> little_endian;
        for (uint32_t row = 0; row < cloud.height; ++row) {
            for (uint32_t col = 0; col < cloud.width; ++col) {
                const auto * point = cloud.data.data() +
                    std::size_t{row} * cloud.row_step + std::size_t{col} * cloud.point_step;
                for (const auto & property : properties) {
                    const auto * bytes = reinterpret_cast<const char *>(point + property.offset);
                    if (cloud.is_bigendian) {
                        std::reverse_copy(bytes, bytes + property.type.size, little_endian.begin());
                        bytes = little_endian.data();
                    }
                    output.write(bytes, property.type.size);
                }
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
