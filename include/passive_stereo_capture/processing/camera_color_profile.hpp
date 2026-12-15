#pragma once

#include <array>
#include <string>

namespace passive_stereo_capture {
// Calibration data only. application_order/persistence/source_metadata in an
// exported YAML are documentation, never executable configuration instructions.
struct CameraColorProfile {
    std::string path, serial, side;
    std::array<double, 9> matrix{}; // RGB, row-major; excludes white balance.
    std::array<double, 3> white_balance{}; // R, G, B.
    std::array<double, 9> effectiveMatrix() const {
        auto result = matrix;
        for (int i = 0; i < 9; ++i) result[i] *= white_balance[i % 3];
        return result;
    }
};
CameraColorProfile loadCameraColorProfile(const std::string &path);
}
