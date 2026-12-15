#include "passive_stereo_capture/processing/camera_color_profile.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <stdexcept>

namespace passive_stereo_capture {
CameraColorProfile loadCameraColorProfile(const std::string &path) {
    try {
        const auto root = YAML::LoadFile(path);
        if (root["schema_version"].as<int>() != 1)
            throw std::runtime_error("unsupported schema_version");
        CameraColorProfile p;
        p.path = path;
        p.serial = root["camera"]["serial"].as<std::string>();
        p.side = root["camera"]["side"].as<std::string>();
        if (p.serial.empty() || (p.side != "left" && p.side != "right"))
            throw std::runtime_error("camera serial/side missing or invalid");
        const auto nodes = root["spinnaker_nodes"];
        if (nodes["ColorTransformationSelector"].as<std::string>() != "RGBtoRGB" ||
            nodes["RgbTransformLightSource"].as<std::string>() != "Custom" ||
            !nodes["ColorTransformationEnable"].as<bool>() ||
            nodes["BalanceWhiteAuto"].as<std::string>() != "Off")
            throw std::runtime_error("expected custom RGBtoRGB transform and manual white balance");
        for (const char *name : {"GammaEnable", "LUTEnable", "SaturationEnable", "SharpeningEnable"})
            if (nodes[name].as<bool>())
                throw std::runtime_error(std::string("nonlinear processing is unsupported: ") + name);
        const auto values = nodes["ColorTransformationValue"];
        const auto matrix = root["color_matrix"];
        const auto wb = root["white_balance_gains"];
        if (!matrix.IsSequence() || matrix.size() != 3 || !wb.IsSequence() || wb.size() != 3)
            throw std::runtime_error("expected 3x3 color_matrix and three white_balance_gains");
        for (int i = 0; i < 3; ++i) {
            if (!matrix[i].IsSequence() || matrix[i].size() != 3)
                throw std::runtime_error("expected 3x3 color_matrix");
            for (int j = 0; j < 3; ++j) {
                const auto key = "Gain" + std::to_string(i) + std::to_string(j);
                const double gain = values[key].as<double>();
                const double duplicate = matrix[i][j].as<double>();
                if (!std::isfinite(gain) || std::abs(gain) > 1e6 ||
                    !std::isfinite(duplicate) || std::abs(gain - duplicate) > 1e-9)
                    throw std::runtime_error("invalid or inconsistent " + key);
                p.matrix[3*i+j] = gain;
            }
            if (values["Offset" + std::to_string(i)].as<double>() != 0.0)
                throw std::runtime_error("nonzero CCM offsets are unsupported");
            p.white_balance[i] = wb[i].as<double>();
            if (!std::isfinite(p.white_balance[i]) || p.white_balance[i] <= 0 || p.white_balance[i] > 1e6)
                throw std::runtime_error("invalid white balance gain");
        }
        if (!std::isfinite(nodes["BalanceRatioRed"].as<double>()) ||
            !std::isfinite(nodes["BalanceRatioBlue"].as<double>()) || p.white_balance[1] != 1.0 ||
            std::abs(p.white_balance[0] - nodes["BalanceRatioRed"].as<double>()) > 1e-9 ||
            std::abs(p.white_balance[2] - nodes["BalanceRatioBlue"].as<double>()) > 1e-9)
            throw std::runtime_error("inconsistent white balance gains");
        return p;
    } catch (const std::exception &e) {
        throw std::runtime_error("Color profile " + path + ": " + e.what());
    }
}
}
