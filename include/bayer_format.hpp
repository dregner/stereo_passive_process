#pragma once
#include <cstddef>
#include <stdexcept>
#include <string>

namespace passive_stereo_capture {
struct BayerFormat {
    std::string name;
    unsigned bits;
    unsigned group_pixels, group_bytes;
    std::string extension, encoding;
    size_t rowBytes(size_t width) const {
        if (!width || width % group_pixels)
            throw std::invalid_argument("Width must align to packing group for " + name);
        return width / group_pixels * group_bytes;
    }
};
inline BayerFormat bayerFormat(const std::string & name) {
    if (name == "BayerRG8") return {name,8,1,1,".png","bayer_rggb8"};
    if (name == "BayerRG10p") return {name,10,4,5,".bayer10p","bayer_rggb10p"};
    if (name == "BayerRG12p") return {name,12,2,3,".bayer12p","bayer_rggb12p"};
    if (name == "BayerRG10Packed") return {name,10,2,3,".bayer10packed","bayer_rggb10packed"};
    if (name == "BayerRG12Packed") return {name,12,2,3,".bayer12packed","bayer_rggb12packed"};
    throw std::invalid_argument("Unsupported Bayer format: " + name);
}
inline bool isGigETransport(const std::string & type) { return type == "GigEVision"; }
}
