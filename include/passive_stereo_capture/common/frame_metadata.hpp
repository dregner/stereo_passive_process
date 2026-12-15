#pragma once
#include <map>
#include <string>
#include <sstream>
#include <iomanip>

namespace passive_stereo_capture {
// Values are strings to preserve uint64 timestamps/IDs in JSON readers.
// Node reads use value, unavailable, unreadable, or error:<SDK diagnostic>.
using FrameMetadata = std::map<std::string, std::string>;
inline std::string metadataJson(const FrameMetadata & metadata) {
    auto quote = [](const std::string & value) {
        std::ostringstream out;
        out << '"';
        for (unsigned char c : value) {
            if (c == '"' || c == '\\') out << '\\' << c;
            else if (c == '\n') out << "\\n";
            else if (c == '\r') out << "\\r";
            else if (c == '\t') out << "\\t";
            else if (c == '\b') out << "\\b";
            else if (c == '\f') out << "\\f";
            else if (c < 32) out << "\\u" << std::hex << std::setw(4)
                                  << std::setfill('0') << static_cast<unsigned>(c);
            else out << c;
        }
        out << '"';
        return out.str();
    };
    std::ostringstream out;
    out << '{';
    bool first = true;
    for (const auto & [key, value] : metadata) {
        if (!first) out << ',';
        first = false;
        out << quote(key) << ':' << quote(value);
    }
    return out.str() + '}';
}
}
