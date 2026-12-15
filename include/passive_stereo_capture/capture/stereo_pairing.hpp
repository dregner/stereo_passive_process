#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <utility>

namespace passive_stereo_capture {
inline double pairingToleranceMs(double fps, double requested_ms, bool hardware_trigger) {
    if (!std::isfinite(fps) || fps <= 0 || !std::isfinite(requested_ms) || requested_ms < 0)
        throw std::invalid_argument("Invalid frame rate or stereo pairing tolerance");
    const double period_ms = 1000.0 / fps;
    const double requested = requested_ms > 0 ? requested_ms : period_ms * 0.75;
    // Free-running cameras can have any phase. Below half a period, entire
    // phase ranges have no possible match. Leave a small allowance for arrival jitter.
    return hardware_trigger ? requested : std::max(requested, period_ms * 0.55);
}

// Arrival matching is approximate, not exposure synchronization. Hardware frame-ID
// priority is retained. Call with both queues locked; buffers are only moved.
template<class Frame>
bool popStereoPair(std::deque<Frame> & left, std::deque<Frame> & right,
                   bool hardware_trigger, int64_t tolerance_ns,
                   Frame & matched_left, Frame & matched_right, uint64_t & dropped) {
    while (!left.empty() && !right.empty()) {
        const auto & l = left.front();
        const auto & r = right.front();
        const auto dt_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            l.received_at - r.received_at).count();
        if ((hardware_trigger && l.frame_id == r.frame_id) || std::abs(dt_ns) <= tolerance_ns) {
            matched_left = std::move(left.front()); left.pop_front();
            matched_right = std::move(right.front()); right.pop_front();
            return true;
        }
        if (dt_ns > tolerance_ns) right.pop_front();
        else left.pop_front();
        ++dropped;
    }
    return false;
}
}
