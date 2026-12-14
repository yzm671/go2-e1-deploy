#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace go2check {
using Clock = std::chrono::steady_clock;
constexpr auto timeout = std::chrono::milliseconds(100);

// Joint ranges are from the pinned Go2 MJCF, in SDK order. They are a
// simulation envelope, not calibrated physical stops.
inline bool in_range(int i, float q) {
    if (!std::isfinite(q) || i < 0 || i >= 12) return false;
    if (i % 3 == 0) return q >= -1.0472f && q <= 1.0472f;
    if (i % 3 == 2) return q >= -2.7227f && q <= -0.83776f;
    if (i < 6) return q >= -1.5708f && q <= 3.4907f;
    return q >= -0.5236f && q <= 4.5379f;
}

struct Progress {
    bool seen = false;
    uint32_t last = 0;
    Clock::time_point stamp{};

    bool advance(uint32_t tick, Clock::time_point now) {
        const uint32_t delta = tick - last;
        if (seen && delta >= 0x80000000u) return false;
        const bool late = seen && expired(now);
        if (!seen || delta != 0) {
            last = tick;
            stamp = now;
            seen = true;
        }
        return !late;
    }
    bool expired(Clock::time_point now) const {
        return !seen || now - stamp > timeout;
    }
};

template<class State>
bool finite_state(const State& s) {
    double norm2 = 0;
    for (float q : s.imu_state().quaternion()) norm2 += double(q) * q;
    if (!(norm2 > .98*.98 && norm2 < 1.02*1.02)) return false;
    for (float v : s.imu_state().gyroscope()) if (!std::isfinite(v)) return false;
    for (int i = 0; i < 12; ++i) {
        const auto& m = s.motor_state()[i];
        if (!std::isfinite(m.q()) || !std::isfinite(m.dq())) return false;
    }
    return true;
}
} // namespace go2check
