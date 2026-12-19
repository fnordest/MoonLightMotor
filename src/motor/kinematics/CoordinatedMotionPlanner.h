#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace mm {

/// Calculate proportional step-space profiles on a normalized path of length one.
/// No hardware ownership or runtime state; integer rounding and backend timing remain axis-local.
class CoordinatedMotionPlanner {
public:
    struct Axis {
        uint32_t steps, minSpeed, maxSpeed, startSpeed, acceleration, deceleration, brakeAcceleration;
    };
    struct Profile {
        uint32_t speed, startSpeed, acceleration, deceleration, brakeAcceleration;
    };

    /// Requested path speed is an upper bound, in complete paths per second.
    static bool speeds(const Axis* axes, uint8_t count, double requested, uint32_t* out) {
        if (!axes || !out || !count || !std::isfinite(requested) || requested <= 0) return false;
        double lo = 0, hi = requested;
        for (uint8_t i = 0; i < count; ++i) {
            const auto& a = axes[i];
            if (!a.steps || !a.minSpeed || a.maxSpeed < a.minSpeed) return false;
            lo = std::max(lo, double(a.minSpeed) / a.steps);
            hi = std::min(hi, double(a.maxSpeed) / a.steps);
        }
        if (hi < lo) return false;
        for (uint8_t i = 0; i < count; ++i) {
            const auto& a = axes[i];
            out[i] = quantize(hi, a.steps, a.maxSpeed);
            if (out[i] < a.minSpeed) return false;
        }
        return true;
    }

    static bool plan(const Axis* axes, uint8_t count, double requested, Profile* out) {
        if (!axes || !out || !count || !std::isfinite(requested) || requested <= 0) return false;
        double v = requested, s = requested, a = INFINITY, d = INFINITY, b = INFINITY, lo = 0;
        for (uint8_t i = 0; i < count; ++i) {
            const auto& x = axes[i];
            if (!x.steps || !x.minSpeed || x.maxSpeed < x.minSpeed || !x.startSpeed ||
                !x.acceleration || !x.deceleration || !x.brakeAcceleration) return false;
            const double n = x.steps;
            lo = std::max(lo, x.minSpeed / n);
            v = std::min(v, x.maxSpeed / n);
            s = std::min(s, x.startSpeed / n);
            a = std::min(a, x.acceleration / n);
            d = std::min(d, x.deceleration / n);
            b = std::min(b, x.brakeAcceleration / n);
        }
        s = std::min({s, v, std::sqrt(2 * d)});
        if (v < lo || s < lo) return false;
        for (uint8_t i = 0; i < count; ++i) {
            const auto& x = axes[i];
            auto& p = out[i];
            p = {quantize(v, x.steps, x.maxSpeed), quantize(s, x.steps, x.startSpeed),
                 quantize(a, x.steps, x.acceleration), quantize(d, x.steps, x.deceleration),
                 quantize(b, x.steps, x.brakeAcceleration)};
            if (p.speed < x.minSpeed || p.startSpeed < x.minSpeed || !p.acceleration || !p.deceleration ||
                !p.brakeAcceleration || double(p.startSpeed) * p.startSpeed > 2.0 * p.deceleration * x.steps) return false;
        }
        return true;
    }

private:
    static uint32_t quantize(double rate, uint32_t steps, uint32_t limit) {
        // Round to the nearest representable step-space value, never above the axis limit.
        return static_cast<uint32_t>(std::min(double(limit), std::round(rate * steps)));
    }
};

} // namespace mm
