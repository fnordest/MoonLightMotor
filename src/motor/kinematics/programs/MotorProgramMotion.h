#pragma once

#include "motor/kinematics/CoordinatedMotionPlanner.h"

namespace mm {

inline bool motorProgramTimedProfile(const CoordinatedMotionPlanner::Axis& axis, int32_t durationMs,
                                    CoordinatedMotionPlanner::Profile& profile) {
    if (!axis.steps || !axis.minSpeed || axis.maxSpeed < axis.minSpeed || !axis.startSpeed ||
        !axis.acceleration || !axis.deceleration || !axis.brakeAcceleration || durationMs < 250 || durationMs > 10000)
        return false;
    const double seconds = durationMs / 1000.0;
    // Half cosine in time: peak v = pi*d/(2*T), peak |a| = 2*v²/d.
    // Lengthen the actual swing when configured acceleration or speed is insufficient.
    constexpr double pi = 3.14159265358979323846;
    const double limit = std::min(axis.acceleration, axis.deceleration);
    const double feasible = std::sqrt(limit * axis.steps / 2.0);
    const double v = std::clamp(std::min(pi * axis.steps / (2.0 * seconds), feasible),
                                double(axis.minSpeed), double(axis.maxSpeed));
    const uint32_t speed = static_cast<uint32_t>(std::floor(v));
    const uint32_t a = static_cast<uint32_t>(std::clamp(std::ceil(2.0 * speed * speed / axis.steps), 1.0, limit));
    profile = {speed, std::min(axis.startSpeed, axis.minSpeed), a, a, axis.brakeAcceleration};
    return true;
}

} // namespace mm
