#pragma once

#include "motor/kinematics/layouts/KinematicsLayoutBase.h"
#include <cmath>

namespace mm {

/// Three independent rotary axes measured clockwise from the stationary tower.
/// The dial orientation is added to both hands to preserve the displayed time.
class WatchtowerLayout : public KinematicsLayoutBase {
public:
    enum Axis : uint8_t { Hour = 0, Minute = 1, Dial = 2, Count = 3 };

    uint8_t axisCount() const override { return Count; }
    bool valid() const override { return true; }

    static double normalizeAngle(double angle) {
        const double a = std::fmod(angle, 360.0);
        return a < 0.0 ? a + 360.0 : a;
    }

    /// Nearest equivalent unwrapped position; ties use negative rotation.
    static double nearestPosition(double current, double angle) {
        const double delta = normalizeAngle(normalizeAngle(angle) - normalizeAngle(current) + 180.0) - 180.0;
        return current + delta;
    }

    /// Convert seconds since midnight and dial orientation into absolute angles.
    bool angles(double seconds, double dial, double (&target)[Count]) const {
        if (!std::isfinite(seconds) || !std::isfinite(dial)) return false;
        seconds = std::fmod(seconds, 43200.0);
        dial = normalizeAngle(dial);
        target[Hour] = normalizeAngle(seconds / 120.0 + dial);
        target[Minute] = normalizeAngle(seconds / 10.0 + dial);
        target[Dial] = dial;
        return true;
    }
};

} // namespace mm
