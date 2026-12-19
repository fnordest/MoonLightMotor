#pragma once

#include "MotorLayoutBase.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace mm {

/// Rotary geometry in degrees. Keep the accumulated position unwrapped;
/// the normalized angle is only a display and orientation coordinate.
class RotaryMotorLayout : public MotorLayoutBase {
public:
    const char* tags() const override { return "🔄"; }
    bool rotary() const override { return true; }
    bool continuousRotation() const override { return continuous_; }
    bool valid() const override { return valid_; }
    double unitsPerTurn() const override { return degreesPerTurn_; }
    double minPosition() const override { return minAngle_; }
    double maxPosition() const override { return maxAngle_; }
    bool allowsReference(double p) const override {
        return std::isfinite(p) && (continuous_ || (p >= minAngle_ && p <= maxAngle_));
    }

    static double normalizeAngle(double p) {
        const double a = std::fmod(p, 360.0);
        return a < 0.0 ? a + 360.0 : a;
    }
    double angle() const { return normalizeAngle(position()); }

    void defineControls() override {
        MotorLayoutBase::defineControls();
        controls_.addText("degreesPerTurn", degreesText_, sizeof(degreesText_));
        controls_.addControl("continuousRotation", continuous_);
        controls_.addControl("minAngleDeg", minAngle_, -30000, 30000);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("maxAngleDeg", maxAngle_, -30000, 30000);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addReadOnly("position", positionText_);
        controls_.addReadOnly("angle", angleText_);
        controls_.addReadOnly("positionStatus", statusText_);
    }

    bool affectsPrepare(const char* name) const override {
        return name && (std::strcmp(name, "degreesPerTurn") == 0 ||
            std::strcmp(name, "continuousRotation") == 0 || std::strcmp(name, "minAngleDeg") == 0 ||
            std::strcmp(name, "maxAngleDeg") == 0 || MotorLayoutBase::affectsPrepare(name));
    }

    void prepare() override {
        char* end = nullptr;
        errno = 0;
        const double value = std::strtod(degreesText_, &end);
        valid_ = errno != ERANGE && end != degreesText_ && *end == '\0' &&
            std::isfinite(value) && value > 0.0 && (continuous_ || minAngle_ < maxAngle_);
        if (valid_) degreesPerTurn_ = value;
    }

    void tick20ms() MM_NONBLOCKING override {
        MotorLayoutBase::tick20ms();
        char p[sizeof(positionText_)] = "--", a[sizeof(angleText_)] = "--";
        if (positionState() != PositionState::Unknown) {
            std::snprintf(p, sizeof(p), "%.3f", position());
            std::snprintf(a, sizeof(a), "%.3f", angle());
        }
        const char* status = positionStateText();
        if (std::strcmp(p, positionText_) == 0 && std::strcmp(a, angleText_) == 0 &&
            std::strcmp(status, statusText_) == 0) return;
        std::snprintf(positionText_, sizeof(positionText_), "%s", p);
        std::snprintf(angleText_, sizeof(angleText_), "%s", a);
        std::snprintf(statusText_, sizeof(statusText_), "%s", status);
        notifyValuesChanged();
    }

private:
    char degreesText_[24] = "360";
    double degreesPerTurn_ = 360.0;
    bool continuous_ = true, valid_ = true;
    int16_t minAngle_ = -180, maxAngle_ = 180;
    char positionText_[32] = "--", angleText_[24] = "--", statusText_[24] = "Unknown";
};

} // namespace mm
