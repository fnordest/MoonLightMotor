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
    bool valid() const override {
        return valid_ && invertDirection_ == preparedInversion_ &&
            std::strcmp(degreesText_, preparedDegreesText_) == 0 && std::strcmp(gearRatioText_, preparedRatioText_) == 0;
    }
    double unitsPerTurn() const override { return effectiveDegreesPerTurn_; }
    bool directionInverted() const override { return invertDirection_; }
    double minPosition() const override { return minAngle_; }
    double maxPosition() const override { return maxAngle_; }
    bool allowsReference(double p) const override {
        return std::isfinite(p) && (continuous_ || (p >= minAngle_ && p <= maxAngle_));
    }

    MotorSwitchConfig switchConfig() const override {
        return continuous_ ? MotorSwitchConfig{-1, -1, indexPin_, switchPolarity_ != 0, switchPull_} :
            MotorSwitchConfig{minSwitchPin_, maxSwitchPin_, -1, switchPolarity_ != 0, switchPull_};
    }
    double defaultHomePosition(int8_t direction) const override {
        return continuous_ ? 0.0 : MotorLayoutBase::defaultHomePosition(direction);
    }
    double defaultHomeSearch() const override { return continuous_ ? 360.0 : MotorLayoutBase::defaultHomeSearch(); }
    void publishSwitches(const MotorSwitchState& state) override {
        const auto config = switchConfig();
        const char* lo = motorSwitchText(config.minPin, state.valid, state.minimum);
        const char* hi = motorSwitchText(config.maxPin, state.valid, state.maximum);
        const char* ix = motorSwitchText(config.indexPin, state.valid, state.index);
        if (!std::strcmp(minSwitchText_, lo) && !std::strcmp(maxSwitchText_, hi) && !std::strcmp(indexText_, ix)) return;
        std::snprintf(minSwitchText_, sizeof(minSwitchText_), "%s", lo);
        std::snprintf(maxSwitchText_, sizeof(maxSwitchText_), "%s", hi);
        std::snprintf(indexText_, sizeof(indexText_), "%s", ix);
        notifyValuesChanged();
    }

    static double normalizeAngle(double p) {
        const double a = std::fmod(p, 360.0);
        return a < 0.0 ? a + 360.0 : a;
    }
    double angle() const { return normalizeAngle(position()); }

    void defineControls() override {
        MotorLayoutBase::defineControls();
        controls_.addText("degreesPerTurn", degreesText_, sizeof(degreesText_));
        controls_.addText("gearRatio", gearRatioText_, sizeof(gearRatioText_));
        controls_.addControl("invertDirection", invertDirection_);
        controls_.addReadOnly("effectiveDegreesPerTurn", effectiveText_);
        controls_.addControl("continuousRotation", continuous_);
        controls_.addControl("minAngleDeg", minAngle_, -30000, 30000);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("maxAngleDeg", maxAngle_, -30000, 30000);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addPin("minEndSwitchPin", minSwitchPin_);
        controls_.addPin("maxEndSwitchPin", maxSwitchPin_);
        controls_.addPin("indexSwitchPin", indexPin_);
        controls_.addSelect("endSwitchPolarity", switchPolarity_, polarityOptions_, 2);
        controls_.addSelect("endSwitchPull", switchPull_, motorSwitchPullOptions, 4);
        controls_.addReadOnly("minEndSwitch", minSwitchText_);
        controls_.addReadOnly("maxEndSwitch", maxSwitchText_);
        controls_.addReadOnly("indexSwitch", indexText_);
        controls_.addReadOnly("position", positionText_);
        controls_.addReadOnly("angle", angleText_);
        controls_.addReadOnly("positionStatus", statusText_);
    }

    bool affectsPrepare(const char* name) const override {
        return name && (std::strcmp(name, "degreesPerTurn") == 0 ||
            std::strcmp(name, "gearRatio") == 0 || std::strcmp(name, "invertDirection") == 0 ||
            std::strcmp(name, "continuousRotation") == 0 || std::strcmp(name, "minAngleDeg") == 0 ||
            std::strcmp(name, "maxAngleDeg") == 0 || std::strcmp(name, "minEndSwitchPin") == 0 ||
            std::strcmp(name, "maxEndSwitchPin") == 0 || std::strcmp(name, "indexSwitchPin") == 0 ||
            std::strcmp(name, "endSwitchPolarity") == 0 || std::strcmp(name, "endSwitchPull") == 0 || MotorLayoutBase::affectsPrepare(name));
    }

    void prepare() override {
        double degrees = 0.0, ratio = 0.0;
        const bool parsed = parsePositive(degreesText_, degrees) && parsePositive(gearRatioText_, ratio);
        const double effective = parsed ? degrees / ratio : 0.0;
        const bool nextValid = std::isfinite(effective) && effective > 0.0 && (continuous_ || minAngle_ < maxAngle_);

        // A changed calibration or polarity cannot preserve the old physical reference.
        // The first valid prepare after boot leaves a saved position in Restored state.
        if (!nextValid || (prepared_ && (!valid_ || effective != effectiveDegreesPerTurn_ || invertDirection_ != preparedInversion_)))
            invalidatePosition();

        prepared_ = true;
        valid_ = nextValid;
        preparedInversion_ = invertDirection_;
        std::snprintf(preparedDegreesText_, sizeof(preparedDegreesText_), "%s", degreesText_);
        std::snprintf(preparedRatioText_, sizeof(preparedRatioText_), "%s", gearRatioText_);
        if (valid_) {
            effectiveDegreesPerTurn_ = effective;
            std::snprintf(effectiveText_, sizeof(effectiveText_), "%.9g", effectiveDegreesPerTurn_);
        } else {
            std::snprintf(effectiveText_, sizeof(effectiveText_), "--");
        }
        notifyValuesChanged();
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
    static bool parsePositive(const char* text, double& value) {
        char* end = nullptr;
        errno = 0;
        value = std::strtod(text, &end);
        return errno != ERANGE && end != text && *end == '\0' && std::isfinite(value) && value > 0.0;
    }

    int8_t minSwitchPin_ = -1, maxSwitchPin_ = -1, indexPin_ = -1;
    uint8_t switchPolarity_ = 0, switchPull_ = 0;
    inline static const char* const polarityOptions_[] = {"Active low", "Active high"};
    char minSwitchText_[24] = "Not configured", maxSwitchText_[24] = "Not configured", indexText_[24] = "Not configured";
    char degreesText_[24] = "360", gearRatioText_[24] = "1";
    char preparedDegreesText_[24]{}, preparedRatioText_[24]{}, effectiveText_[24] = "--";
    double effectiveDegreesPerTurn_ = 360.0;
    bool invertDirection_ = false, preparedInversion_ = false, prepared_ = false;
    bool continuous_ = true, valid_ = false;
    int16_t minAngle_ = -180, maxAngle_ = 180;
    char positionText_[32] = "--", angleText_[24] = "--", statusText_[24] = "Unknown";
};

} // namespace mm
