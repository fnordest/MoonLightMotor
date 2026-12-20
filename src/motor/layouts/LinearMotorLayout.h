#pragma once

#include "MotorLayoutBase.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace mm {

/// Describes linear travel, soft limits and millimetres per motor revolution.
/// The driver uses this geometry to convert between steps and physical units.
class LinearMotorLayout : public MotorLayoutBase {
public:
    const char* tags() const override {
        return "↔️";
    }

    void defineControls() override {
        MotorLayoutBase::defineControls();

        controls_.addControl("travelDistanceMm", travelDistanceMm_, 1, 10000);
        controls_.setNumberField(controls_.count() - 1);

        controls_.addControl("softLimitMm", softLimitMm_, 1, 5000);
        controls_.setNumberField(controls_.count() - 1);

        controls_.addControl("mmPerTurn", mmPerTurn_, 1, 1000);
        controls_.setNumberField(controls_.count() - 1);

        controls_.addPin("minEndSwitchPin", minEndSwitchPin_);

        controls_.addPin("maxEndSwitchPin", maxEndSwitchPin_);

        controls_.addSelect("endSwitchPolarity", endSwitchPolarity_, polarityOptions_, 2);
        controls_.addSelect("endSwitchPull", endSwitchPull_, motorSwitchPullOptions, 4);

        controls_.addReadOnly("position", positionText_);

        controls_.addReadOnly("positionStatus", positionStatusText_);

        controls_.addReadOnly("minEndSwitch", minEndSwitchText_);

        controls_.addReadOnly("maxEndSwitch", maxEndSwitchText_);
    }

    void prepare() override {
        valid_ = geometryValid();
    }

    bool affectsPrepare(const char* name) const override {
        if (!name)
            return false;

        return
            std::strcmp(name, "travelDistanceMm") == 0 ||
            std::strcmp(name, "softLimitMm") == 0 ||
            std::strcmp(name, "mmPerTurn") == 0 ||
            std::strcmp(name, "minEndSwitchPin") == 0 ||
            std::strcmp(name, "maxEndSwitchPin") == 0 ||
            std::strcmp(name, "endSwitchPolarity") == 0 ||
            std::strcmp(name, "endSwitchPull") == 0 ||
            MotorLayoutBase::affectsPrepare(name);
    }

    bool valid() const override {
        return valid_ && geometryValid();
    }

    double unitsPerTurn() const override { return mmPerTurn_; }
    double minPosition() const override { return minPositionMm(); }
    double maxPosition() const override { return maxPositionMm(); }
    bool allowsReference(double position) const override {
        return std::isfinite(position) && std::abs(position) <= travelDistanceMm_ / 2.0;
    }

    MotorSwitchConfig switchConfig() const override {
        return {minEndSwitchPin_, maxEndSwitchPin_, -1, endSwitchPolarity_ != 0, endSwitchPull_};
    }
    double defaultHomePosition(int8_t direction) const override { return direction * travelDistanceMm_ / 2.0; }
    double defaultHomeSearch() const override { return travelDistanceMm_; }
    void publishSwitches(const MotorSwitchState& state) override {
        const char* lo = motorSwitchText(minEndSwitchPin_, state.valid, state.minimum);
        const char* hi = motorSwitchText(maxEndSwitchPin_, state.valid, state.maximum);
        if (std::strcmp(minEndSwitchText_, lo) == 0 && std::strcmp(maxEndSwitchText_, hi) == 0) return;
        std::snprintf(minEndSwitchText_, sizeof(minEndSwitchText_), "%s", lo);
        std::snprintf(maxEndSwitchText_, sizeof(maxEndSwitchText_), "%s", hi);
        notifyValuesChanged();
    }

    uint16_t travelDistanceMm() const {
        return travelDistanceMm_;
    }

    uint16_t softLimitMm() const {
        return softLimitMm_;
    }

    uint16_t mmPerTurn() const {
        return mmPerTurn_;
    }

    double minPositionMm() const {
        return -static_cast<double>(softLimitMm());
    }

    double maxPositionMm() const {
        return static_cast<double>(softLimitMm());
    }

    bool allowsTarget(double targetMm) const {
        return valid() &&
            positionValid() &&
            std::isfinite(targetMm) &&
            targetMm >= minPositionMm() &&
            targetMm <= maxPositionMm();
    }

    double remainingTravelMm(int8_t direction) const {
        if (!valid() || !positionValid())
            return 0.0;

        if (direction == 1) {
            return std::max(0.0, maxPositionMm() - positionMm());
        }

        if (direction == -1) {
            return std::max(0.0, positionMm() - minPositionMm());
        }

        return 0.0;
    }

    void tick20ms() MM_NONBLOCKING override {
        MotorLayoutBase::tick20ms();

        char position[sizeof(positionText_)] = "--";

        if (positionState() != PositionState::Unknown)
        {
            std::snprintf(position, sizeof(position), "%.3f", positionMm());
        }

        const char* positionStatus =
            positionStateText();

        if (std::strcmp(positionText_, position) == 0 && std::strcmp(positionStatusText_, positionStatus) == 0)
        {
            return;
        }

        std::snprintf(positionText_, sizeof(positionText_), "%s", position);

        std::snprintf(positionStatusText_, sizeof(positionStatusText_), "%s", positionStatus);

        notifyValuesChanged();
    }

private:

    bool geometryValid() const {
        return travelDistanceMm_ > 0 && softLimitMm_ > 0 &&
            static_cast<uint32_t>(softLimitMm_) * 2 <= travelDistanceMm_ && mmPerTurn_ > 0;
    }

    int16_t travelDistanceMm_ = 100;
    int16_t softLimitMm_ = 50;
    int16_t mmPerTurn_ = 8;
    bool valid_ = true;

    int8_t minEndSwitchPin_ = -1;
    int8_t maxEndSwitchPin_ = -1;

    uint8_t endSwitchPolarity_ = 0, endSwitchPull_ = 0;

    inline static const char* const polarityOptions_[] = {
        "Active low",
        "Active high"
    };

    char positionText_[24] = "--";

    char positionStatusText_[24] = "Unknown";

    char minEndSwitchText_[24] = "Not configured";
    char maxEndSwitchText_[24] = "Not configured";

};

} // namespace mm
