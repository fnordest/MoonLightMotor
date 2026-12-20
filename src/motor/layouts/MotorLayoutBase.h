#pragma once

#include "core/module/MoonModule.h"
#include "platform/platform_clock.h"
#include "motor/util/MotorSwitches.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace mm {

enum class PositionState : uint8_t {
    Unknown,
    Restored,
    Referenced
};

/// Owns a physical axis position and its reference state. A saved position is
/// restored as unconfirmed; only a referenced position is valid for absolute motion.
/// Idle checkpoints persist position without writing on every feedback tick.
class MotorLayoutBase : public MoonModule {
public:

    ModuleRole role() const MM_NONBLOCKING override {
        return ModuleRole::MotorLayout;
    }

    const char* acceptsChildRoles() const override {
        return "motorlayout";
    }

    bool affectsPrepare(const char* name) const override {
        if (!name)
            return false;

        if (std::strcmp(name, "displayName") == 0 || std::strcmp(name, "savedPosition") == 0)
        {
            return false;
        }

        return MoonModule::affectsPrepare(name);
    }

    void defineControls() override {
        controls_.addText("displayName", displayName_, sizeof(displayName_));

        const uint8_t positionControl =
            controls_.count();

        controls_.addText("savedPosition", savedPosition_, sizeof(savedPosition_));

        controls_.setHidden(positionControl, true);

        MoonModule::defineControls();
    }

    void setup() override {
        MoonModule::setup();

        restorePosition();
    }

    const char* displayName() const {
        return displayName_[0]
            ? displayName_
            : name();
    }

    // Physical coordinates are millimetres for linear axes and degrees for rotary axes.
    virtual bool valid() const = 0;
    virtual double unitsPerTurn() const = 0;
    virtual double minPosition() const = 0;
    virtual double maxPosition() const = 0;
    virtual bool allowsReference(double position) const = 0;
    virtual bool rotary() const { return false; }
    virtual bool directionInverted() const { return false; }
    virtual bool continuousRotation() const { return false; }
    virtual MotorSwitchConfig switchConfig() const { return {}; }
    virtual void publishSwitches(const MotorSwitchState&) {}
    virtual double defaultHomePosition(int8_t direction) const { return direction < 0 ? minPosition() : maxPosition(); }
    virtual double defaultHomeSearch() const { return maxPosition() - minPosition(); }

    double position() const { return positionMm_; }

    // Legacy coordinate accessor retained for existing linear controllers.
    double positionMm() const {
        return positionMm_;
    }

    PositionState positionState() const {
        return positionState_;
    }

    bool positionValid() const {
        return positionState_ ==
            PositionState::Referenced;
    }

    const char* positionStateText() const {
        switch (positionState_) {
            case PositionState::Unknown:
                return "Unknown";

            case PositionState::Restored:
                return "Restored";

            case PositionState::Referenced:
                return "Referenced";
        }

        return "Unknown";
    }

    void invalidatePosition() {
        positionState_ =
            PositionState::Unknown;

        positionDirty_ = false;

        if (!savedPosition_[0])
            return;

        savedPosition_[0] = '\0';

        markDirty();

    }

    bool referencePosition(double position) {
        if (!std::isfinite(position))
            return false;

        positionMm_ = position;

        positionState_ =
            PositionState::Referenced;

        positionDirty_ = true;

        checkpointPosition(true);

        return true;
    }

    bool applyPositionDelta(double deltaMm) {
        if (deltaMm == 0.0)
            return true;

        const double position =
            positionMm_ + deltaMm;

        if (!std::isfinite(position)) {
            invalidatePosition();

            return false;
        }

        if (positionState_ == PositionState::Restored)
        {
            invalidatePosition();
        }

        positionMm_ = position;

        positionDirty_ = positionValid();

        return true;
    }

    /// Limit automatic checkpoints on continuous rotary axes. Explicit references
    /// and idle release still publish immediately; restored positions remain unconfirmed.
    void checkpointPosition(bool force = false) {
        if (!positionDirty_ || !positionValid())
            return;

        const uint32_t now = platform::millis();
        constexpr uint32_t rotaryCheckpointMs = 300000;
        if (!force && rotary() && continuousRotation() &&
            uint32_t(now - lastCheckpointMs_) < rotaryCheckpointMs) return;

        char snapshot[sizeof(savedPosition_)]{};

        const int length = std::snprintf(snapshot, sizeof(snapshot), "%.17g", positionMm_);

        if (length <= 0 || static_cast<size_t>(length) >= sizeof(snapshot))
        {
            return;
        }

        positionDirty_ = false;
        lastCheckpointMs_ = now;

        if (std::strcmp(savedPosition_, snapshot) == 0)
        {
            return;
        }

        std::snprintf(savedPosition_, sizeof(savedPosition_), "%s", snapshot);

        markDirty();

    }

private:

    void restorePosition() {
        positionMm_ = 0.0;

        positionState_ =
            PositionState::Unknown;

        if (!savedPosition_[0])
            return;

        char* end = nullptr;

        errno = 0;

        const double position =
            std::strtod(savedPosition_, &end);

        if (errno == ERANGE || end == savedPosition_ || *end != '\0' || !std::isfinite(position))
        {
            return;
        }

        positionMm_ = position;

        positionState_ =
            PositionState::Restored;
    }

    double positionMm_ = 0.0;

    PositionState positionState_ =
        PositionState::Unknown;

    char displayName_[48]{};

    char savedPosition_[32]{};

    bool positionDirty_ = false;
    uint32_t lastCheckpointMs_ = 0;
};

} // namespace mm
