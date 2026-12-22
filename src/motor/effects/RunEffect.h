#pragma once

#include "motor/effects/MotorEffectBase.h"

namespace mm {

/// Runs towards the selected soft limit and supports live cruise-speed changes.
/// Motion completion does not automatically disable the effect.
class RunEffect : public MotorEffectBase {
public:

    const char* tags() const override {
        return "↻";
    }

    void defineControls() override {
        const uint8_t speedControl = controls_.count();

        controls_.addControl("speedMmPerSec", speedMmPerSec_, 1, 255);

        controls_.setLive(speedControl);

        controls_.addSelect("direction", direction_, kDirectionOptions, kDirectionCount);

        controls_.addButton("start");
        controls_.setLive(controls_.count() - 1);

        controls_.addButton("stop");
        controls_.setLive(controls_.count() - 1);

        controls_.addReadOnly("status", statusText_, sizeof(statusText_));
    }

    void onControlChanged(const char* name) override {
        if (name) {
            if (std::strcmp(name, "start") == 0) {
                startRun();

            } else if (std::strcmp(name, "stop") == 0) {
                requestStop();

            } else if (std::strcmp(name, "speedMmPerSec") == 0)
            {
                updateSpeed();
            }
        }

        MotorEffectBase::onControlChanged(name);
    }

    void onEnabled(bool enabled) override {
        if (!enabled && trackingMotion()) {
            auto* layer = motorLayer();

            auto* driver = layer
                ? layer->motorDriver()
                : nullptr;

            if (driver && driver->isMotionActive(motionId_))
            {
                if (driver->stopMotion(motionId_)) {
                    setMotionStatus("Stop requested");

                } else {
                    setMotionStatus("Motor stop failed", Severity::Error);
                }
            }
        }

        MotorEffectBase::onEnabled(enabled);
    }

protected:

private:

    enum Direction : uint8_t {
        kDirectionForward,
        kDirectionReverse,
        kDirectionCount
    };

    static constexpr const char* kDirectionOptions[] = {
        "Forward",
        "Reverse"
    };

    uint8_t direction_ = kDirectionForward;

    uint16_t speedMmPerSec_ = 5;

    int8_t directionSign() const {
        return direction_ == kDirectionForward
            ? 1
            : -1;
    }

    void startRun() {
        updateMotion();

        if (!effectivelyEnabled()) {
            setMotionStatus("Effect disabled", Severity::Warning);

            return;
        }

        if (trackingMotion()) {
            setMotionStatus("Run already active", Severity::Warning);

            return;
        }

        auto* layer = motorLayer();

        if (!layer) {
            setMotionStatus("Motor layer not found", Severity::Error);

            return;
        }

        const auto result = layer->runMm(directionSign(), speedMmPerSec_);

        if (!result) {
            setMotionStatus("Motor run failed", Severity::Error);

            return;
        }

        if (!result.started) {
            if (result.warning != MotionWarning::None) {
                setMotionStatus(result.warningText(), Severity::Warning);

            } else {
                setMotionStatus("No remaining travel");
            }

            return;
        }

        trackMotion(result);

        setMotionStatus(directionSign() > 0 ? "Running to positive end" : "Running to negative end");
    }

    void updateSpeed() {
        if (!effectivelyEnabled() || !trackingMotion())
        {
            return;
        }

        updateMotion();

        if (!trackingMotion())
            return;

        auto* layer = motorLayer();

        if (!layer || !layer->setSpeedMm(speedMmPerSec_, motionId_))
        {
            setMotionStatus("Speed change rejected", Severity::Warning);

            return;
        }

        setMotionStatus("Run speed updated");
    }

};

} // namespace mm
