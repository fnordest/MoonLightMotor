#pragma once

#include "motor/effects/MotorEffectBase.h"

namespace mm {

/// Requests a finite relative movement through the single-axis motor layer.
class JogEffect : public MotorEffectBase {
public:

    const char* tags() const override {
        return "↔️";
    }

    void defineControls() override {
        controls_.addControl("distanceMm", distanceMm_, 1, 255);

        controls_.addControl("speedMmPerSec", speedMmPerSec_, 1, 255);

        controls_.addButton("forward");
        controls_.setLive(controls_.count() - 1);

        controls_.addButton("reverse");
        controls_.setLive(controls_.count() - 1);

        controls_.addButton("stop");
        controls_.setLive(controls_.count() - 1);

        controls_.addReadOnly("status", statusText_, sizeof(statusText_));
    }

    void onControlChanged(const char* name) override {
        if (name) {
            if (std::strcmp(name, "forward") == 0) {
                jog(1);

            } else if (std::strcmp(name, "reverse") == 0)
            {
                jog(-1);

            } else if (std::strcmp(name, "stop") == 0)
            {
                requestStop();
            }
        }

        MotorEffectBase::onControlChanged(name);
    }

private:

    uint16_t distanceMm_ = 10;

    uint16_t speedMmPerSec_ = 5;

    void jog(int8_t dir) {
        updateMotion();

        auto* layer = motorLayer();

        if (!effectivelyEnabled() || !layer) {
            setMotionStatus("Motor layer not available", Severity::Error);

            return;
        }

        if (trackingMotion()) {
            setMotionStatus("Jog already active", Severity::Warning);

            return;
        }

        const double distance =
            static_cast<double>(dir) *
            distanceMm_;

        const auto result = layer->moveRelativeMm(distance, speedMmPerSec_);

        if (!result) {
            setMotionStatus("Jog command failed", Severity::Error);

            return;
        }

        if (!result.started) {
            if (result.warning != MotionWarning::None) {
                setMotionStatus(result.warningText(), Severity::Warning);

            } else {
                setMotionStatus("No movement required");
            }

            return;
        }

        trackMotion(result);

        switch (result.warning) {
            case MotionWarning::PositiveEnd:

                setMotionStatus("Jog limited to positive end", Severity::Warning);

                break;

            case MotionWarning::NegativeEnd:

                setMotionStatus("Jog limited to negative end", Severity::Warning);

                break;

            default:

                setMotionStatus(dir > 0 ? "Jogging forward" : "Jogging reverse");

                break;
        }
    }
};

} // namespace mm
