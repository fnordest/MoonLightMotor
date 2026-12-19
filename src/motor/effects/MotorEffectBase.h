#pragma once

#include <cstring>
#include <cstdio>

#include "core/module/MoonModule.h"
#include "motor/layers/MotorEffectsLayer.h"

namespace mm {

/// Tracks an effect-owned motion ID through the single-axis layer. Completion
/// and loss of ownership are reported separately from the enabled setting.
class MotorEffectBase : public MoonModule {
public:

    ModuleRole role() const MM_NONBLOCKING override {
        return ModuleRole::MotorEffects;
    }

    MotorLayer* motorLayer() const {
        auto* p = parent();

        if (!p || p->role() != ModuleRole::MotorLayer)
            return nullptr;

        return static_cast<MotorLayer*>(p);
    }

    void tick20ms() MM_NONBLOCKING override {
        MoonModule::tick20ms();

        updateMotion();
    }

protected:

    MotionId motionId_ = InvalidMotionId;

    char statusText_[48] = "Idle";

    bool trackingMotion() const {
        return motionId_ != InvalidMotionId;
    }

    void trackMotion(const MotionResult& result) {
        motionId_ = result.started
            ? result.motionId
            : InvalidMotionId;
    }

    void setMotionStatus(const char* text, Severity severity = Severity::Status)
    {
        const bool changed =
            std::strcmp(statusText_, text) != 0 ||
            MoonModule::severity() != severity ||
            !MoonModule::status();

        if (!changed)
            return;

        std::snprintf(statusText_, sizeof(statusText_), "%s", text);

        MoonModule::setStatus(statusText_, severity);

        notifyValuesChanged();
    }

    void updateMotion() {
        if (!trackingMotion())
            return;

        auto* layer = motorLayer();

        MotionCompletionMm completion{};

        if (layer && layer->getMotionCompletion(motionId_, completion))
        {
            motionId_ = InvalidMotionId;

            reportCompletion(completion);

            onMotionFinished(completion);

            return;
        }

        if (!layer || !layer->isMotionActive(motionId_))
        {
            motionId_ = InvalidMotionId;

            setMotionStatus("Motion no longer available", Severity::Error);

            onMotionLost();
        }
    }

    void reportCompletion(const MotionCompletionMm& completion)
    {
        switch (completion.reason) {
            case MotionCompletion::Completed:

                switch (completion.warning) {
                    case MotionWarning::PositiveEnd:

                        setMotionStatus("Positive end reached", Severity::Warning);

                        break;

                    case MotionWarning::NegativeEnd:

                        setMotionStatus("Negative end reached", Severity::Warning);

                        break;

                    default:

                        setMotionStatus("Completed");

                        break;
                }

                break;

            case MotionCompletion::Stopped:

                setMotionStatus("Stopped");

                break;

            case MotionCompletion::Aborted:

                setMotionStatus("Motion aborted", Severity::Error);

                break;

            case MotionCompletion::Fault:

                setMotionStatus("Motor fault", Severity::Error);

                break;

            default:

                setMotionStatus("Unknown completion", Severity::Error);

                break;
        }
    }

    bool requestStop() {
        auto* layer = motorLayer();

        if (!layer || !layer->stopMotion()) {
            setMotionStatus("Motor stop failed", Severity::Error);

            return false;
        }

        setMotionStatus("Stop requested");

        return true;
    }

    virtual void onMotionFinished(const MotionCompletionMm&)
    {
    }

    virtual void onMotionLost() {
    }
};

} // namespace mm
