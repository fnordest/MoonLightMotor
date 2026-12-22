#pragma once

#include "motor/kinematics/programs/MotorProgramBase.h"
#include "motor/kinematics/layouts/WatchtowerLayout.h"
#include "motor/moonlive/MoonLiveMotorSwing.h"
#include "core/module/Scheduler.h"
#include <cstdio>

namespace mm {

/// Scripted pendulum for rotary hands or a bounded virtual linear master axis.
class GravityProgram : public MotorProgramBase {
public:
    const char* tags() const override { return "⚖️"; }
    void defineControls() override {
        MotorProgramBase::defineControls();
        controls_.addFilePath("gravityScript", gravityScript_.buffer(), gravityScript_.bufferSize(), moonlive::kGravityPick);
        controls_.addControl("gravityDamping", gravityDamping_, 10, 90);
        if (linearHost()) {
            controls_.addControl("gravityCenterMm", gravityCenterMm_, -5000, 5000);
            controls_.setNumberField(controls_.count() - 1);
            controls_.addControl("gravityHalfMs", gravityHalfMs_, 250, 10000);
            controls_.setNumberField(controls_.count() - 1);
            controls_.addReadOnly("gravityMasterSwing", gravitySwingText_[0], sizeof(gravitySwingText_[0]));
        } else {
            controls_.addControl("gravityCenterDeg", gravityCenterDeg_, 0, 359);
            controls_.setNumberField(controls_.count() - 1);
            controls_.addReadOnly("gravityHourSwing", gravitySwingText_[0], sizeof(gravitySwingText_[0]));
            controls_.addReadOnly("gravityMinuteSwing", gravitySwingText_[1], sizeof(gravitySwingText_[1]));
            controls_.addControl("gravityHourMs", gravityHourMs_, 250, 10000);
            controls_.setNumberField(controls_.count() - 1);
            controls_.addControl("gravityMinuteMs", gravityMinuteMs_, 250, 10000);
            controls_.setNumberField(controls_.count() - 1);
        }
    }

    bool affectsPrepare(const char* name) const override { return name && !std::strcmp(name, "gravityScript"); }
    PrepareScope prepareScope() const override { return PrepareScope::Self; }
    void tick20ms() MM_NONBLOCKING override {
        if (gravityReload_ && !active_) if (auto* scheduler = Scheduler::instance()) scheduler->requestPrepareSelf(this);
    }
    void onControlChanged(const char* name) override {
        MotorProgramBase::onControlChanged(name);
        if (affectsPrepare(name)) gravityReload_ = true;
    }

    void onFileChanged(const char* path) override {
        if (!path || !*path || !*gravityScript_.name() || !moonlive::touchesScripts(path)) return;
        const char* slash = std::strrchr(path, '/');
        const bool folder = (std::strlen(path) <= std::strlen(moonlive::kScriptDir) &&
                             moonlive::pathTouchesFolder(path, moonlive::kScriptDir)) ||
                            (std::strlen(path) <= std::strlen(moonlive::kFactoryScriptDir) &&
                             moonlive::pathTouchesFolder(path, moonlive::kFactoryScriptDir));
        if (!folder && std::strcmp(slash ? slash + 1 : path, gravityScript_.name()) != 0) return;
        gravityScript_.fileChanged(path);
        gravityReload_ = true;
    }

    void prepare() override {
        if (std::strcmp(gravityPreparedName_, gravityScript_.name()) != 0) gravityReload_ = true;
        if (active_) return; // the host must stop tracked motion before replacing code
        gravityReload_ = false;
        std::snprintf(gravityPreparedName_, sizeof(gravityPreparedName_), "%s", gravityScript_.name());
        if (!*gravityScript_.name()) {
            gravityScript_.engine().free();
            gravityScript_.invalidate();
            gravityScript_.releaseReporting(*this);
            clearStatus();
            return;
        }
        gravityScript_.sync(moonlive::motorSwingSysVars(), *this, moonlive::motorSwingBuiltins());
        if (gravityScript_.ok() && !moonlive::motorSwingReady(gravityScript_.engine()))
            setStatus("Gravity script needs int nextAngle() and int swingMs()", Severity::Error);
    }

    bool canStart() const override { return !gravityReload_ && moonlive::motorSwingReady(gravityScript_.engine()); }
    const char* unavailableMessage() const override { return "Select a valid gravity script first"; }
    bool interrupted() const override { return gravityReload_; }

    bool begin(const MotorProgramContext& context) override {
        if (!canStart() || context.count != (context.linear ? 1 : WatchtowerLayout::Count)) return false;
        linear_ = context.linear;
        gravitySettled_[1] = linear_;
        if (linear_ && (gravityCenterMm_ < context.axes[0].minimum || gravityCenterMm_ > context.axes[0].maximum)) return false;
        for (uint8_t i = 0; i < (linear_ ? 1 : 2); ++i) {
            if (!context.axes[i].idle) return false;
            gravityCenter_[i] = linear_ ? double(gravityCenterMm_) : WatchtowerLayout::nearestPosition(context.axes[i].position, gravityCenterDeg_);
            gravitySwings_[i] = 0;
            gravitySettled_[i] = false;
            std::snprintf(gravitySwingText_[i], sizeof(gravitySwingText_[i]), "--");
        }
        active_ = true;
        notifyValuesChanged();
        return true;
    }

    ProgramStep nextMove(uint8_t i, const MotorProgramContext& context, MotorProgramMove& move) override {
        if (i >= context.count) return ProgramStep::Fault;
        if (i >= 2 || gravitySettled_[i]) return ProgramStep::Settled;
        if (!context.axes[i].idle) return ProgramStep::Wait;
        const double current = context.axes[i].position;
        const double offset = current - gravityCenter_[i];
        const double stepsPerDegree = context.axes[i].stepsPerUnit;
        const double limit = linear_ ? 10000.0 : 180.0;
        if (!std::isfinite(offset) || !std::isfinite(stepsPerDegree) || stepsPerDegree <= 0.0 ||
            std::abs(offset) > limit + 0.5 / stepsPerDegree) return ProgramStep::Fault;
        if (std::abs(offset) * stepsPerDegree <= 0.5 + 1e-8) {
            gravitySettled_[i] = true;
            std::snprintf(gravitySwingText_[i], sizeof(gravitySwingText_[i]), "Settled");
            notifyValuesChanged();
            return ProgramStep::Settled;
        }
        if (gravitySwings_[i] >= 64) return ProgramStep::Fault;
        const int32_t displacement = static_cast<int32_t>(std::lround(std::clamp(offset, -limit, limit) * 100.0));
        int32_t next = 0, duration = 0;
        if (!moonlive::motorSwing(gravityScript_.engine(), i, displacement, gravityDamping_,
                                 linear_ ? gravityHalfMs_ : gravityHourMs_, linear_ ? gravityHalfMs_ : gravityMinuteMs_, gravitySwings_[i], next, duration, linear_)) return ProgramStep::Fault;
        double target = gravityCenter_[i] + next / 100.0;
        if (linear_) target = std::clamp(target, context.axes[i].minimum, context.axes[i].maximum);
        const double roundedOffset = offset + std::round((target - current) * stepsPerDegree) / stepsPerDegree;
        if (next != 0 && (std::abs(roundedOffset) >= std::abs(offset) - 1e-8 ||
            std::abs(target - current) * stepsPerDegree < 0.5)) {
            target = gravityCenter_[i];
            duration = linear_ ? std::max<int32_t>(250, gravityHalfMs_ / 2) :
                moonlive::motorSwingHalfPeriod(displacement, i == 0 ? gravityHourMs_ : gravityMinuteMs_, true);
        }
        startOffset_[i] = offset;
        move = {target, 0.0, static_cast<uint32_t>(duration), true};
        return ProgramStep::Move;
    }

    void moved(uint8_t i, double target, const MotorProgramMove& move) override {
        if (i >= 2) return;
        std::snprintf(gravitySwingText_[i], sizeof(gravitySwingText_[i]), "%u%%: %+.2f -> %+.2f %s, %.2fs",
                      unsigned(gravityDamping_), startOffset_[i], target - gravityCenter_[i], linear_ ? "mm" : "deg", move.durationMs / 1000.0);
        ++gravitySwings_[i];
        notifyValuesChanged();
    }
    const char* programStatus() const override { return gravitySettled_[0] && gravitySettled_[1] ? "Gravity: settled" : "Gravity: swinging"; }
    const char* faultMessage() const override { return "Gravity script or movement rejected"; }

    void end() override {
        active_ = false;
        if (gravityReload_) if (auto* scheduler = Scheduler::instance()) scheduler->requestPrepareSelf(this);
    }

    void release() override {
        active_ = false;
        gravityScript_.engine().free();
        gravityScript_.invalidate();
        gravityScript_.releaseReporting(*this);
        gravityReload_ = false;
        gravityPreparedName_[0] = '\0';
        MotorProgramBase::release();
    }

private:
    moonlive::MoonLiveScript gravityScript_;
    char gravityPreparedName_[moonlive::kMaxScriptName + 1]{};
    uint16_t gravityCenterDeg_ = 180, gravityHourMs_ = 1800, gravityMinuteMs_ = 2400;
    int16_t gravityCenterMm_ = 0;
    uint16_t gravityHalfMs_ = 1800;
    bool linear_ = false;
    uint8_t gravityDamping_ = 72;
    double gravityCenter_[2]{}, startOffset_[2]{};
    char gravitySwingText_[2][64] = {"--", "--"};
    uint8_t gravitySwings_[2]{};
    bool gravitySettled_[2]{}, gravityReload_ = false, active_ = false;
};

} // namespace mm
