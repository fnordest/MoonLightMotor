#pragma once

#include "motor/kinematics/programs/MotorProgramBase.h"
#include "motor/moonlive/MoonLiveMotorProgram.h"
#include "core/module/Scheduler.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace mm {

/// Generic script-driven finite movements. The host owns execution and faults.
class ScriptProgram : public MotorProgramBase {
public:
    const char* tags() const override { return "📜"; }
    void defineControls() override {
        MotorProgramBase::defineControls();
        controls_.addFilePath("motionScript", script_.buffer(), script_.bufferSize(), moonlive::kMotorProgramPick);
        if (linearHost()) controls_.addControl("scriptMaxMm", maxMm_, 1, 10000);
        else controls_.addControl("scriptMaxDegrees", maxDegrees_, 1, 3600);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("scriptPauseMs", pauseMs_, 0, 5000);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("scriptDurationSec", durationSec_, 0, 3600);
        controls_.setNumberField(controls_.count() - 1);
        if (linearHost()) controls_.addReadOnly("scriptMasterMove", moveText_[0], sizeof(moveText_[0]));
        else {
            controls_.addReadOnly("scriptHourMove", moveText_[0], sizeof(moveText_[0]));
            controls_.addReadOnly("scriptMinuteMove", moveText_[1], sizeof(moveText_[1]));
            controls_.addReadOnly("scriptDialMove", moveText_[2], sizeof(moveText_[2]));
        }
    }

    bool affectsPrepare(const char* name) const override { return name && !std::strcmp(name, "motionScript"); }
    PrepareScope prepareScope() const override { return PrepareScope::Self; }
    void tick20ms() MM_NONBLOCKING override {
        if (reload_ && !active_) if (auto* scheduler = Scheduler::instance()) scheduler->requestPrepareSelf(this);
    }
    void onControlChanged(const char* name) override {
        MotorProgramBase::onControlChanged(name);
        if (affectsPrepare(name)) reload_ = true;
    }

    void onFileChanged(const char* path) override {
        if (!path || !*path || !*script_.name() || !moonlive::touchesScripts(path)) return;
        const char* slash = std::strrchr(path, '/');
        const bool folder = (std::strlen(path) <= std::strlen(moonlive::kScriptDir) &&
                             moonlive::pathTouchesFolder(path, moonlive::kScriptDir)) ||
                            (std::strlen(path) <= std::strlen(moonlive::kFactoryScriptDir) &&
                             moonlive::pathTouchesFolder(path, moonlive::kFactoryScriptDir));
        if (!folder && std::strcmp(slash ? slash + 1 : path, script_.name()) != 0) return;
        script_.fileChanged(path);
        reload_ = true;
    }

    void prepare() override {
        if (std::strcmp(preparedName_, script_.name()) != 0) reload_ = true;
        if (active_) return; // the host must stop tracked motion before replacing code
        reload_ = false;
        std::snprintf(preparedName_, sizeof(preparedName_), "%s", script_.name());
        if (!*script_.name()) {
            script_.engine().free();
            script_.invalidate();
            script_.releaseReporting(*this);
            clearStatus();
            return;
        }
        script_.sync(moonlive::motorProgramSysVars(), *this, moonlive::motorProgramBuiltins());
        if (script_.ok() && !moonlive::motorProgramReady(script_.engine()))
            setStatus("Script needs int nextDelta(), moveSpeed(), moveMs()", Severity::Error);
    }

    bool canStart() const override { return !reload_ && moonlive::motorProgramReady(script_.engine()); }
    const char* unavailableMessage() const override { return "Select a valid motion script first"; }
    bool interrupted() const override { return reload_; }

    bool begin(const MotorProgramContext& context) override {
        if (!canStart() || !context.count || context.count > MaxAxes || (context.linear && context.count != 1)) return false;
        for (uint8_t i = 0; i < context.count; ++i) {
            int32_t values[8]{};
            if (!context.axes[i].idle || !axisValues(i, context, 0, 0, values)) return false;
        }
        count_ = context.count; linear_ = context.linear; startedUs_ = context.nowUs;
        deadlineUs_ = durationSec_ ? startedUs_ + int64_t(durationSec_) * 1000000 : 0;
        fault_ = "Script movement rejected";
        for (uint8_t i = 0; i < MaxAxes; ++i) {
            dueUs_[i] = startedUs_; moveIndex_[i] = 0; settled_[i] = false;
            std::snprintf(moveText_[i], sizeof(moveText_[i]), "--");
        }
        active_ = true;
        notifyValuesChanged();
        return true;
    }

    ProgramStep nextMove(uint8_t i, const MotorProgramContext& context, MotorProgramMove& move) override {
        if (!active_ || reload_ || i >= count_ || context.count != count_ || context.linear != linear_) return reject("Script context invalid");
        if (settled_[i]) return ProgramStep::Settled;
        if (!context.axes[i].idle || context.nowUs < dueUs_[i]) return ProgramStep::Wait;
        const int32_t elapsed = static_cast<int32_t>(std::clamp<int64_t>((context.nowUs - startedUs_) / 1000, 0, INT32_MAX));
        int32_t values[8]{};
        if (!axisValues(i, context, moveIndex_[i], elapsed, values)) return reject("Script axis unavailable");
        auto& engine = script_.engine();
        for (uint8_t j = 0; j < 8; ++j) engine.writeSlot(moonlive::kCtrlBytes + j * 4, values[j]);
        const int32_t delta = moonlive::motorProgramValue(engine, "nextDelta", elapsed);
        if (!delta) {
            settled_[i] = true;
            std::snprintf(moveText_[i], sizeof(moveText_[i]), "Settled"); notifyValuesChanged();
            return ProgramStep::Settled;
        }
        if (delta < values[4] || delta > values[5]) return reject("Script delta outside allowed travel");
        const auto& axis = context.axes[i];
        const double target = axis.position + delta / 100.0;
        if (!std::isfinite(target) || std::abs(target - axis.position) * axis.stepsPerUnit < 0.5)
            return reject("Script movement below step resolution");
        const int32_t duration = moonlive::motorProgramValue(engine, "moveMs", elapsed);
        if (duration && (duration < 250 || duration > 10000)) return reject("Script duration outside 250..10000 ms");
        const int32_t speed = duration ? 0 : moonlive::motorProgramValue(engine, "moveSpeed", elapsed);
        if (!duration && (speed < 1 || speed > 100)) return reject("Script speed outside 1..100 percent");
        move = {linear_ ? std::clamp(target, axis.minimum, axis.maximum) : target, double(speed), static_cast<uint32_t>(duration), duration != 0};
        startPosition_[i] = axis.position;
        return ProgramStep::Move;
    }

    void moved(uint8_t i, double target, const MotorProgramMove& move) override {
        if (i >= count_) return;
        if (moveIndex_[i] < INT32_MAX) ++moveIndex_[i];
        const char* unit = linear_ ? "mm" : "deg";
        if (move.pendulum) std::snprintf(moveText_[i], sizeof(moveText_[i]), "%+.2f %s, %lu ms", target - startPosition_[i], unit, static_cast<unsigned long>(move.durationMs));
        else std::snprintf(moveText_[i], sizeof(moveText_[i]), "%+.2f %s, %.0f%%", target - startPosition_[i], unit, move.speedPercent);
        notifyValuesChanged();
    }
    void completed(uint8_t i, int64_t nowUs) override {
        if (i < count_) dueUs_[i] = nowUs + int64_t(pauseMs_) * 1000;
    }
    bool finished(int64_t nowUs) const override {
        if (!active_) return false;
        if (deadlineUs_ && nowUs >= deadlineUs_) return true;
        for (uint8_t i = 0; i < count_; ++i) if (!settled_[i]) return false;
        return true;
    }
    const char* programStatus() const override { return "Script: running"; }
    const char* faultMessage() const override { return fault_; }
    void end() override {
        active_ = false;
        if (reload_) if (auto* scheduler = Scheduler::instance()) scheduler->requestPrepareSelf(this);
    }
    void release() override {
        active_ = false;
        script_.engine().free(); script_.invalidate(); script_.releaseReporting(*this);
        reload_ = false; preparedName_[0] = '\0';
        MotorProgramBase::release();
    }

private:
    static constexpr uint8_t MaxAxes = MotorProgramContext::MaxAxes;
    ProgramStep reject(const char* reason) { fault_ = reason; return ProgramStep::Fault; }

    // Conservative integer travel bounds relative to the actual position. Rotary
    // positions are wrapped for script input only; targets use unwrapped coordinates.
    bool axisValues(uint8_t i, const MotorProgramContext& context, int32_t index, int32_t elapsed, int32_t (&values)[8]) const {
        const auto& a = context.axes[i];
        if (!std::isfinite(a.position) || !std::isfinite(a.stepsPerUnit) || a.stepsPerUnit <= 0.0) return false;
        double low = -double(context.linear ? maxMm_ : maxDegrees_), high = -low, position = a.position;
        if (context.linear) {
            if (!std::isfinite(a.minimum) || !std::isfinite(a.maximum) || a.minimum > a.maximum || a.position < a.minimum || a.position > a.maximum) return false;
            low = std::max(low, a.minimum - a.position); high = std::min(high, a.maximum - a.position);
        } else {
            position = std::fmod(position, 360.0);
            if (position < 0.0) position += 360.0;
        }
        const double scaled = std::round(position * 100.0);
        if (!std::isfinite(scaled) || scaled < INT32_MIN || scaled > INT32_MAX) return false;
        values[0] = i; values[1] = context.count; values[2] = context.linear ? 1 : 0;
        values[3] = context.linear ? static_cast<int32_t>(scaled) : static_cast<int32_t>(scaled) % 36000;
        values[4] = static_cast<int32_t>(std::ceil(low * 100.0)); values[5] = static_cast<int32_t>(std::floor(high * 100.0));
        values[6] = index; values[7] = elapsed;
        return values[4] <= 0 && values[5] >= 0;
    }

    moonlive::MoonLiveScript script_;
    char preparedName_[moonlive::kMaxScriptName + 1]{};
    uint16_t maxDegrees_ = 90, maxMm_ = 10, pauseMs_ = 200, durationSec_ = 20;
    int64_t startedUs_ = 0, deadlineUs_ = 0, dueUs_[MaxAxes]{};
    int32_t moveIndex_[MaxAxes]{};
    double startPosition_[MaxAxes]{};
    char moveText_[MaxAxes][56] = {"--", "--", "--"};
    const char* fault_ = "Script movement rejected";
    uint8_t count_ = 0;
    bool settled_[MaxAxes]{}, linear_ = false, reload_ = false, active_ = false;
};
} // namespace mm
