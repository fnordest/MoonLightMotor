#pragma once

#include "motor/kinematics/programs/MotorProgramBase.h"
#include "motor/util/MotorPlatform.h"
#include <algorithm>
#include <cmath>

namespace mm {

class CrazyProgram : public MotorProgramBase {
public:
    const char* tags() const override { return "🎲"; }
    void defineControls() override {
        MotorProgramBase::defineControls();
        controls_.addControl("crazySpeedPercent", speed_, 10, 100);
        if (linearHost()) controls_.addControl("crazyMinMm", minMm_, 1, 10000);
        else controls_.addControl("crazyMinDegrees", minDegrees_, 1, 3600);
        controls_.setNumberField(controls_.count() - 1);
        if (linearHost()) controls_.addControl("crazyMaxMm", maxMm_, 1, 10000);
        else controls_.addControl("crazyMaxDegrees", maxDegrees_, 1, 3600);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("crazyPauseMs", pauseMs_, 0, 5000);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("crazyDurationSec", durationSec_, 0, 3600);
        controls_.setNumberField(controls_.count() - 1);
    }

    bool canStart() const override { return linearHost() ? minMm_ <= maxMm_ : minDegrees_ <= maxDegrees_; }
    const char* unavailableMessage() const override { return "Invalid crazy travel range"; }
    bool begin(const MotorProgramContext& context) override {
        if (!canStart() || !context.count || context.count > MotorProgramContext::MaxAxes) return false;
        deadlineUs_ = durationSec_ ? context.requestedUs + int64_t(durationSec_) * 1000000 : 0;
        for (auto& due : nextUs_) due = context.nowUs;
        return true;
    }

    ProgramStep nextMove(uint8_t i, const MotorProgramContext& context, MotorProgramMove& move) override {
        if (i >= context.count) return ProgramStep::Fault;
        if (context.nowUs < nextUs_[i] || !context.axes[i].idle) return ProgramStep::Wait;
        double distance = minDegrees_ + (maxDegrees_ - minDegrees_) * (motorRandom() % 10001) / 10000.0;
        double direction = (motorRandom() & 1u) ? 1.0 : -1.0;
        if (context.linear) {
            const auto& axis = context.axes[i];
            if (!std::isfinite(axis.position) || !std::isfinite(axis.minimum) || !std::isfinite(axis.maximum) ||
                !std::isfinite(axis.stepsPerUnit) || axis.stepsPerUnit <= 0.0 ||
                axis.position < axis.minimum || axis.position > axis.maximum) return ProgramStep::Fault;
            const double left = axis.position - axis.minimum, right = axis.maximum - axis.position;
            const double minimum = std::max(double(minMm_), 1.0 / axis.stepsPerUnit);
            // Prefer a direction admitting the configured minimum; shorten only when neither fits.
            if (left < minimum && right < minimum) direction = right >= left ? 1.0 : -1.0;
            else if (left < minimum) direction = 1.0;
            else if (right < minimum) direction = -1.0;
            const double available = direction > 0 ? right : left;
            const double high = std::min(double(maxMm_), available);
            if (high * axis.stepsPerUnit < 0.5) return ProgramStep::Fault;
            const double low = std::min(minimum, high);
            distance = low + (high - low) * (motorRandom() % 10001) / 10000.0;
        }
        const double percent = 30.0 + (speed_ - 30.0) * (motorRandom() % 10001) / 10000.0;
        move = {context.axes[i].position + direction * distance, std::min(double(speed_), percent), 0, false};
        if (context.linear) move.target = std::clamp(move.target, context.axes[i].minimum, context.axes[i].maximum);
        return ProgramStep::Move;
    }

    void completed(uint8_t i, int64_t nowUs) override {
        if (i < MotorProgramContext::MaxAxes) nextUs_[i] = nowUs + int64_t(pauseMs_) * 1000;
    }
    bool finished(int64_t nowUs) const override { return deadlineUs_ && nowUs >= deadlineUs_; }
    const char* programStatus() const override { return "Crazy"; }
    const char* faultMessage() const override { return "Random movement rejected"; }

private:
    uint8_t speed_ = 80;
    uint16_t minDegrees_ = 90, maxDegrees_ = 1080, pauseMs_ = 200, durationSec_ = 0;
    uint16_t minMm_ = 1, maxMm_ = 10;
    int64_t deadlineUs_ = 0, nextUs_[MotorProgramContext::MaxAxes]{};
};

} // namespace mm
