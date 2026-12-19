#pragma once

#include "motor/kinematics/KinematicsBase.h"
#include "motor/kinematics/layouts/WatchtowerLayout.h"
#include "motor/kinematics/CoordinatedMotionPlanner.h"
#include "platform/platform_clock.h"
#include "motor/util/MotorPlatform.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace mm {

/// Three independent rotary axes. Time is monotonic and independent of motion mode.
/// Normal tracking uses finite corrections; crazy mode schedules independent finite moves.
class Watchtower : public KinematicsBase {
public:
    void onModuleRenamed(const char* from, const char* to) override {
        for (auto& name : driverNames_)
            if (std::strcmp(name, from) == 0) std::snprintf(name, sizeof(name), "%s", to);
    }

    const char* tags() const override { return "🕒"; }

    void defineControls() override {
        controls_.addControl("hours", hours_, 0, 23);
        controls_.addControl("minutes", minutes_, 0, 59);
        controls_.addButton("syncTime");
        controls_.addControl("crazySpeedPercent", crazySpeed_, 10, 100);
        controls_.addControl("crazyMinDegrees", crazyMinDegrees_, 1, 3600);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("crazyMaxDegrees", crazyMaxDegrees_, 1, 3600);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("crazyPauseMs", crazyPauseMs_, 0, 5000);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("crazyDurationSec", crazyDurationSec_, 0, 3600);
        controls_.setNumberField(controls_.count() - 1);
        controls_.addControl("returnSpeedPercent", returnSpeed_, 10, 100);
        controls_.addButton("normal");
        controls_.addButton("crazy");
        controls_.addButton("stop");
        controls_.addButton("abort");
        controls_.addReadOnly("clock", clockText_, sizeof(clockText_));
        controls_.addReadOnly("status", statusText_, sizeof(statusText_));
    }

    void onControlChanged(const char* name) override {
        if (name && effectivelyEnabled()) {
            if (!std::strcmp(name, "syncTime")) {
                epochUs_ = static_cast<int64_t>(platform::uptimeUs());
                epochSeconds_ = hours_ * 3600u + minutes_ * 60u;
                synchronized_ = true;
                if (requested_ != Mode::Crazy) transition(Mode::Normal);
            } else if (!std::strcmp(name, "normal")) transition(Mode::Normal);
            else if (!std::strcmp(name, "crazy")) transition(Mode::Crazy);
            else if (!std::strcmp(name, "stop")) transition(Mode::Stopped);
            else if (!std::strcmp(name, "abort")) fault("Aborted; check references");
        }
        KinematicsBase::onControlChanged(name);
    }

    void tick20ms() MM_NONBLOCKING override {
        KinematicsBase::tick20ms();
        const int64_t now = static_cast<int64_t>(platform::uptimeUs());
        updateClock(now);
        if (!monitor(now)) return;
        if (requested_ == Mode::Stopped) return;
        if (!compatible()) { fault("Three referenced continuous rotary axes required"); return; }
        if (transitioning_) {
            if (tracking() || !kinematicsLayer()->stationary()) return;
            transitioning_ = false;
            aligning_ = true;
            for (auto& due : nextUs_) due = now;
        }
        if (requested_ == Mode::Crazy && crazyDeadlineUs_ && now >= crazyDeadlineUs_) {
            transition(synchronized_ ? Mode::Normal : Mode::Stopped);
            return;
        }
        if (requested_ == Mode::Crazy) {
            setMessage("Crazy");
            for (uint8_t i = 0; i < Count; ++i) {
                if (ids_[i] == InvalidMotionId && now >= nextUs_[i] && !startRandom(i)) {
                    fault("Random movement rejected"); return;
                }
            }
        } else if (!synchronized_) {
            setMessage("Set time first");
        } else if (aligning_) {
            if (tracking() || !kinematicsLayer()->stationary()) return;
            if (!correctTime(now)) { fault("Clock alignment rejected"); return; }
            aligning_ = false;
            for (auto& due : nextUs_) due = now;
        } else {
            for (uint8_t i = 0; i < Count; ++i) {
                if (ids_[i] != InvalidMotionId || now < nextUs_[i]) continue;
                nextUs_[i] = now + normalIntervalUs(i);
                if (!trackTime(i, now)) { fault("Clock movement rejected"); return; }
            }
            setMessage("Normal");
        }
    }

    void onEnabled(bool enabled) override {
        if (!enabled) transition(Mode::Stopped);
        KinematicsBase::onEnabled(enabled);
    }

    void release() override {
        transition(Mode::Stopped);
        KinematicsBase::release();
    }

private:
    static constexpr uint8_t Count = WatchtowerLayout::Count;
    enum class Mode : uint8_t { Stopped, Normal, Crazy };
    Mode requested_ = Mode::Stopped;
    bool transitioning_ = false, synchronized_ = false, aligning_ = true;
    uint8_t hours_ = 12, minutes_ = 0, crazySpeed_ = 80, returnSpeed_ = 50;
    uint16_t crazyMinDegrees_ = 90, crazyMaxDegrees_ = 1080, crazyPauseMs_ = 200, crazyDurationSec_ = 0;
    int64_t crazyDeadlineUs_ = 0;
    int64_t epochUs_ = 0, nextUs_[Count]{};
    uint32_t epochSeconds_ = 0;
    MotionId ids_[Count]{};
    char driverNames_[Count][kNameLen]{};
    char clockText_[16] = "--:--:--", statusText_[64] = "Stopped";

    WatchtowerLayout* clockLayout() const {
        auto* layout = assignedKinematicLayout();
        return layout && !std::strcmp(layout->typeName(), "ClockLayout") ? static_cast<WatchtowerLayout*>(layout) : nullptr;
    }

    bool compatible() const {
        if (!clockLayout() || !ready() || kinematicsLayer()->axisCount() != Count) return false;
        for (uint8_t i = 0; i < Count; ++i) {
            auto* driver = motorDriver(i);
            auto* layout = driver ? driver->rotaryMotorLayout() : nullptr;
            if (!layout || !layout->continuousRotation()) return false;
        }
        return true;
    }

    bool tracking() const {
        for (auto id : ids_) if (id != InvalidMotionId) return true;
        return false;
    }

    MotorDriverBase* trackedDriver(uint8_t i) const {
        auto* scheduler = Scheduler::instance();
        return scheduler ? static_cast<MotorDriverBase*>(findMotorModule(
            scheduler->topOfType("MotorDrivers"), driverNames_[i], ModuleRole::MotorDriver)) : nullptr;
    }

    void setMessage(const char* message) {
        if (!std::strcmp(statusText_, message)) return;
        std::snprintf(statusText_, sizeof(statusText_), "%s", message);
        notifyValuesChanged();
    }

    double seconds(int64_t now) const {
        return std::fmod(epochSeconds_ + (now - epochUs_) / 1000000.0, 86400.0);
    }

    void updateClock(int64_t now) {
        if (!synchronized_) return;
        const unsigned s = static_cast<unsigned>(seconds(now));
        char text[16];
        std::snprintf(text, sizeof(text), "%02u:%02u:%02u", s / 3600 % 24, s / 60 % 60, s % 60);
        if (std::strcmp(text, clockText_)) {
            std::snprintf(clockText_, sizeof(clockText_), "%s", text);
            notifyValuesChanged();
        }
    }

    void transition(Mode mode) {
        if (mode == Mode::Crazy && crazyMinDegrees_ > crazyMaxDegrees_) {
            transition(Mode::Stopped);
            setMessage("Invalid crazy travel range");
            return;
        }
        crazyDeadlineUs_ = mode == Mode::Crazy && crazyDurationSec_ ?
            static_cast<int64_t>(platform::uptimeUs()) + int64_t(crazyDurationSec_) * 1000000 : 0;
        requested_ = mode;
        transitioning_ = true;
        for (uint8_t i = 0; i < Count; ++i) {
            if (ids_[i] == InvalidMotionId) continue;
            auto* driver = trackedDriver(i);
            if (!driver || (driver->isMotionActive(ids_[i]) && !driver->stopMotion(ids_[i]))) {
                fault("Stop failed"); return;
            }
        }
        setMessage(mode == Mode::Stopped ? "Stopped" : "Changing mode");
    }

    void fault(const char* message) {
        requested_ = Mode::Stopped;
        transitioning_ = true;
        for (uint8_t i = 0; i < Count; ++i) {
            if (ids_[i] == InvalidMotionId) continue;
            auto* driver = trackedDriver(i);
            if (driver && driver->isMotionActive(ids_[i])) driver->abortMotion();
            ids_[i] = InvalidMotionId;
        }
        setMessage(message);
    }

    bool monitor(int64_t now) {
        for (uint8_t i = 0; i < Count; ++i) {
            if (ids_[i] == InvalidMotionId) continue;
            auto* driver = trackedDriver(i);
            if (!driver || driver != motorDriver(i)) { fault("Axis assignment changed"); return false; }
            if (driver->isMotionActive(ids_[i])) continue;
            MotionCompletionMm completion{};
            if (!driver->getMotionCompletion(ids_[i], completion) || !completion.positionValid ||
                (completion.reason != MotionCompletion::Completed &&
                 !(transitioning_ && completion.reason == MotionCompletion::Stopped))) {
                fault("Axis stopped or faulted"); return false;
            }
            ids_[i] = InvalidMotionId;
            nextUs_[i] = now + (requested_ == Mode::Crazy ? int64_t(crazyPauseMs_) * 1000 : normalIntervalUs(i));
        }
        return true;
    }

    bool launch(uint8_t i, double target, const CoordinatedMotionPlanner::Profile& p) {
        auto* driver = motorDriver(i);
        MotionProfile profile{p.startSpeed, p.acceleration, p.deceleration, p.brakeAcceleration};
        std::snprintf(driverNames_[i], sizeof(driverNames_[i]), "%s", driver->name());
        const auto result = driver->moveAbsoluteDeg(target, p.speed / driver->stepsPerUnit(), kinematicsLayer(), &profile);
        if (!result.accepted || !result.started) return false;
        ids_[i] = result.motionId;
        return true;
    }

    static bool individualProfile(const CoordinatedMotionPlanner::Axis& axis, double percent,
                                  CoordinatedMotionPlanner::Profile& profile) {
        const double speed = std::max(double(axis.minSpeed), axis.maxSpeed * percent / 100.0);
        // Very small corrections may not admit a proportional start profile. The native planner
        // still clamps its pulse frequency and finite endpoint; use its registered defaults.
        if (CoordinatedMotionPlanner::plan(&axis, 1, speed / axis.steps, &profile)) return true;
        if (axis.maxSpeed < axis.minSpeed) return false;
        profile = {static_cast<uint32_t>(speed), 0, 0, 0, 0};
        return true;
    }

    bool startRandom(uint8_t i) {
        auto* driver = motorDriver(i);
        if (!driver->stationary()) return false;
        const double distance = crazyMinDegrees_ + (crazyMaxDegrees_ - crazyMinDegrees_) * (motorRandom() % 10001) / 10000.0;
        const double direction = (motorRandom() & 1u) ? 1.0 : -1.0;
        const double target = driver->rotaryMotorLayout()->position() + direction * distance;
        CoordinatedMotionPlanner::Axis axis{};
        CoordinatedMotionPlanner::Profile profile{};
        int32_t delta = 0;
        const double percent = 30.0 + (crazySpeed_ - 30.0) * (motorRandom() % 10001) / 10000.0;
        return driver->plannedAbsoluteSteps(target, delta, axis) &&
            individualProfile(axis, std::min(double(crazySpeed_), percent), profile) && launch(i, target, profile);
    }

    // Independent hand corrections; the dial only needs occasional verification.
    static int64_t normalIntervalUs(uint8_t i) {
        return i == WatchtowerLayout::Minute ? 200000 : 1000000;
    }

    bool trackTime(uint8_t i, int64_t now) {
        auto* driver = motorDriver(i);
        if (!driver->stationary()) return false;
        double angles[Count]{};
        if (!clockLayout()->angles(seconds(now), 0.0, angles)) return false;
        MotorStatus status{};
        if (!driver->getMotorStatus(status)) return false;
        driver->syncLayoutPosition(status);
        const double current = driver->rotaryMotorLayout()->position();
        const double target = WatchtowerLayout::nearestPosition(current, angles[i]);
        if (std::abs(target - current) * driver->stepsPerUnit() < 0.5) return true;

        CoordinatedMotionPlanner::Axis axis{};
        int32_t delta = 0;
        if (!driver->plannedAbsoluteSteps(target, delta, axis) || axis.maxSpeed < axis.minSpeed) return false;
        // Small corrections use the lowest supported cruise speed. Larger errors
        // use the configured return speed to catch up after a delayed tick.
        const double percent = std::min(double(returnSpeed_),
            100.0 * std::max(double(axis.minSpeed), double(axis.steps) * 5.0) / axis.maxSpeed);
        CoordinatedMotionPlanner::Profile profile{};
        return individualProfile(axis, percent, profile) && launch(i, target, profile);
    }

    bool correctTime(int64_t now) {
        double angles[Count]{}, targets[Count]{};
        if (!clockLayout()->angles(seconds(now), 0.0, angles)) return false;
        CoordinatedMotionPlanner::Axis axes[Count]{};
        CoordinatedMotionPlanner::Profile profiles[Count]{};
        uint8_t indices[Count]{}, count = 0;
        double pathSpeed = INFINITY;
        for (uint8_t i = 0; i < Count; ++i) {
            auto* driver = motorDriver(i);
            MotorStatus status{};
            if (!driver->getMotorStatus(status)) return false;
            driver->syncLayoutPosition(status);
            const double current = driver->rotaryMotorLayout()->position();
            targets[i] = WatchtowerLayout::nearestPosition(current, angles[i]);
            if (std::abs(targets[i] - current) * driver->stepsPerUnit() < 0.5) continue;
            int32_t delta = 0;
            if (!driver->plannedAbsoluteSteps(targets[i], delta, axes[count])) return false;
            indices[count] = i;
            pathSpeed = std::min(pathSpeed, axes[count].maxSpeed * (returnSpeed_ / 100.0) / axes[count].steps);
            ++count;
        }
        if (!count) { setMessage("Normal"); return true; }
        if (!CoordinatedMotionPlanner::plan(axes, count, pathSpeed, profiles)) {
            for (uint8_t j = 0; j < count; ++j)
                if (!individualProfile(axes[j], returnSpeed_, profiles[j])) return false;
        }
        for (uint8_t j = 0; j < count; ++j)
            if (!launch(indices[j], targets[indices[j]], profiles[j])) return false;
        setMessage("Normal: correcting time");
        return true;
    }
};

} // namespace mm
