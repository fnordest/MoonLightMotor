#pragma once

#include "motor/kinematics/KinematicsBase.h"
#include "motor/kinematics/layouts/MasterSlaveLayout.h"
#include "motor/kinematics/programs/MotorProgramBase.h"
#include "motor/util/MotorProgramLock.h"
#include "platform/platform_clock.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace mm {

/// Coordinates two physical axes using the shared master/slave transformation.
/// The controller intersects the two soft-limit ranges before issuing moves,
/// then tracks the original driver names and motion IDs until completion.
/// Each driver still owns its acceleration planner; this is not a shared
/// trajectory generator or a closed-loop synchronization controller.
class MasterSlave : public KinematicsBase {
public:
    void onModuleRenamed(const char* from, const char* to) override {
        for (auto& name : driverNames_)
            if (std::strcmp(name, from) == 0) std::snprintf(name, sizeof(name), "%s", to);
    }


    // Module lifecycle and controls

    const char* tags() const override {
        return "↔️";
    }

    const char* acceptsChildRoles() const override { return "motorprogram"; }

    void defineControls() override {
        const uint8_t speedControl = controls_.count();
        controls_.addControl("speedMmPerSec", speedMmPerSec_, 1, 255);
        controls_.setLive(speedControl);
        controls_.addControl("distanceMm", distanceMm_, 1, 5000);
        controls_.addControl("targetPositionMm", targetPositionMm_, -5000, 5000);
        controls_.addButton("jogForward");
        controls_.setLive(controls_.count() - 1);
        controls_.addButton("jogReverse");
        controls_.setLive(controls_.count() - 1);
        controls_.addButton("cue");
        controls_.setLive(controls_.count() - 1);
        controls_.addButton("runForward");
        controls_.setLive(controls_.count() - 1);
        controls_.addButton("runReverse");
        controls_.setLive(controls_.count() - 1);
        controls_.addControl("resyncSpeedMmPerSec", resyncSpeedMmPerSec_, 1, 255);
        controls_.addButton("resync");
        controls_.setLive(controls_.count() - 1);
        controls_.addButton("stop");
        controls_.setLive(controls_.count() - 1);
        controls_.addButton("abort");
        controls_.setLive(controls_.count() - 1);
        controls_.addReadOnly("slaveTargetMm", targetText_, sizeof(targetText_));
        controls_.addReadOnly("syncErrorMm", errorText_, sizeof(errorText_));
        controls_.addReadOnly("status", statusText_, sizeof(statusText_));
        controls_.addReadOnly("activeProgram", programText_, sizeof(programText_));
        controls_.addReadOnly("commonTravelMm", commonTravelText_, sizeof(commonTravelText_));
        KinematicsBase::defineControls();
    }

    void onControlChanged(const char* name) override {
        if (name) {
            if (std::strcmp(name, "abort") == 0) {
                abortAxes("Abort requested");
            } else if (std::strcmp(name, "stop") == 0) {
                if (activeProgram_ || pendingProgram_) stopProgram("Stop requested");
                else {
                    cancelPrograms();
                    if (tracking()) requestStop("Stop requested");
                    else { stopMotion(); motionStatus_ = "Stopped"; }
                }
            } else if (activeProgram_ || pendingProgram_) {
                // Program owns the pair until an explicit stop or program switch.
            } else if (std::strcmp(name, "speedMmPerSec") == 0) {
                updateSpeed();
            } else if (std::strcmp(name, "resync") == 0) {
                startResync();
            } else if (std::strcmp(name, "jogForward") == 0) {
                startMove(1, false, false);
            } else if (std::strcmp(name, "jogReverse") == 0) {
                startMove(-1, false, false);
            } else if (std::strcmp(name, "cue") == 0) {
                startMove(0, false, true);
            } else if (std::strcmp(name, "runForward") == 0) {
                startMove(1, true, false);
            } else if (std::strcmp(name, "runReverse") == 0) {
                startMove(-1, true, false);
            }
        }
        KinematicsBase::onControlChanged(name);
    }

    void tick20ms() MM_NONBLOCKING override {
        KinematicsBase::tick20ms();
        monitorMotion();
        tickProgram(static_cast<int64_t>(platform::uptimeUs()));
        updateSynchronization();
    }

    void onEnabled(bool enabled) override {
        if (!enabled) { cancelPrograms(); if (tracking()) requestStop("Controller disabled"); }
        KinematicsBase::onEnabled(enabled);
    }

    void release() override {
        cancelPrograms();
        if (tracking()) requestStop("Controller released");
        KinematicsBase::release();
    }

    // Layout compatibility

    MasterSlaveLayout* kinematicLayout() const {
        auto* layout = assignedKinematicLayout();
        if (!layout || std::strcmp(layout->typeName(), "MSLayout") != 0)
            return nullptr;
        return static_cast<MasterSlaveLayout*>(layout);
    }

private:

    // Master-axis command controls.
    uint16_t speedMmPerSec_ = 5;
    uint16_t distanceMm_ = 10;
    int16_t resyncSpeedMmPerSec_ = 1;
    int16_t targetPositionMm_ = 0;
    // Initial alignment guard and active coordinated motion snapshot.
    static constexpr double alignmentToleranceMm_ = 0.1;
    MotionId ids_[2] = {InvalidMotionId, InvalidMotionId};
    char driverNames_[2][kNameLen]{};
    double ratio_ = 1.0, offset_ = 0.0;
    CoordinatedMotionPlanner::Axis axes_[2]{};
    bool stopping_ = false;
    bool resyncing_ = false;
    const char* motionStatus_ = nullptr;
    MotorProgramBase* activeProgram_ = nullptr;
    MotorProgramBase* pendingProgram_ = nullptr;
    MotorProgramLock programLock_;
    int64_t requestedUs_ = 0;
    bool programSettled_ = false, endingProgram_ = false;
    char programText_[kNameLen] = "--";
    char commonTravelText_[48] = "--";

    // Derived synchronization and motion status display.
    char targetText_[24] = "--";

    char errorText_[24] = "--";

    char statusText_[48] = "Not ready";

    // Coordinated motion lifecycle

    bool tracking() const {
        return ids_[0] != InvalidMotionId || ids_[1] != InvalidMotionId;
    }

    MotorDriverBase* trackedDriver(uint8_t axis) const {
        auto* scheduler = Scheduler::instance();
        return scheduler ? static_cast<MotorDriverBase*>(findMotorModule(
            scheduler->topOfType("MotorDrivers"), driverNames_[axis], ModuleRole::MotorDriver)) : nullptr;
    }

    struct Travel { double lo = 0, hi = 0, slo = 0, shi = 0, m = 0, s = 0; };

    /// Common master travel in physical mm; synchronize both positions first.
    bool commonTravel(Travel& t) {
        auto* layout = kinematicLayout(); auto* layer = kinematicsLayer();
        if (!layout || !ready() || !layer->stationary()) {
            motionStatus_ = "Drivers or layout not ready"; return false;
        }
        auto* master = motorDriver(0); auto* slave = motorDriver(1);
        if (!master || !slave || !master->linearMotorLayout() || !slave->linearMotorLayout()) {
            motionStatus_ = "Linear axes required"; return false;
        }
        MotorStatus m{}, s{};
        if (!master->getMotorStatus(m) || !slave->getMotorStatus(s)) return false;
        master->syncLayoutPosition(m); slave->syncLayoutPosition(s);
        if (!master->referenced() || !slave->referenced() ||
            !master->getMotionLimitsMm(t.lo, t.hi) || !slave->getMotionLimitsMm(t.slo, t.shi)) {
            motionStatus_ = "Invalid motion limits"; return false;
        }
        const double a = layout->masterPositionMm(t.slo), b = layout->masterPositionMm(t.shi);
        t.lo = std::max(t.lo, std::min(a, b)); t.hi = std::min(t.hi, std::max(a, b));
        t.m = master->motorLayout()->positionMm(); t.s = slave->motorLayout()->positionMm();
        if (!std::isfinite(a) || !std::isfinite(b) || t.lo >= t.hi || !std::isfinite(t.m) || !std::isfinite(t.s)) {
            motionStatus_ = "Outside common travel range"; return false;
        }
        if (std::abs(layout->slavePositionMm(t.m) - t.s) > alignmentToleranceMm_) {
            motionStatus_ = "Align axes before movement"; return false;
        }
        return true;
    }

    /// Manual moves retain inward recovery and target clamping.
    void startMove(int direction, bool run, bool absolute) {
        monitorMotion();
        if (tracking() || activeProgram_ || pendingProgram_) return;
        Travel t{};
        if (!commonTravel(t)) return;
        const double requested = absolute ? targetPositionMm_ : run ? (direction > 0 ? t.hi : t.lo) : t.m + direction * static_cast<double>(distanceMm_);
        if ((t.m > t.hi && requested >= t.m) || (t.m < t.lo && requested <= t.m) ||
            (run && ((t.m >= t.hi && direction > 0) || (t.m <= t.lo && direction < 0)))) {
            motionStatus_ = "Move inward from common limit"; return;
        }
        const double target = std::clamp(requested, t.lo, t.hi);
        if (launchMove(t, target, nullptr)) motionStatus_ = requested != target || run ? "Moving to common limit" : "Moving";
    }

    /// One virtual master target, two proportional physical moves. No independent fallback.
    bool launchMove(const Travel& t, double target, const MotorProgramMove* move) {
        auto* layout = kinematicLayout(); auto* master = motorDriver(0); auto* slave = motorDriver(1);
        if (!std::isfinite(target) || target < t.lo || target > t.hi) return false;
        const double slaveTarget = std::clamp(layout->slavePositionMm(target), t.slo, t.shi);
        const double dm = target - t.m, ds = slaveTarget - t.s;
        if (dm == 0.0) { motionStatus_ = "No master travel remaining"; return false; }
        if (ds * dm * layout->ratio() <= 0.0) { motionStatus_ = "Align axes before movement"; return false; }
        int32_t delta[2]{}; CoordinatedMotionPlanner::Profile planned[2]{};
        if (!master->plannedAbsoluteSteps(target, delta[0], axes_[0]) ||
            !slave->plannedAbsoluteSteps(slaveTarget, delta[1], axes_[1])) {
            motionStatus_ = "Coordinated profile rejected"; return false;
        }
        double pathSpeed = speedMmPerSec_ * master->stepsPerMm() / axes_[0].steps;
        const bool pendulum = move && move->pendulum;
        if (move) {
            if (pendulum) {
                if (move->durationMs < 250 || move->durationMs > 10000) return false;
                constexpr double pi = 3.14159265358979323846;
                pathSpeed = pi * 500.0 / move->durationMs;
            } else {
                if (move->durationMs || !std::isfinite(move->speedPercent) || move->speedPercent <= 0 || move->speedPercent > 100) return false;
                pathSpeed = INFINITY;
            }
            double minimum = 0, maximum = INFINITY;
            for (const auto& a : axes_) {
                minimum = std::max(minimum, double(a.minSpeed) / a.steps);
                maximum = std::min(maximum, double(a.maxSpeed) / a.steps);
                if (pendulum) maximum = std::min(maximum, std::sqrt(double(std::min(a.acceleration, a.deceleration)) / (2.0 * a.steps)));
                else pathSpeed = std::min(pathSpeed, a.maxSpeed * (move->speedPercent / 100.0) / a.steps);
            }
            if (maximum < minimum) return false;
            pathSpeed = std::clamp(pathSpeed, minimum, maximum);
        }
        if (!CoordinatedMotionPlanner::plan(axes_, 2, pathSpeed, planned)) {
            motionStatus_ = "Coordinated profile rejected"; return false;
        }
        MotionProfile profiles[2]{};
        for (uint8_t i = 0; i < 2; ++i) {
            const auto& p = planned[i];
            profiles[i] = {p.startSpeed, p.acceleration, p.deceleration, p.brakeAcceleration, pendulum};
        }
        std::snprintf(driverNames_[0], sizeof(driverNames_[0]), "%s", master->name());
        std::snprintf(driverNames_[1], sizeof(driverNames_[1]), "%s", slave->name());
        ratio_ = layout->ratio(); offset_ = layout->offsetMm(); stopping_ = false; resyncing_ = false;
        const auto first = master->moveAbsoluteMm(target, planned[0].speed / master->stepsPerMm(), kinematicsLayer(), &profiles[0]);
        if (!first || !first.started) { motionStatus_ = "Master did not start"; return false; }
        ids_[0] = first.motionId;
        const auto second = slave->moveAbsoluteMm(slaveTarget, planned[1].speed / slave->stepsPerMm(), kinematicsLayer(), &profiles[1]);
        if (!second || !second.started) { requestStop("Slave did not start"); return false; }
        ids_[1] = second.motionId;
        if (move && activeProgram_) activeProgram_->moved(0, t.m + delta[0] / master->stepsPerMm(), *move);
        return true;
    }

    // Program execution: the pair exposes one logical linear coordinate.
    void setProgramName(const char* name) {
        if (!std::strcmp(programText_, name)) return;
        std::snprintf(programText_, sizeof(programText_), "%s", name); notifyValuesChanged();
    }

    void endProgram() {
        if (activeProgram_) activeProgram_->end();
        activeProgram_ = nullptr; programSettled_ = false; setProgramName("--");
    }

    void cancelProgramStarts() {
        for (uint8_t i = 0; i < childCount(); ++i)
            if (child(i)->role() == ModuleRole::MotorProgram) static_cast<MotorProgramBase*>(child(i))->cancelStart();
    }

    void cancelPrograms() {
        cancelProgramStarts();
        pendingProgram_ = nullptr; endingProgram_ = false; endProgram(); programLock_.set(false);
    }

    void stopProgram(const char* reason) {
        cancelProgramStarts(); pendingProgram_ = nullptr;
        if (tracking()) { endingProgram_ = true; requestStop(reason); }
        else { cancelPrograms(); motionStatus_ = reason; }
    }

    bool programContext(int64_t now, MotorProgramContext& context, Travel& travel) {
        if (!commonTravel(travel)) return false;
        if (travel.m < travel.lo - 1e-8 || travel.m > travel.hi + 1e-8) { motionStatus_ = "Move inside common limits first"; return false; }
        const double resolution = std::min(motorDriver(0)->stepsPerMm(), std::abs(kinematicLayout()->ratio()) * motorDriver(1)->stepsPerMm());
        if (!std::isfinite(resolution) || resolution <= 0) return false;
        context.count = 1; context.linear = true; context.nowUs = now; context.requestedUs = requestedUs_;
        context.axes[0] = {std::clamp(travel.m, travel.lo, travel.hi), resolution, true, travel.lo, travel.hi};
        return true;
    }

    void consumeProgramStarts(int64_t now) {
        MotorProgramBase* next = nullptr; bool conflict = false;
        for (uint8_t i = 0; i < childCount(); ++i) {
            if (child(i)->role() != ModuleRole::MotorProgram) continue;
            auto* program = static_cast<MotorProgramBase*>(child(i));
            if (!program->takeStart()) continue;
            conflict = next != nullptr; next = program;
        }
        if (!next) return;
        if (conflict) { motionStatus_ = "Select one program to start"; return; }
        if (!next->canStart()) { motionStatus_ = next->unavailableMessage(); return; }
        auto* layer = kinematicsLayer();
        if (!ready() || !kinematicLayout() || !layer || !motorDriver(0)->linearMotorLayout() || !motorDriver(1)->linearMotorLayout()) {
            motionStatus_ = "Referenced linear axes required"; return;
        }
        // Sibling controllers share layer-level ownership. Require one enabled host.
        for (uint8_t i = 0; i < layer->childCount(); ++i) {
            auto* c = layer->child(i);
            if (c != this && c->role() == ModuleRole::Kinematics && c->effectivelyEnabled()) {
                motionStatus_ = "Disable other controllers first"; return;
            }
        }
        pendingProgram_ = next; endingProgram_ = false; requestedUs_ = now; programLock_.set(true);
        if (tracking()) requestStop("Changing program");
    }

    void tickProgram(int64_t now) {
        if (!effectivelyEnabled()) return;
        consumeProgramStarts(now);
        if (endingProgram_) { if (!tracking()) cancelPrograms(); return; }
        if (pendingProgram_) {
            if (tracking()) return;
            endProgram(); auto* next = pendingProgram_; pendingProgram_ = nullptr;
            MotorProgramContext context{}; Travel travel{};
            if (!next->effectivelyEnabled() || !next->canStart() || !programContext(now, context, travel) || !next->begin(context)) {
                cancelPrograms(); motionStatus_ = "Program initialization rejected"; return;
            }
            activeProgram_ = next; stopping_ = false; setProgramName(next->name());
        }
        if (!activeProgram_) return;
        if (activeProgram_->interrupted() || activeProgram_->finished(now)) {
            const char* reason = activeProgram_->interrupted() ? "Program interrupted" : "Program finished";
            stopProgram(reason);
            return;
        }
        if (!ready() || !activeProgram_->effectivelyEnabled()) { abortAxes("Program unavailable"); return; }
        if (tracking()) return;
        MotorProgramContext context{}; Travel travel{};
        if (!programContext(now, context, travel)) { cancelPrograms(); return; }
        if (!programSettled_) {
            MotorProgramMove move{};
            switch (activeProgram_->nextMove(0, context, move)) {
                case ProgramStep::Wait: break;
                case ProgramStep::Settled: programSettled_ = true; break;
                case ProgramStep::Move:
                    if (launchMove(travel, move.target, &move)) break;
                    [[fallthrough]];
                case ProgramStep::Fault:
                default: {
                    const char* reason = activeProgram_ ? activeProgram_->faultMessage() : "Program launch failed";
                    if (tracking()) abortAxes(reason); else { cancelPrograms(); motionStatus_ = reason; }
                    return;
                }
            }
        }
        motionStatus_ = activeProgram_->programStatus();
    }

    /// Align the slave to the stationary master without changing either reference.
    void startResync() {
        monitorMotion();
        if (tracking() || activeProgram_ || pendingProgram_) return;
        auto* layout = kinematicLayout();
        auto* layer = kinematicsLayer();
        if (!layout || !ready() || !layer->stationary()) {
            motionStatus_ = "Drivers or layout not ready";
            return;
        }
        auto* master = motorDriver(0);
        auto* slave = motorDriver(1);
        if (!master || !slave || !master->linearMotorLayout() || !slave->linearMotorLayout()) {
            motionStatus_ = "Linear axes required";
            return;
        }
        const double target = layout->slavePositionMm(master->motorLayout()->positionMm());
        const double error = target - slave->motorLayout()->positionMm();
        const double speed = resyncSpeedMmPerSec_;
        if (!std::isfinite(error) || !slave->canMoveAbsoluteMm(target, speed)) {
            motionStatus_ = "Resync target or speed rejected";
            return;
        }
        if (std::abs(error) <= alignmentToleranceMm_) {
            motionStatus_ = "Already aligned";
            return;
        }
        std::snprintf(driverNames_[0], sizeof(driverNames_[0]), "%s", master->name());
        std::snprintf(driverNames_[1], sizeof(driverNames_[1]), "%s", slave->name());
        ratio_ = layout->ratio(); offset_ = layout->offsetMm(); stopping_ = false;
        const auto result = slave->moveAbsoluteMm(target, speed, kinematicsLayer());
        if (!result || !result.started) {
            motionStatus_ = "Resync did not start";
            return;
        }
        ids_[1] = result.motionId;
        resyncing_ = true;
        motionStatus_ = "Resyncing slave";
    }

    void updateSpeed() {
        monitorMotion();
        if (!tracking() || stopping_ || resyncing_ || activeProgram_ || pendingProgram_) return;
        auto* master = trackedDriver(0);
        auto* slave = trackedDriver(1);
        uint32_t speeds[2]{};
        if (!master || !slave || !CoordinatedMotionPlanner::speeds(axes_, 2,
            speedMmPerSec_ * master->stepsPerMm() / axes_[0].steps, speeds)) {
            requestStop("Speed rejected"); return;
        }
        const double speed = speeds[0] / master->stepsPerMm(), slaveSpeed = speeds[1] / slave->stepsPerMm();
        if ((ids_[0] != InvalidMotionId && !master->setSpeedMm(speed, ids_[0], kinematicsLayer())) ||
            (ids_[1] != InvalidMotionId && !slave->setSpeedMm(slaveSpeed, ids_[1], kinematicsLayer()))) requestStop("Speed update failed");
    }

    void abortAxes(const char* reason) {
        cancelPrograms();
        stopping_ = true;
        motionStatus_ = reason;
        for (uint8_t i = 0; i < 2; ++i) {
            auto* driver = tracking() ? trackedDriver(i) : motorDriver(i);
            if (driver && !driver->abortMotion()) motionStatus_ = "Abort failed - check motors";
        }
    }

    void requestStop(const char* reason) {
        stopping_ = true;
        motionStatus_ = reason;
        for (uint8_t i = 0; i < 2; ++i) {
            auto* driver = trackedDriver(i);
            if (ids_[i] != InvalidMotionId && (!driver || (driver->isMotionActive(ids_[i]) &&
                !driver->stopMotion(ids_[i])))) { abortAxes("Stop failed - check motors"); return; }
        }
    }

    /// Observe both motion IDs and request a stop on the peer if a move fails.
    void monitorMotion() {
        if (!tracking()) return;
        auto* layout = kinematicLayout();
        if (!stopping_ && (!ready() || !layout || layout->ratio() != ratio_ || layout->offsetMm() != offset_ ||
            motorDriver(0) != trackedDriver(0) || motorDriver(1) != trackedDriver(1))) { cancelPrograms(); requestStop("Motion configuration changed"); }
        if (resyncing_ && !stopping_) {
            auto* master = trackedDriver(0);
            if (!master || !master->stationary()) requestStop("Master moved during resync");
        }
        for (uint8_t i = 0; i < 2; ++i) {
            if (ids_[i] == InvalidMotionId) continue;
            auto* driver = trackedDriver(i);
            if (driver && driver->isMotionActive(ids_[i])) continue;
            MotionCompletionMm completion{};
            const bool known = driver && driver->getMotionCompletion(ids_[i], completion);
            ids_[i] = InvalidMotionId;
            if (!known || !completion.positionValid || completion.reason == MotionCompletion::Fault ||
                completion.reason == MotionCompletion::Aborted) abortAxes("Axis fault or motion lost");
            else if (!stopping_ && completion.reason != MotionCompletion::Completed) { cancelPrograms(); requestStop("Axis stopped unexpectedly"); }
        }
        if (!tracking()) {
            if (!stopping_) {
                if (resyncing_) {
                    auto* master = trackedDriver(0);
                    auto* slave = trackedDriver(1);
                    const double error = master && slave && ready() && layout
                        ? layout->slavePositionMm(master->motorLayout()->positionMm()) - slave->motorLayout()->positionMm()
                        : INFINITY;
                    motionStatus_ = std::abs(error) <= alignmentToleranceMm_ ? "Resync completed" : "Resync incomplete";
                } else if (activeProgram_) activeProgram_->completed(0, static_cast<int64_t>(platform::uptimeUs()));
                else motionStatus_ = "Completed";
            }
            resyncing_ = false;
        }
    }

    // Synchronization display

    void updateSynchronization() {
        char target[24] = "--";
        char error[24] = "--";
        char travel[48] = "--";

        const char* status = "Ready";

        const auto* assigned = assignedKinematicLayout();
        const auto* layout = kinematicLayout();

        if (!kinematicsLayer()) {
            status = "No kinematics layer";

        } else if (!assigned) {
            status = "No layout assigned";

        } else if (!layout) {
            status = "Incompatible layout type";

        } else if (!layout->effectivelyEnabled()) {
            status = "Kinematics layout disabled";

        } else if (!layout->valid()) {
            status = "Invalid ratio or offset";

        } else if (!ready()) {
            status = "Drivers not ready or referenced";

        } else {
            const auto* master = motorDriver(0);
            const auto* slave = motorDriver(1);

            double lo = 0, hi = 0, slo = 0, shi = 0;
            if (master->linearMotorLayout() && slave->linearMotorLayout() &&
                master->getMotionLimitsMm(lo, hi) && slave->getMotionLimitsMm(slo, shi)) {
                const double a = layout->masterPositionMm(slo), b = layout->masterPositionMm(shi);
                lo = std::max(lo, std::min(a, b)); hi = std::min(hi, std::max(a, b));
                if (std::isfinite(a) && std::isfinite(b) && lo < hi)
                    std::snprintf(travel, sizeof(travel), "%.3f .. %.3f", lo, hi);
            }
            const double masterPosition =
                master->motorLayout()->positionMm();

            const double slavePosition =
                slave->motorLayout()->positionMm();

            const double slaveTarget =
                layout->slavePositionMm(masterPosition);

            const double syncError =
                slaveTarget - slavePosition;

            if (std::isfinite(slaveTarget) && std::isfinite(syncError))
            {
                std::snprintf(target, sizeof(target), "%.3f", slaveTarget);

                std::snprintf(error, sizeof(error), "%.3f", syncError);

            } else {
                status = "Invalid transformation";
            }
        }

        if (motionStatus_) status = motionStatus_;

        if (std::strcmp(targetText_, target) == 0 &&
            std::strcmp(errorText_, error) == 0 &&
            std::strcmp(statusText_, status) == 0 && std::strcmp(commonTravelText_, travel) == 0)
        {
            return;
        }

        std::snprintf(targetText_, sizeof(targetText_), "%s", target);

        std::snprintf(errorText_, sizeof(errorText_), "%s", error);

        std::snprintf(statusText_, sizeof(statusText_), "%s", status);
        std::snprintf(commonTravelText_, sizeof(commonTravelText_), "%s", travel);

        notifyValuesChanged();
    }

};

} // namespace mm
