#pragma once

#include "motor/kinematics/KinematicsBase.h"
#include "motor/kinematics/layouts/MasterSlaveLayout.h"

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

    void defineControls() override {
        const uint8_t speedControl = controls_.count();
        controls_.addControl("speedMmPerSec", speedMmPerSec_, 1, 255);
        controls_.setLive(speedControl);
        controls_.addControl("distanceMm", distanceMm_, 1, 5000);
        controls_.addControl("targetPositionMm", targetPositionMm_, -5000, 5000);
        controls_.addButton("jogForward");
        controls_.addButton("jogReverse");
        controls_.addButton("cue");
        controls_.addButton("runForward");
        controls_.addButton("runReverse");
        controls_.addControl("resyncSpeedMmPerSec", resyncSpeedMmPerSec_, 1, 255);
        controls_.addButton("resync");
        controls_.addButton("stop");
        controls_.addButton("abort");
        controls_.addReadOnly("slaveTargetMm", targetText_, sizeof(targetText_));
        controls_.addReadOnly("syncErrorMm", errorText_, sizeof(errorText_));
        controls_.addReadOnly("status", statusText_, sizeof(statusText_));
    }

    void onControlChanged(const char* name) override {
        if (name) {
            if (std::strcmp(name, "abort") == 0) {
                abortAxes("Abort requested");
            } else if (std::strcmp(name, "stop") == 0) {
                if (tracking()) requestStop("Stop requested");
                else stopMotion();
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
        updateSynchronization();
    }

    void onEnabled(bool enabled) override {
        if (!enabled && tracking()) requestStop("Controller disabled");
        KinematicsBase::onEnabled(enabled);
    }

    void release() override {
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

    /// Intersect travel limits and preflight both axes before starting either.
    void startMove(int direction, bool run, bool absolute) {
        monitorMotion();
        if (tracking()) return;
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
        double lo = 0, hi = 0, slo = 0, shi = 0;
        if (!master->getMotionLimitsMm(lo, hi) || !slave->getMotionLimitsMm(slo, shi)) {
            motionStatus_ = "Invalid motion limits";
            return;
        }
        const double a = layout->masterPositionMm(slo), b = layout->masterPositionMm(shi);
        lo = std::max(lo, std::min(a, b));
        hi = std::min(hi, std::max(a, b));
        const double m = master->motorLayout()->positionMm(), s = slave->motorLayout()->positionMm();
        if (!std::isfinite(a) || !std::isfinite(b) || lo >= hi ||
            !std::isfinite(m) || !std::isfinite(s)) {
            motionStatus_ = "Outside common travel range";
            return;
        }
        if (std::abs(layout->slavePositionMm(m) - s) > alignmentToleranceMm_) {
            motionStatus_ = "Align axes before movement";
            return;
        }
        const double requested = absolute ? targetPositionMm_ : run ? (direction > 0 ? hi : lo) : m + direction * static_cast<double>(distanceMm_);
        // A clamped target must not reverse an outward jog or run into an inward move.
        if ((m > hi && requested >= m) || (m < lo && requested <= m) ||
            (run && ((m >= hi && direction > 0) || (m <= lo && direction < 0)))) {
            motionStatus_ = "Move inward from common limit";
            return;
        }
        const double target = std::max(lo, std::min(hi, requested));
        const double slaveTarget = std::max(slo, std::min(shi, layout->slavePositionMm(target)));
        const double dm = target - m, ds = slaveTarget - s;
        if (dm == 0.0) { motionStatus_ = "No master travel remaining"; return; }
        if (ds * dm * layout->ratio() <= 0.0) { motionStatus_ = "Align axes before movement"; return; }
        int32_t delta[2]{};
        CoordinatedMotionPlanner::Profile planned[2]{};
        if (!master->plannedAbsoluteSteps(target, delta[0], axes_[0]) ||
            !slave->plannedAbsoluteSteps(slaveTarget, delta[1], axes_[1]) ||
            !CoordinatedMotionPlanner::plan(axes_, 2, speedMmPerSec_ * master->stepsPerMm() / axes_[0].steps, planned)) {
            motionStatus_ = "Coordinated profile rejected";
            return;
        }
        const double speed = planned[0].speed / master->stepsPerMm(), slaveSpeed = planned[1].speed / slave->stepsPerMm();
        MotionProfile profiles[2]{};
        for (uint8_t i = 0; i < 2; ++i) {
            const auto& p = planned[i];
            profiles[i] = {p.startSpeed, p.acceleration, p.deceleration, p.brakeAcceleration};
        }
        std::snprintf(driverNames_[0], sizeof(driverNames_[0]), "%s", master->name());
        std::snprintf(driverNames_[1], sizeof(driverNames_[1]), "%s", slave->name());
        ratio_ = layout->ratio(); offset_ = layout->offsetMm(); stopping_ = false; resyncing_ = false;
        const auto first = master->moveAbsoluteMm(target, speed, kinematicsLayer(), &profiles[0]);
        if (!first || !first.started) { motionStatus_ = "Master did not start"; return; }
        ids_[0] = first.motionId;
        const auto second = slave->moveAbsoluteMm(slaveTarget, slaveSpeed, kinematicsLayer(), &profiles[1]);
        if (!second || !second.started) { requestStop("Slave did not start"); return; }
        ids_[1] = second.motionId;
        motionStatus_ = requested != target || run ? "Moving to common limit" : "Moving";
    }

    /// Align the slave to the stationary master without changing either reference.
    void startResync() {
        monitorMotion();
        if (tracking()) return;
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
        if (!tracking() || stopping_ || resyncing_) return;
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
            if (ids_[i] != InvalidMotionId && driver && driver->isMotionActive(ids_[i]) &&
                !driver->stopMotion(ids_[i])) motionStatus_ = "Stop failed - check motors";
        }
    }

    /// Observe both motion IDs and request a stop on the peer if a move fails.
    void monitorMotion() {
        if (!tracking()) return;
        auto* layout = kinematicLayout();
        if (!stopping_ && (!ready() || !layout || layout->ratio() != ratio_ || layout->offsetMm() != offset_ ||
            motorDriver(0) != trackedDriver(0) || motorDriver(1) != trackedDriver(1))) requestStop("Motion configuration changed");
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
            else if (!stopping_ && completion.reason != MotionCompletion::Completed) requestStop("Axis stopped unexpectedly");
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
                } else motionStatus_ = "Completed";
            }
            resyncing_ = false;
        }
    }

    // Synchronization display

    void updateSynchronization() {
        char target[24] = "--";
        char error[24] = "--";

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
            std::strcmp(statusText_, status) == 0)
        {
            return;
        }

        std::snprintf(targetText_, sizeof(targetText_), "%s", target);

        std::snprintf(errorText_, sizeof(errorText_), "%s", error);

        std::snprintf(statusText_, sizeof(statusText_), "%s", status);

        notifyValuesChanged();
    }

};

} // namespace mm
