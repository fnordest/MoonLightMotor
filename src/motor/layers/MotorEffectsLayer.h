#pragma once

#include "core/module/MoonModule.h"
#include "motor/drivers/MotorDriverBase.h"
#include "motor/util/MotorReference.h"

namespace mm {

class MotorDriverBase;

/// Binds a single driver to a collection of motor effects.
/// Effects issue physical-unit commands through this layer; the driver owns
/// calibration, referencing and motion validation. The layer resolves its named
/// driver on demand and shares the exclusive-claim rule with kinematics.
class MotorLayer : public MoonModule {
public:

    static constexpr uint8_t kMaxDrivers = 16;

    // Cached driver selector options.
    char driverNames_[kMaxDrivers + 1][kNameLen]{};
    const char* driverOptions_[kMaxDrivers + 1]{};
    uint8_t driverOptionCount_ = 1;

    // Module lifecycle and controls

    ModuleRole role() const MM_NONBLOCKING override {
        return ModuleRole::MotorLayer;
    }

    const char* acceptsChildRoles() const override {
        return "motoreffects";
    }

    void defineControls() override {
        rebuildDriverOptions();

        const uint8_t nameControl = controls_.count();

        controls_.addText("driverName", driverName_, sizeof(driverName_));

        controls_.setHidden(nameControl, true);

        controls_.addSelect("driver", driverSel_, driverOptions_, driverOptionCount_);

        controls_.addReadOnly("driverStatus", driverStatus_, sizeof(driverStatus_));

        controls_.addReadOnly("motorState", motorState_, sizeof(motorState_));

        controls_.addReadOnly("positionMm", positionText_, sizeof(positionText_));

        controls_.addReadOnly("positionStatus", positionStatus_, sizeof(positionStatus_));

        MoonModule::defineControls();
    }

    void setup() override {
        MoonModule::setup();

        rebuildControls();

        syncDriverSelection();

        updateMotorStatus();
    }

    void tick20ms() MM_NONBLOCKING override {
        MoonModule::tick20ms();

        updateMotorStatus();
    }

    void tick1s() MM_NONBLOCKING override {
        MoonModule::tick1s();

        if (driverOptionsChanged()) {
            rebuildControls();

            syncDriverSelection();

            notifyValuesChanged();
        }

        updateMotorStatus();
    }

    void onModuleRenamed(const char* from, const char* to) override {
        if (std::strcmp(driverName_, from) != 0) return;
        std::snprintf(driverName_, sizeof(driverName_), "%s", to);
        markDirty();
    }

    void onControlChanged(const char* name) override {
        if (name && std::strcmp(name, "driver") == 0) {
            if (auto* current = motorDriver(); current && !current->stationary()) {
                syncDriverSelection();
                notifyValuesChanged();
                return;
            }
            if (driverSel_ == 0) {
                driverName_[0] = '\0';

            } else if (driverSel_ < driverOptionCount_) {
                const char* selected =
                    driverNames_[driverSel_];

                if (driverAvailable(selected)) {
                    std::snprintf(driverName_, sizeof(driverName_), "%s", selected);
                }
            }

            syncDriverSelection();

            updateMotorStatus();

            notifyValuesChanged();
        }

        MoonModule::onControlChanged(name);
    }

    // Driver association and selection

    const char* driverName() const {
        return driverName_;
    }

    MotorDriverBase* motorDriver() const {
        auto* scheduler = Scheduler::instance();
        if (!scheduler) return nullptr;

        return static_cast<MotorDriverBase*>(
            findMotorModule(
                scheduler->topOfType("MotorDrivers"),
                driverName_,
                ModuleRole::MotorDriver));
    }

    bool claimsMotorDriver(const char* driverName) const override
    {
        return driverName &&
            *driverName &&
            std::strcmp(driverName_, driverName) == 0;
    }

    bool driverAvailable( const char* driverName) const {
        return motorDriverAvailable(this, driverName);
    }

    void rebuildDriverOptions() {
        driverOptionCount_ = 1;

        driverNames_[0][0] = '\0';
        driverOptions_[0] = "None";

        auto* scheduler = Scheduler::instance();
        auto* root = scheduler
            ? scheduler->topOfType("MotorDrivers")
            : nullptr;

        if (!root) return;

        for (uint8_t i = 0; i < root->childCount(); ++i) {
            auto* module = root->child(i);

            if (!module || module->role() != ModuleRole::MotorDriver)
                continue;

            if (!driverAvailable(module->name()))
                continue;

            if (driverOptionCount_ > kMaxDrivers)
                break;

            const uint8_t index = driverOptionCount_++;

            std::snprintf(driverNames_[index], kNameLen, "%s", module->name());

            driverOptions_[index] = driverNames_[index];

        }
    }

    bool driverOptionsChanged() const {
        auto* scheduler = Scheduler::instance();
        auto* root = scheduler
            ? scheduler->topOfType("MotorDrivers")
            : nullptr;

        uint8_t index = 1;

        if (root) {
            for (uint8_t i = 0; i < root->childCount(); ++i) {
                auto* module = root->child(i);

                if (!module || module->role() != ModuleRole::MotorDriver)
                    continue;

                if (!driverAvailable(module->name()))
                    continue;

                if (index > kMaxDrivers)
                    break;

                if (index >= driverOptionCount_ || std::strcmp(driverNames_[index], module->name()) != 0)
                    return true;

                ++index;
            }
        }

        return index != driverOptionCount_;
    }

    void syncDriverSelection() {
        driverSel_ = 0;

        for (uint8_t i = 1; i < driverOptionCount_; ++i) {
            if (std::strcmp(driverName_, driverNames_[i]) == 0) {
                driverSel_ = i;
                break;
            }
        }
    }

    // Motion forwarding

    MotionResult moveRelativeMm( double distanceMm, double speedMmPerSec) {
        auto* driver = activeDriver();

        if (!driver)
            return {};

        return driver->moveRelativeMm(distanceMm, speedMmPerSec, this);
    }

    MotionResult moveAbsoluteMm( double positionMm, double speedMmPerSec) {
        auto* driver = activeDriver();

        if (!driver)
            return {};

        return driver->moveAbsoluteMm(positionMm, speedMmPerSec, this);
    }

    MotionResult runMm( int8_t direction, double speedMmPerSec) {
        auto* driver = activeDriver();

        if (!driver)
            return {};

        return driver->runMm(direction, speedMmPerSec, this);
    }

    bool setSpeedMm( double speedMmPerSec, MotionId motionId) {
        if (motionId == InvalidMotionId)
            return false;

        auto* driver = activeDriver();

        return driver &&
            driver->setSpeedMm(speedMmPerSec, motionId, this);
    }

    bool stopMotion() {
        auto* driver = activeDriver();

        return driver &&
            driver->stopMotion();
    }

    bool isMotionActive(MotionId motionId) const {
        const auto* driver = activeDriver();

        return driver &&
            driver->isMotionActive(motionId);
    }

    bool getMotionCompletion( MotionId motionId, MotionCompletionMm& result) {
        result = MotionCompletionMm{};

        auto* driver = activeDriver();

        return driver &&
            driver->getMotionCompletion(motionId, result);
    }

    // Status publication

    void updateMotorStatus() {
        auto* driver = motorDriver();

        const char* driverStatus = "No driver selected";
        const char* motorState = "Unknown";
        const char* positionStatus = "No layout";

        char position[sizeof(positionText_)] = "--";

        if (driverName_[0]) {
            if (!driver) {
                driverStatus = "Driver not found";

            } else if (!driverAvailable(driverName_)) {
                driverStatus = "Driver already claimed";

            } else {
                driverStatus = driver->ready()
                    ? "Driver ready"
                    : "Driver not ready";

                MotorStatus status{};

                if (driver->getMotorStatus(status)) {
                    switch (status.state) {
                        case MotorState::Idle:
                            motorState = "Idle";
                            break;

                        case MotorState::Moving:
                            motorState = "Moving";
                            break;

                        case MotorState::Stopping:
                            motorState = "Stopping";
                            break;

                        case MotorState::Error:
                            motorState = "Error";
                            break;
                    }
                }

                const auto* layout = driver->motorLayout();

                if (layout) {
                    positionStatus =
                        layout->positionStateText();

                    if (layout->positionState() != PositionState::Unknown)
                    {
                        std::snprintf(position, sizeof(position), "%.3f", layout->positionMm());
                    }
                }
            }
        }

        if (std::strcmp(driverStatus_, driverStatus) == 0 &&
            std::strcmp(motorState_, motorState) == 0 &&
            std::strcmp(positionText_, position) == 0 &&
            std::strcmp(positionStatus_, positionStatus) == 0)
        {
            return;
        }

        std::snprintf(driverStatus_, sizeof(driverStatus_), "%s", driverStatus);

        std::snprintf(motorState_, sizeof(motorState_), "%s", motorState);

        std::snprintf(positionText_, sizeof(positionText_), "%s", position);

        std::snprintf(positionStatus_, sizeof(positionStatus_), "%s", positionStatus);

        notifyValuesChanged();
    }

private:

    // Persisted driver reference and derived selection.
    char driverName_[kNameLen] = "";

    uint8_t driverSel_ = 0;
    // Published driver and position state.
    char driverStatus_[32] = "No driver selected";

    char positionText_[24] = "--";
    char positionStatus_[24] = "No layout";

    char motorState_[16] = "Unknown";

    // Active driver resolution

    MotorDriverBase* activeDriver() const {
        if (!effectivelyEnabled())
            return nullptr;

        auto* driver = motorDriver();

        if (!driver || !driver->linearMotorLayout() || !driverAvailable(driverName_))
        {
            return nullptr;
        }

        return driver;
    }

};

} // namespace mm
