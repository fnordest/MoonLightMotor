#pragma once

#include "core/module/MoonModule.h"
#include "core/services/MotorService.h"
#include "motor/layouts/MotorLayoutBase.h"
#include "motor/layouts/LinearMotorLayout.h"
#include "motor/layouts/RotaryMotorLayout.h"
#include <limits>
#include "motor/util/MotorReference.h"
#include "motor/kinematics/KinematicsLayerBase.h"
#include "motor/kinematics/CoordinatedMotionPlanner.h"

#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cerrno>
#include <limits>

namespace mm {
    enum class MotionWarning : uint8_t {
        None,
        NegativeEnd,
        PositiveEnd
    };

    struct MotionResult {
        bool accepted = false;
        bool started = false;

        MotionWarning warning = MotionWarning::None;

        MotionId motionId = InvalidMotionId;

        constexpr MotionResult() = default;

        constexpr MotionResult(
            bool accepted,
            bool started,
            MotionWarning warning = MotionWarning::None,
            MotionId motionId = InvalidMotionId)
            : accepted(accepted),
            started(started),
            warning(warning),
            motionId(motionId)
        {
        }

        explicit operator bool() const {
            return accepted;
        }

        const char* warningText() const {
            switch (warning) {
                case MotionWarning::NegativeEnd:
                    return "Negative end reached";

                case MotionWarning::PositiveEnd:
                    return "Positive end reached";

                default:
                    return "";
            }
        }
    };

    struct MotionCompletionMm {
        MotionId motionId = InvalidMotionId;

        MotionCompletion reason =
            MotionCompletion::None;

        MotionWarning warning =
            MotionWarning::None;

        double targetPositionMm = 0.0;

        double finalPositionMm = 0.0;

        bool positionValid = false;
    };

/// The physical-axis boundary between module controls and MotorService.
///
/// A driver binds one linear layout to a step generator. The layout owns the position
/// reference and geometry; the service owns step-space motion and completion IDs.
/// The driver converts physical units, enforces soft limits and reconciles service
/// feedback with the layout using the calibration captured at registration.
/// Kinematic membership is resolved through the layer interface, not stored twice.
class MotorDriverBase : public MoonModule {
public:

    static constexpr uint8_t kHeldAfter = 4;

    // Persisted pin assignment and manual motion controls.
    int8_t stepPin            = -1;
    int8_t dirPin             = -1;
    int16_t speedMmPerSec_    = 5;
    int16_t targetPositionMm_ = 0;

    // Physical motor settings. These buffers are persisted by the existing UI.
    char microstepsText[8]       = "16";
    char fullStepsText[8]        = "200";
    char maxSpeedText[16]        = "255";
    char accelerationText[16]    = "50";
    // Published service state.
    char stateText[16]           = "Idle";

    // Calculated values used at the MotorService boundary.
    char unitsText_[24] = "mm, mm/s, mm/s2";
    double stepsPerMm_           = 0.0;
    uint32_t maxSpeedSteps_      = 0;
    uint32_t accelerationSteps_  = 0;
    // Registration snapshot: feedback must use the calibration of the active service handle.
    int32_t lastServicePosition_ = 0;
    char registeredLayoutName_[kNameLen]{};
    MotorConfig registeredConfig_{};
    double registeredStepsPerMm_ = 0.0;

    // Module lifecycle and controls

    ModuleRole role() const MM_NONBLOCKING override {
        return ModuleRole::MotorDriver;
    }

    bool heldInSafeMode() const override {
        return MoonModule::failedBoots() >= kHeldAfter;
    }

    void setup() override {
        MoonModule::setup();

        rebuildControls();
        syncLayoutSelection();
    }

    void prepare() override {
        if (!parseConfig()) {
            release();
            return;
        }

        auto* service = MotorService::instance();

        if (!service) {
            release();
            setConfigErr("MotorService not found");
            return;
        }

        MotorConfig config{};

        config.backendType = backendType();

        config.stepPin = stepPin;
        config.dirPin = dirPin;
        config.invertDirection = motorLayout()->directionInverted();
        config.switches = motorLayout()->switchConfig();
        config.maxSpeed = maxSpeedSteps_;
        config.acceleration = accelerationSteps_;
        config.deceleration = accelerationSteps_;
        config.brakeAcceleration = accelerationSteps_;

        const auto& old = registeredConfig_;
        MotorStatus status{};
        if (service_ == service && getMotorStatus(status) &&
            old.backendType == config.backendType && old.stepPin == config.stepPin && old.dirPin == config.dirPin &&
            old.invertDirection == config.invertDirection && old.switches == config.switches &&
            old.maxSpeed == config.maxSpeed && old.acceleration == config.acceleration &&
            old.deceleration == config.deceleration && old.brakeAcceleration == config.brakeAcceleration &&
            registeredStepsPerMm_ == stepsPerMm_ && std::strcmp(registeredLayoutName_, layoutName_) == 0) {
            clearConfigErr();
            return;
        }

        auto* layout = motorLayout();
        const bool changedCalibration = layout && layout->rotary() && layout == registeredLayout() &&
            (registeredStepsPerMm_ != stepsPerMm_ || old.invertDirection != config.invertDirection);
        const bool changedSwitches = layout && layout == registeredLayout() && !(old.switches == config.switches);
        release();
        if (changedSwitches) layout->invalidatePosition();
        if (changedCalibration) layout->invalidatePosition();
        service_ = service;
        if (!service_->registerMotor(config, motorId_)) {
            motorId_ = InvalidMotorId;
            setConfigErr("Failed to register motor");
            return;
        }

        registeredConfig_ = config;
        registeredStepsPerMm_ = stepsPerMm_;

        lastServicePosition_ = 0;

        std::snprintf(registeredLayoutName_, sizeof(registeredLayoutName_), "%s", layoutName_);

        clearConfigErr();
    }

    bool affectsPrepare(const char* name) const override {
        if (!name)
            return false;

        return
            std::strcmp(name, "layout") == 0 ||
            std::strcmp(name, "layoutSel") == 0 ||
            std::strcmp(name, "stepPin") == 0 ||
            std::strcmp(name, "dirPin") == 0 ||
            std::strcmp(name, "microsteps") == 0 ||
            std::strcmp(name, "fullStepsPerRevolution") == 0 ||
            std::strcmp(name, "maxSpeedMmPerSec") == 0 ||
            std::strcmp(name, "accelerationMmPerSec2") == 0 ||
            MoonModule::affectsPrepare(name);
    }

    void defineControls() final {
        rebuildLayoutOptions();

        const uint8_t nameControl =
            controls_.count();

        controls_.addText("layout", layoutName_, sizeof(layoutName_));

        controls_.setHidden(nameControl, true);

        controls_.addSelect("layoutSel", layoutSel_, layoutOptions_, layoutOptionCount_);

        controls_.addReadOnly("kinematicLayout", kinematicLayoutText_, sizeof(kinematicLayoutText_));

        defineDriverControls();
    }

    void defineDriverControls() {
        controls_.addReadOnly("physicalUnits", unitsText_, sizeof(unitsText_));
        controls_.addPin("stepPin", stepPin);
        controls_.addPin("dirPin", dirPin);

        controls_.addText("microsteps", microstepsText, sizeof(microstepsText));

        controls_.addText("fullStepsPerRevolution", fullStepsText, sizeof(fullStepsText));

        controls_.addText("maxSpeedMmPerSec", maxSpeedText, sizeof(maxSpeedText));

        controls_.addText("accelerationMmPerSec2", accelerationText, sizeof(accelerationText));

        const uint8_t speedControl =
            controls_.count();

        controls_.addControl("speedMmPerSec", speedMmPerSec_, 1, 255);

        controls_.setLive(speedControl);

        const uint8_t targetControl =
            controls_.count();

        controls_.addControl("targetPositionMm", targetPositionMm_, -5000, 5000);

        controls_.setLive(targetControl);

        const uint8_t start =
            controls_.count();

        controls_.addButton("cue");
        controls_.setLive(start);

        const uint8_t stop =
            controls_.count();

        controls_.addButton("stop");
        controls_.setLive(stop);
        controls_.addButton("abort");
        controls_.setLive(controls_.count() - 1);

        controls_.addReadOnly("state", stateText, sizeof(stateText));

        // Manual position referencing.

        const uint8_t referencePosition =
            controls_.count();

        controls_.addText("referencePositionMm", referencePositionText_, sizeof(referencePositionText_));

        controls_.setLive(referencePosition);

        const uint8_t setReference =
            controls_.count();

        controls_.addButton("setReference", true);
        controls_.setLive(setReference);

        const uint8_t confirmReference =
            controls_.count();

        controls_.addButton("confirmReference", true);
        controls_.setLive(confirmReference);

        const uint8_t invalidateReference =
            controls_.count();

        controls_.addButton("invalidateReference", true);
        controls_.setLive(invalidateReference);

        controls_.addSelect("homeDirection", homeDirection_, homeDirectionOptions_, 2);
        controls_.addText("homePosition", homePositionText_, sizeof(homePositionText_));
        controls_.addText("homeSearchDistance", homeSearchText_, sizeof(homeSearchText_));
        controls_.addText("homeBackoffDistance", homeBackoffText_, sizeof(homeBackoffText_));
        controls_.addText("homeFastSpeed", homeFastText_, sizeof(homeFastText_));
        controls_.addText("homeSlowSpeed", homeSlowText_, sizeof(homeSlowText_));
        controls_.addButton("home", true);
        controls_.setLive(controls_.count() - 1);
        controls_.addReadOnly("referenceResult", referenceResult_, sizeof(referenceResult_));
    }

    void onModuleRenamed(const char* from, const char* to) override {
        if (std::strcmp(registeredLayoutName_, from) == 0)
            std::snprintf(registeredLayoutName_, sizeof(registeredLayoutName_), "%s", to);
        if (std::strcmp(layoutName_, from) != 0) return;
        std::snprintf(layoutName_, sizeof(layoutName_), "%s", to);
        markDirty();
    }

    void onControlChanged(const char* name) override {
        if (name) {
            if (std::strcmp(name, "layoutSel") == 0) {
                if (layoutSel_ == 0) {
                    layoutName_[0] = '\0';

                } else if (layoutSel_ < layoutOptionCount_) {
                    const char* selected =
                        layoutNames_[layoutSel_];

                    if (layoutAvailable(selected)) {
                        std::snprintf(layoutName_, sizeof(layoutName_), "%s", selected);
                    }
                }

                syncLayoutSelection();

                setReferenceResult("");
                setConfigWarn(nullptr);

                notifyValuesChanged();

            } else if (std::strcmp(name, "home") == 0) {
                startHoming();
            } else if (std::strcmp(name, "setReference") == 0) {
                setManualReference();

            } else if (std::strcmp(name, "confirmReference") == 0) {
                confirmRestoredReference();

            } else if (std::strcmp(name, "invalidateReference") == 0) {
                clearPositionReference();

            } else if (std::strcmp(name, "speedMmPerSec") == 0) {
                uint32_t speed = 0;
                MotorStatus status{};

                if (!ready()) {
                    setConfigErr("Motor not ready");

                } else if (!speedToSteps(speedMmPerSec_, speed)) {
                    setConfigErr("Speed is out of range");

                } else if (!getMotorStatus(status)) {
                    setConfigErr("Motor status unavailable");

                } else if (status.state == MotorState::Idle) {
                    clearConfigErr();

                } else if (status.state != MotorState::Moving) {
                    setConfigErr("Motor is not moving");

                } else if (!setSpeed(speed)) {
                    setConfigErr("Failed to change motor speed");

                } else {
                    clearConfigErr();
                }

            } else if (std::strcmp(name, "cue") == 0) {
                setConfigWarn(nullptr);

                if (!ready()) {
                    setConfigErr("Motor not ready");

                } else if (!stationary()) {
                    setConfigErr("Motor must be stationary");

                } else if (!referenced()) {
                    setConfigErr("Position not referenced");

                } else {
                    const auto result = moveAbsoluteMm(targetPositionMm_, speedMmPerSec_);

                    if (!result) {
                        setConfigErr("Motor move command failed");

                    } else {
                        clearConfigErr();

                        if (result.warning != MotionWarning::None) {
                            setConfigWarn(result.warningText());
                        }
                    }
                }

            } else if (std::strcmp(name, "abort") == 0) {
                if (!abortMotion()) setConfigErr("Abort failed");
            } else if (std::strcmp(name, "stop") == 0) {
                if (!stopMotion()) {
                    setConfigErr("Motor stop command failed");

                } else {
                    clearConfigErr();
                }
            }
        }

        MoonModule::onControlChanged(name);
    }

    void tick() MM_NONBLOCKING override {
        MoonModule::tick();

        MotorStatus status{};

        if (!getMotorStatus(status))
            return;

        syncLayoutPosition(status);

        updateMotionCompletion(status);
        rebaseRotaryPosition(status);
        updateHoming(status);

        const char* stateName = "Unknown";

        switch (status.state) {
            case MotorState::Idle:
                stateName = "Idle";
                break;

            case MotorState::Moving:
                stateName = "Moving";
                break;

            case MotorState::Stopping:
                stateName = "Stopping";
                break;

            case MotorState::Error:
                stateName = "Error";
                break;
        }

        if (std::strcmp(stateText, stateName) != 0) {
            std::snprintf(stateText, sizeof(stateText), "%s", stateName);

            notifyValuesChanged();
        }
    }

    void tick20ms() MM_NONBLOCKING override {
        MoonModule::tick20ms();
        updateKinematicLayoutDisplay();
        if (auto* layout = registeredLayout()) {
            MotorSwitchState switches{};
            if (getSwitches(switches)) layout->publishSwitches(switches);
            else layout->publishSwitches({});
        }
    }

    void tick1s() MM_NONBLOCKING override {
        MoonModule::tick1s();

        if (layoutOptionsChanged()) {
            rebuildControls();
            syncLayoutSelection();

            notifyValuesChanged();
        }

    }

    void onTreePrepared() override {
        MoonModule::onTreePrepared();

        if (layoutOptionsChanged()) {
            rebuildControls();
            syncLayoutSelection();

            notifyValuesChanged();
        }
    }

    void release() override {
        if (auto* layout = registeredLayout()) layout->publishSwitches({});
        if (homePhase_ != HomePhase::Idle) finishHoming("Homing cancelled");
        if (service_ && motorId_ != InvalidMotorId)
        {
            MotorStatus status{};

            auto* layout = registeredLayout();

            if (service_->getStatus(motorId_, status)) {
                syncLayoutPosition(status);

                if (layout && status.state != MotorState::Idle)
                {
                    layout->invalidatePosition();
                } else if (layout) {
                    layout->checkpointPosition(true);
                }

            } else if (layout) {
                layout->invalidatePosition();
            }

            service_->unregisterMotor(motorId_);
        }

        lastSwitchCompletion_ = InvalidMotionId;
        motorId_ = InvalidMotorId;

        service_ = nullptr;

        lastServicePosition_ = 0;

        registeredStepsPerMm_ = 0.0;

        registeredLayoutName_[0] = '\0';

        trackedMotionId_ = InvalidMotionId;

        trackedMotionWarning_ = MotionWarning::None;

        trackedTargetPositionMm_ = 0.0;

        lastMotionCompletion_ = MotionCompletionMm{};

        MoonModule::release();
    }

    // Layout discovery and association

    const char* layoutName() const {
        return layoutName_;
    }

    MotorLayoutBase* motorLayout() const {
        auto* scheduler = Scheduler::instance();

        if (!scheduler)
            return nullptr;

        return static_cast<MotorLayoutBase*>(
            findMotorModule(
                scheduler->topOfType("MotorLayout"),
                layoutName_,
                ModuleRole::MotorLayout));
    }

    LinearMotorLayout* linearMotorLayout() const {
        auto* layout = motorLayout();

        if (!layout)
            return nullptr;

        if (std::strcmp(layout->typeName(), "LinearMotorLayout") != 0)
        {
            return nullptr;
        }

        return static_cast<LinearMotorLayout*>(layout);
    }

    KinematicsLayoutBase* kinematicLayout() const {
        auto* scheduler = Scheduler::instance();
        auto* root = scheduler ? scheduler->topOfType("Kinematics") : nullptr;
        if (!root) return nullptr;

        for (uint8_t i = 0; i < root->childCount(); ++i) {
            auto* module = root->child(i);
            if (!module || module->role() != ModuleRole::KinematicsLayer ||
                !module->claimsMotorDriver(name())) continue;
            if (!motorDriverAvailable(module, name())) return nullptr;
            return static_cast<KinematicsLayerBase*>(module)->kinematicLayout();
        }
        return nullptr;
    }

    bool layoutAvailable(const char* name) const {
        if (!name || !*name)
            return false;

        auto* scheduler = Scheduler::instance();

        if (!scheduler)
            return false;

        auto* root =
            scheduler->topOfType("MotorDrivers");

        if (!root)
            return false;

        for (uint8_t i = 0; i < root->childCount(); ++i) {
            auto* child = root->child(i);

            if (!child || child == this)
                continue;

            if (child->role() != ModuleRole::MotorDriver)
                continue;

            const auto* driver =
                static_cast<const MotorDriverBase*>(child);

            if (std::strcmp(driver->layoutName(), name) == 0)
            {
                return false;
            }
        }

        return true;
    }

    MotorLayoutBase* registeredLayout() const {
        auto* scheduler = Scheduler::instance();

        if (!scheduler)
            return nullptr;

        return static_cast<MotorLayoutBase*>(
            findMotorModule(
                scheduler->topOfType("MotorLayout"),
                registeredLayoutName_,
                ModuleRole::MotorLayout));
    }

    void rebuildLayoutOptions() {
        layoutOptionCount_ = 1;

        layoutNames_[0][0] = '\0';
        layoutOptions_[0] = "None";

        auto* scheduler = Scheduler::instance();

        auto* root = scheduler
            ? scheduler->topOfType("MotorLayout")
            : nullptr;

        if (!root)
            return;

        for (uint8_t i = 0; i < root->childCount(); ++i) {
            auto* module = root->child(i);

            if (!isLayoutOption(module))
                continue;

            if (layoutOptionCount_ >= MaxLayoutOptions)
                break;

            const auto* layout =
                static_cast<const MotorLayoutBase*>(module);

            const uint8_t index = layoutOptionCount_++;

            std::snprintf(layoutNames_[index], sizeof(layoutNames_[index]), "%s", layout->name());

            std::snprintf(layoutLabels_[index], sizeof(layoutLabels_[index]), "%s", layout->displayName());

            layoutOptions_[index] =
                layoutLabels_[index];
        }
    }

    bool layoutOptionsChanged() const {
        auto* scheduler = Scheduler::instance();

        auto* root = scheduler
            ? scheduler->topOfType("MotorLayout")
            : nullptr;

        uint8_t index = 1;

        if (root) {
            for (uint8_t i = 0; i < root->childCount(); ++i) {
                auto* module = root->child(i);

                if (!isLayoutOption(module))
                    continue;

                if (index >= MaxLayoutOptions)
                    break;

                const auto* layout =
                    static_cast<const MotorLayoutBase*>(module);

                if (index >= layoutOptionCount_ ||
                    std::strcmp(layoutNames_[index], layout->name()) != 0 ||
                    std::strcmp(
                        layoutLabels_[index],
                        layout->displayName()) != 0)
                {
                    return true;
                }

                ++index;
            }
        }

        return index != layoutOptionCount_;
    }

    void syncLayoutSelection() {
        layoutSel_ = 0;

        for (uint8_t i = 1; i < layoutOptionCount_; ++i) {
            if (std::strcmp(layoutName_, layoutNames_[i]) == 0)
            {
                layoutSel_ = i;

                return;
            }
        }
    }

    bool isLayoutOption(MoonModule* module) const {
        return module &&
            module->role() == ModuleRole::MotorLayout &&
            (std::strcmp(module->typeName(), "LinearMotorLayout") == 0 ||
             std::strcmp(module->typeName(), "RotaryLayout") == 0) &&
            layoutAvailable(module->name());
    }

    // Configuration and axis state

    bool parseConfig() {
        if (stepPin < 0 || dirPin < 0) {
            setConfigErr("Step and direction pins must be configured");
            return false;
        }

        if (stepPin == dirPin) {
            setConfigErr("Step and direction pins must be different");
            return false;
        }

        return parsePhysicalSettings();
    }

    RotaryMotorLayout* rotaryMotorLayout() const {
        auto* layout = motorLayout();
        return layout && layout->rotary() ? static_cast<RotaryMotorLayout*>(layout) : nullptr;
    }

    double stepsPerUnit() const { return stepsPerMm_; }

    MotionResult moveAbsoluteDeg(double position, double speed, const MoonModule* owner = nullptr,
                                 const MotionProfile* profile = nullptr) {
        return rotaryMotorLayout() ? moveAbsoluteMm(position, speed, owner, profile) : MotionResult{};
    }

    MotionResult moveRelativeDeg(double distance, double speed, const MoonModule* owner = nullptr) {
        return rotaryMotorLayout() ? moveRelativeMm(distance, speed, owner) : MotionResult{};
    }

    double stepsPerMm() const {
        return stepsPerMm_;
    }

    bool ready() const {
        if (homePhase_ != HomePhase::Idle || !effectivelyEnabled() || !service_ || service_ != MotorService::instance() || motorId_ == InvalidMotorId)
        {
            return false;
        }

        const auto* layout = motorLayout();

        if (!layout ||
            !layout->effectivelyEnabled() ||
            !layout->valid() ||
            layout != registeredLayout() ||
            layout->directionInverted() != registeredConfig_.invertDirection ||
            !(layout->switchConfig() == registeredConfig_.switches) ||
            !layoutAvailable(layoutName_))
        {
            return false;
        }

        MotorStatus status{};

        MotorSwitchState switches{};
        return service_->getStatus(motorId_, status) && status.state != MotorState::Error && getSwitches(switches) && !(switches.minimum && switches.maximum);
    }

    bool getMotorStatus(MotorStatus& status) const {
        return service_ &&
            service_ == MotorService::instance() &&
            motorId_ != InvalidMotorId &&
            service_->getStatus(motorId_, status);
    }

    bool getSwitches(MotorSwitchState& state) const {
        state = {};
        return service_ && service_ == MotorService::instance() && service_->getSwitches(motorId_, state);
    }

    bool stationary() const {
        MotorStatus status{};

        return homePhase_ == HomePhase::Idle && getMotorStatus(status) &&
            status.state == MotorState::Idle;
    }

    bool referenced() const {
        const auto* layout = motorLayout();

        return layout && layout->positionValid();
    }

    /// Reconcile the service step count with the registered physical layout.
    void syncLayoutPosition(const MotorStatus& status) {
        const int64_t delta =
            static_cast<int64_t>(status.position) -
            lastServicePosition_;

        lastServicePosition_ = status.position;

        auto* layout = registeredLayout();

        if (!layout)
            return;

        if (status.lastCompletion.switchHit != MotorSwitch::None && status.lastCompletion.id != lastSwitchCompletion_) {
            lastSwitchCompletion_ = status.lastCompletion.id;
            layout->invalidatePosition();
            if (homePhase_ == HomePhase::Idle) setReferenceResult("Limit hit: reference lost");
        }
        if (status.state == MotorState::Error) {
            layout->invalidatePosition();

            return;
        }

        if (delta != 0) {
            if (!std::isfinite(registeredStepsPerMm_) || registeredStepsPerMm_ <= 0.0)
            {
                layout->invalidatePosition();

                return;
            }

            const double deltaMm =
                static_cast<double>(delta) /
                registeredStepsPerMm_;

            if (!layout->applyPositionDelta(deltaMm))
                return;
        }

        if (status.state == MotorState::Idle) {
            layout->checkpointPosition();
        }
    }

    /// Rebase only the service coordinate; preserve the physical angle and motion history.
    void rebaseRotaryPosition(MotorStatus& status) {
        constexpr int32_t threshold = 1 << 20;
        const auto* layout = registeredLayout();
        if (!layout || !layout->continuousRotation() || !layout->rotary() || !layout->positionValid() ||
            status.state != MotorState::Idle || (status.position > -threshold && status.position < threshold))
            return;

        if (!service_->rebaseIdlePosition(motorId_, status.position)) return;
        lastServicePosition_ = 0;
        status.position = 0;
        status.targetPosition = 0;
    }

    // Step-space commands

    bool setSpeed(uint32_t speed, const MoonModule* owner = nullptr) {
        if (!commandAllowed(owner)) return false;
        if (!ready())
            return false;

        if (speed == 0 || speed > maxSpeedSteps_)
            return false;

        return service_->setSpeed(motorId_, speed);
    }

    bool moveDelta( int8_t dir, uint32_t steps, uint32_t speed, const MoonModule* owner = nullptr) {
        if (!commandAllowed(owner)) return false;
        if (!ready()) return false;

        if (dir != -1 && dir != 1) return false;

        if (steps == 0 || speed == 0 || speed > maxSpeedSteps_) {
            return false;
        }

        MotorStatus status{};

        if (!service_->getStatus(motorId_, status)) {
            return false;
        }

        const int64_t target =
            static_cast<int64_t>(status.position) +
            static_cast<int64_t>(dir) * steps;

        if (target < INT32_MIN || target > INT32_MAX) {
            return false;
        }

        return service_->moveTo(motorId_, static_cast<int32_t>(target), speed);
    }

    bool run(int8_t dir, uint32_t speed, const MoonModule* owner = nullptr) {
        if (!commandAllowed(owner)) return false;
        if (!ready())
            return false;

        if (dir != -1 && dir != 1)
            return false;

        if (speed == 0 || speed > maxSpeedSteps_)
            return false;

        return service_->run(motorId_, dir, speed);
    }

    bool directionAllowed(int32_t delta) const {
        MotorSwitchState switches{};
        return getSwitches(switches) && !(switches.minimum && switches.maximum) &&
            !(delta < 0 && switches.minimum) && !(delta > 0 && switches.maximum);
    }

    // Physical-unit commands and preflight

    bool getMotionLimitsMm(double& minimum, double& maximum) const {
        const auto* layout = motorLayout();
        return ready() && layout && motionLimits(*layout, minimum, maximum);
    }

    /// Exact finite travel preflight, using the same rounding and limit handling as execution.
    bool plannedAbsoluteSteps(double positionMm, int32_t& delta, CoordinatedMotionPlanner::Axis& axis) {
        MotorStatus status{};
        auto* layout = layoutForMotion(status);
        MotionWarning warning{};
        if (!layout || !calculateMoveDelta(*layout, status, positionMm, delta, warning) || !delta || !directionAllowed(delta)) return false;
        const auto& c = registeredConfig_;
        // Current ESP32 backend frequency limits and default start speed.
        const uint32_t minimum = c.backendType == MotorBackendType::Rmt ? 32 : 16;
        axis = {static_cast<uint32_t>(std::abs(static_cast<int64_t>(delta))), minimum, c.maxSpeed,
                100, c.acceleration, c.deceleration, c.brakeAcceleration};
        return true;
    }

    bool canMoveAbsoluteMm(double positionMm, double speedMmPerSec) {
        MotorStatus status{};
        auto* layout = layoutForMotion(status);
        double minimum = 0, maximum = 0;
        uint32_t speed = 0;
        int32_t delta = 0;
        MotionWarning warning{};
        return layout && motionLimits(*layout, minimum, maximum) && positionMm >= minimum && positionMm <= maximum &&
            speedToSteps(speedMmPerSec, speed) && calculateMoveDelta(*layout, status, positionMm, delta, warning) && directionAllowed(delta);
    }

    bool canSetSpeedMm(double speedMmPerSec) const {
        uint32_t speed = 0;
        return ready() && speedToSteps(speedMmPerSec, speed);
    }

    MotionResult moveAbsoluteMm(double positionMm, double speedMmPerSec, const MoonModule* owner = nullptr, const MotionProfile* profile = nullptr) {
        if (!commandAllowed(owner)) return {};
        MotorStatus status{};

        auto* layout = layoutForMotion(status);

        if (!layout)
            return {};

        return moveToLayoutPosition(*layout, status, positionMm, speedMmPerSec, profile);
    }

    MotionResult moveRelativeMm( double distanceMm, double speedMmPerSec, const MoonModule* owner = nullptr) {
        if (!commandAllowed(owner)) return {};
        if (!std::isfinite(distanceMm))
            return {};

        MotorStatus status{};

        auto* layout = layoutForMotion(status);

        if (!layout)
            return {};

        return moveToLayoutPosition(*layout, status, layout->positionMm() + distanceMm, speedMmPerSec);
    }

    MotionResult runMm( int8_t direction, double speedMmPerSec, const MoonModule* owner = nullptr) {
        if (!commandAllowed(owner)) return {};
        if (direction != -1 && direction != 1)
            return {};

        MotorStatus status{};

        auto* layout = layoutForMotion(status);

        if (!layout || layout->continuousRotation())
            return {};

        double minimum = 0.0;
        double maximum = 0.0;

        if (!motionLimits(*layout, minimum, maximum))
            return {};

        const double current = layout->positionMm();

        const double boundary =
            direction > 0 ? maximum : minimum;

        const auto warning =
            direction > 0
                ? MotionWarning::PositiveEnd
                : MotionWarning::NegativeEnd;

        if ((boundary - current) * direction <= 0.0)
            return {true, false, warning};

        auto result = moveToLayoutPosition(*layout, status, boundary, speedMmPerSec);

        if (result)
            result.warning = warning;

        return result;
    }

    bool setSpeedMm( double speedMmPerSec, MotionId motionId = InvalidMotionId, const MoonModule* owner = nullptr) {
        if (!commandAllowed(owner)) return false;
        if (!ready())
            return false;

        uint32_t speed = 0;

        if (!speedToSteps(speedMmPerSec, speed))
            return false;

        MotorStatus status{};

        if (!getMotorStatus(status) || status.state != MotorState::Moving)
        {
            return false;
        }

        if (motionId != InvalidMotionId && status.activeMotionId != motionId) {
            return false;
        }

        return service_->setSpeed(motorId_, speed);
    }

    /// Assigned axes accept commands only through their claiming layer.
    bool commandAllowed(const MoonModule* owner) const {
        return (!owner || (owner->effectivelyEnabled() && owner->claimsMotorDriver(name()))) &&
            motorDriverAvailable(owner, name());
    }

    bool abortMotion() {
        MotorStatus status{};
        if (!getMotorStatus(status)) return false;
        if (homePhase_ != HomePhase::Idle) finishHoming("Homing aborted");
        if (status.state == MotorState::Idle) return true;
        const bool stopped = service_->abort(motorId_);
        if (auto* layout = registeredLayout()) layout->invalidatePosition();
        if (getMotorStatus(status)) updateMotionCompletion(status);
        return stopped;
    }

    bool stopMotion(MotionId motionId = InvalidMotionId) {
        MotorStatus status{};

        if (!getMotorStatus(status))
            return false;

        if (motionId != InvalidMotionId && status.activeMotionId != motionId)
        {
            return false;
        }

        if (homePhase_ != HomePhase::Idle) finishHoming("Homing stopped");
        return service_->stop(motorId_);
    }

    bool isMotionActive(MotionId motionId) const {
        if (motionId == InvalidMotionId)
            return false;

        MotorStatus status{};

        if (!getMotorStatus(status))
            return false;

        return status.activeMotionId == motionId &&
            (status.state == MotorState::Moving || status.state == MotorState::Stopping);
    }

    bool getMotionCompletion(MotionId motionId, MotionCompletionMm& result) {
        result = MotionCompletionMm{};

        if (motionId == InvalidMotionId)
            return false;

        MotorStatus status{};

        if (!getMotorStatus(status))
            return false;

        syncLayoutPosition(status);

        updateMotionCompletion(status);

        if (lastMotionCompletion_.motionId != motionId)
            return false;

        result = lastMotionCompletion_;

        return true;
    }

protected:

    // Physical layout reference and derived selector storage.
    static constexpr uint8_t MaxLayoutOptions = 17;

    char layoutName_[kNameLen] = "";

    uint8_t layoutSel_ = 0;
    uint8_t layoutOptionCount_ = 1;

    char layoutNames_[MaxLayoutOptions][kNameLen]{};
    char layoutLabels_[MaxLayoutOptions][48]{};

    const char* layoutOptions_[MaxLayoutOptions]{};

    // Manual reference controls and result.
    char referencePositionText_[24] = "0.000";

    char referenceResult_[64] = "";

    // Registered service handle.
    MotorService* service_ = nullptr;

    MotorId motorId_ = InvalidMotorId;

    // Status messages owned by configuration validation.
    const char* configErr_ = nullptr;

    const char* configWarn_ = nullptr;

    // Configuration status

    void setConfigErr(const char* err) {
        configErr_ = err;
        setStatus(err, Severity::Error);
    }

    void clearConfigErr() {
        if (configErr_) {
            if (status() == configErr_) clearStatus();
            configErr_ = nullptr;
        }
    }

    void setConfigWarn(const char* warn) {
        if (warn) {
            configWarn_ = warn;
            setStatus(warn, Severity::Warning);
        } else if (configWarn_) {
            if (status() == configWarn_) clearStatus();
            configWarn_ = nullptr;
        }
    }

private:

    enum class HomePhase : uint8_t { Idle, Search, VerifyHit, Backoff, VerifyRelease, Approach, VerifyFinal };
    HomePhase homePhase_ = HomePhase::Idle;
    MotorSwitch homeSwitch_ = MotorSwitch::None;
    MotionId homeMotionId_ = InvalidMotionId, lastSwitchCompletion_ = InvalidMotionId;
    uint8_t homeDirection_ = 0;
    inline static const char* const homeDirectionOptions_[] = {"Negative", "Positive"};
    char homePositionText_[24] = "auto", homeSearchText_[24] = "auto", homeBackoffText_[24] = "2";
    char homeFastText_[16] = "10", homeSlowText_[16] = "5";
    int8_t homeDir_ = -1;
    uint32_t homeSearchSteps_ = 0, homeBackoffSteps_ = 0, homeFastSteps_ = 0, homeSlowSteps_ = 0;
    double homePosition_ = 0;
    uint32_t homePhaseMs_ = 0, homeStableMs_ = 0;
    bool homeStableSample_ = false;

    void finishHoming(const char* message) {
        if (homePhase_ != HomePhase::Idle && service_) service_->endHoming(motorId_);
        homePhase_ = HomePhase::Idle;
        homeMotionId_ = InvalidMotionId;
        setReferenceResult(message);
    }

    void verifyHome(HomePhase phase) {
        homePhase_ = phase;
        homePhaseMs_ = homeStableMs_ = platform::millis();
        homeStableSample_ = false;
    }

    bool homeLeg(HomePhase phase, int8_t direction, uint32_t steps, uint32_t speed, MotorSwitch stopAt) {
        MotorStatus status{};
        if (!getMotorStatus(status) || status.state != MotorState::Idle) return false;
        const int64_t target = int64_t(status.position) + int64_t(direction) * steps;
        if (target < INT32_MIN || target > INT32_MAX || !service_->homeMove(motorId_, int32_t(target), speed, stopAt, homeMotionId_)) return false;
        homePhase_ = phase;
        homePhaseMs_ = platform::millis();
        setReferenceResult(phase == HomePhase::Search ? "Homing: search" : phase == HomePhase::Backoff ? "Homing: backoff" : "Homing: approach");
        return true;
    }

    bool homingConfigCurrent(const MotorLayoutBase& layout) const {
        uint32_t microsteps = 0, fullSteps = 0, maxSpeed = 0, acceleration = 0;
        double physicalSpeed = 0, physicalAcceleration = 0;
        if (stepPin != registeredConfig_.stepPin || dirPin != registeredConfig_.dirPin ||
            !parseUnsigned(microstepsText, microsteps) || microsteps > 256 || (microsteps & (microsteps - 1)) ||
            !parseUnsigned(fullStepsText, fullSteps) || !parsePositiveDouble(maxSpeedText, physicalSpeed) ||
            !parsePositiveDouble(accelerationText, physicalAcceleration)) return false;
        const double calibration = double(fullSteps) * microsteps / layout.unitsPerTurn();
        return std::isfinite(calibration) && calibration == registeredStepsPerMm_ &&
            toUnsignedSteps(physicalSpeed * calibration, maxSpeed) && maxSpeed == registeredConfig_.maxSpeed &&
            toUnsignedSteps(physicalAcceleration * calibration, acceleration) && acceleration == registeredConfig_.acceleration;
    }

    void startHoming() {
        // First implementation deliberately requires exclusive manual ownership.
        if (homePhase_ != HomePhase::Idle) return;
        if (!commandAllowed(nullptr)) { setReferenceResult("Unassign driver before homing"); return; }
        auto* layout = layoutForReferencing();
        if (!layout) return;
        if (!homingConfigCurrent(*layout)) { setReferenceResult("Prepare pending"); return; }
        homeDir_ = homeDirection_ == 0 ? -1 : 1;
        homeSwitch_ = layout->continuousRotation() ? MotorSwitch::Index : homeDir_ < 0 ? MotorSwitch::Minimum : MotorSwitch::Maximum;
        MotorSwitchState switches{};
        if (registeredConfig_.switches.pin(homeSwitch_) < 0 || !getSwitches(switches) || (switches.minimum && switches.maximum)) {
            setReferenceResult("Home switch unavailable"); return;
        }
        double search = layout->defaultHomeSearch(), backoff = 0, fast = 0, slow = 0;
        homePosition_ = layout->defaultHomePosition(homeDir_);
        if ((std::strcmp(homeSearchText_, "auto") && !parsePositiveDouble(homeSearchText_, search)) ||
            (std::strcmp(homePositionText_, "auto") && !parseFiniteDouble(homePositionText_, homePosition_)) ||
            !layout->allowsReference(homePosition_) || !parsePositiveDouble(homeBackoffText_, backoff) || backoff >= search ||
            !parsePositiveDouble(homeFastText_, fast) || !parsePositiveDouble(homeSlowText_, slow) || slow >= fast ||
            !toUnsignedSteps(search * registeredStepsPerMm_, homeSearchSteps_) ||
            !toUnsignedSteps(backoff * registeredStepsPerMm_, homeBackoffSteps_) || homeBackoffSteps_ > uint32_t(INT32_MAX / 2) ||
            homeSearchSteps_ > uint32_t(INT32_MAX) || !toUnsignedSteps(fast * registeredStepsPerMm_, homeFastSteps_) ||
            !toUnsignedSteps(slow * registeredStepsPerMm_, homeSlowSteps_) || homeFastSteps_ > maxSpeedSteps_ ||
            homeSlowSteps_ < (backendType() == MotorBackendType::Rmt ? 32u : 16u)) {
            setReferenceResult("Invalid homing settings"); return;
        }
        MotorStatus status{};
        if (!getMotorStatus(status) || !service_->beginHoming(motorId_)) { setReferenceResult("Homing unavailable"); return; }
        homePhase_ = HomePhase::VerifyHit;
        layout->invalidatePosition();
        if (!service_->rebaseIdlePosition(motorId_, status.position)) { finishHoming("Homing rebase failed"); return; }
        lastServicePosition_ = 0;
        if (switches.active(homeSwitch_)) {
            verifyHome(HomePhase::VerifyHit);
            setReferenceResult("Homing: verify switch");
        } else if (!homeLeg(HomePhase::Search, homeDir_, homeSearchSteps_, homeFastSteps_, homeSwitch_)) {
            finishHoming("Homing search rejected");
        }
    }

    void updateHoming(const MotorStatus& status) {
        if (homePhase_ == HomePhase::Idle) return;
        const uint32_t now = platform::millis();
        if (status.state == MotorState::Error) { finishHoming("Homing motor fault"); return; }
        if (homePhase_ == HomePhase::Search || homePhase_ == HomePhase::Backoff || homePhase_ == HomePhase::Approach) {
            if (status.state != MotorState::Idle) {
                if (uint32_t(now - homePhaseMs_) >= 120000) {
                    service_->abort(motorId_); finishHoming("Homing timeout");
                }
                return;
            }
            const auto& completion = status.lastCompletion;
            if (completion.id != homeMotionId_) { finishHoming("Homing motion lost"); return; }
            if (homePhase_ == HomePhase::Backoff) {
                if (completion.reason != MotionCompletion::Completed) { finishHoming("Homing backoff failed"); return; }
                verifyHome(HomePhase::VerifyRelease);
            } else {
                if (completion.reason != MotionCompletion::Aborted || completion.switchHit != homeSwitch_) {
                    finishHoming("Home switch not reached"); return;
                }
                verifyHome(homePhase_ == HomePhase::Search ? HomePhase::VerifyHit : HomePhase::VerifyFinal);
            }
            return;
        }
        MotorSwitchState switches{};
        if (!getSwitches(switches) || (switches.minimum && switches.maximum)) { finishHoming("Homing switch fault"); return; }
        const bool desired = homePhase_ != HomePhase::VerifyRelease;
        if (switches.active(homeSwitch_) != desired) homeStableSample_ = false;
        else if (!homeStableSample_) { homeStableSample_ = true; homeStableMs_ = now; }
        if (uint32_t(now - homePhaseMs_) >= 500) { finishHoming("Home switch not stable"); return; }
        if (!homeStableSample_ || uint32_t(now - homeStableMs_) < 30) return;
        if (homePhase_ == HomePhase::VerifyHit) {
            if (!homeLeg(HomePhase::Backoff, -homeDir_, homeBackoffSteps_, homeSlowSteps_, MotorSwitch::None)) finishHoming("Homing backoff rejected");
        } else if (homePhase_ == HomePhase::VerifyRelease) {
            if (!homeLeg(HomePhase::Approach, homeDir_, homeBackoffSteps_ * 2, homeSlowSteps_, homeSwitch_)) finishHoming("Homing approach rejected");
        } else if (auto* layout = registeredLayout(); layout && layout->referencePosition(homePosition_)) {
            finishHoming("Homing complete");
        } else finishHoming("Homing reference failed");
    }

    // Derived kinematic association, never a second persisted reference.
    char kinematicLayoutText_[kNameLen] = "None";

    // Physical-unit motion tracking and last completion snapshot.
    MotionId trackedMotionId_ = InvalidMotionId;

    MotionWarning trackedMotionWarning_ =
        MotionWarning::None;

    double trackedTargetPositionMm_ = 0.0;

    MotionCompletionMm lastMotionCompletion_{};

    // Concrete drivers select the step-generation backend.
    virtual MotorBackendType backendType() const = 0;

    // Reserve a small step margin inside the configured soft limits.
    static constexpr uint32_t softLimitMarginSteps_ = 2;

    // Backend and configuration conversion

    bool requestedSpeed(uint32_t& speed) const {
        return toUnsignedSteps(speedMmPerSec_ * stepsPerMm_, speed) &&
            speed <= maxSpeedSteps_;
    }

    bool requestedTarget(int32_t& target) const {
        return stepsPerMm_ > 0.0 &&
            toSignedSteps(targetPositionMm_ * stepsPerMm_, target);
    }

    bool parsePhysicalSettings() {
        uint32_t microsteps = 0;
        uint32_t fullSteps = 0;
        double maxSpeedMmPerSec = 0.0;
        double accelerationMmPerSec2 = 0.0;

        // Resolve and validate the mandatory layout.

        const auto* layout = motorLayout();

        if (!layout) {
            setConfigErr("Select a motor layout");
            return false;
        }

        if (!layoutAvailable(layoutName_)) {
            setConfigErr("Motor layout already assigned");
            return false;
        }

        if (!layout->effectivelyEnabled() || !layout->valid()) {
            setConfigErr("Invalid motor layout");
            return false;
        }

        // Validate physical motor settings.

        if (!parseUnsigned(microstepsText, microsteps) || microsteps > 256 || (microsteps & (microsteps - 1)) != 0)
        {
            setConfigErr("Microsteps must be a power of two from 1 to 256");

            return false;
        }

        if (!parseUnsigned(fullStepsText, fullSteps)) {
            setConfigErr("Invalid full steps per revolution");
            return false;
        }

        if (!parsePositiveDouble(maxSpeedText, maxSpeedMmPerSec)) {
            setConfigErr("Invalid maximum speed");
            return false;
        }

        if (!parsePositiveDouble(accelerationText, accelerationMmPerSec2)) {
            setConfigErr("Invalid acceleration");
            return false;
        }

        // Calculate motor calibration using layout geometry.

        std::snprintf(unitsText_, sizeof(unitsText_), "%s", layout->rotary() ? "deg, deg/s, deg/s2" : "mm, mm/s, mm/s2");
        const double mmPerRevolution = layout->unitsPerTurn();

        const double stepsPerRevolution =
            static_cast<double>(fullSteps) * microsteps;

        const double stepsPerMm =
            stepsPerRevolution / mmPerRevolution;

        if (!std::isfinite(stepsPerMm) || stepsPerMm <= 0.0) {
            setConfigErr("Invalid motor steps per mm");
            return false;
        }

        // Convert physical units to MotorService units.

        uint32_t maxSpeedSteps = 0;
        uint32_t accelerationSteps = 0;

        if (!toUnsignedSteps(maxSpeedMmPerSec * stepsPerMm, maxSpeedSteps)) {
            setConfigErr("Maximum speed is out of range");
            return false;
        }

        if (!toUnsignedSteps(accelerationMmPerSec2 * stepsPerMm, accelerationSteps)) {
            setConfigErr("Acceleration is out of range");
            return false;
        }

        // Publish converted values only after all validation succeeds.

        stepsPerMm_ = stepsPerMm;
        maxSpeedSteps_ = maxSpeedSteps;
        accelerationSteps_ = accelerationSteps;

        return true;
    }

    static bool parsePositiveDouble( const char* text, double& value) {
        double parsed = 0.0;

        if (!parseFiniteDouble(text, parsed) || parsed <= 0.0)
        {
            return false;
        }

        value = parsed;

        return true;
    }

    static bool parseFiniteDouble( const char* text, double& value) {
        if (!text || !*text)
            return false;

        errno = 0;

        char* end = nullptr;

        const double parsed =
            std::strtod(text, &end);

        if (errno == ERANGE || end == text || *end != '\0' || !std::isfinite(parsed))
        {
            return false;
        }

        value = parsed;

        return true;
    }

    static bool parseUnsigned(const char* text, uint32_t& value) {
        if (!text || !*text || *text == '-') return false;

        errno = 0;
        char* end = nullptr;
        const unsigned long parsed = std::strtoul(text, &end, 10);

        if (errno == ERANGE || end == text || *end != '\0' ||
            parsed == 0 ||
            parsed > std::numeric_limits<uint32_t>::max()) {
            return false;
        }

        value = static_cast<uint32_t>(parsed);
        return true;
    }

    static bool toUnsignedSteps(double value, uint32_t& result) {
        if (!std::isfinite(value) || value <= 0.0 ||
            value > static_cast<double>(
                std::numeric_limits<uint32_t>::max())) {
            return false;
        }

        const double rounded = std::round(value);

        if (rounded < 1.0 || rounded > static_cast<double>(std::numeric_limits<uint32_t>::max())) {
            return false;
        }

        result = static_cast<uint32_t>(rounded);
        return true;
    }

    static bool toSignedSteps(double value, int32_t& result) {
        if (!std::isfinite(value)) return false;

        const double rounded = std::round(value);

        if (rounded < static_cast<double>(
                          std::numeric_limits<int32_t>::min()) ||
            rounded > static_cast<double>(
                          std::numeric_limits<int32_t>::max())) {
            return false;
        }

        result = static_cast<int32_t>(rounded);
        return true;
    }

    bool speedToSteps(double speedMmPerSec, uint32_t& speed) const
    {
        return toUnsignedSteps(speedMmPerSec * registeredStepsPerMm_, speed) &&
            speed <= maxSpeedSteps_;
    }

    // Position referencing

    void setReferenceResult(const char* result) {
        if (std::strcmp(referenceResult_, result) == 0)
            return;

        std::snprintf(referenceResult_, sizeof(referenceResult_), "%s", result);

        notifyValuesChanged();
    }

    MotorLayoutBase* layoutForReferencing() {
        if (!ready()) {
            setReferenceResult("Motor not ready");

            return nullptr;
        }

        MotorStatus status{};

        if (!getMotorStatus(status)) {
            setReferenceResult("Motor status unavailable");

            return nullptr;
        }

        if (status.state != MotorState::Idle) {
            setReferenceResult("Motor must be stationary");

            return nullptr;
        }

        // Consume any remaining service position delta
        // before modifying the physical coordinate.

        syncLayoutPosition(status);

        return motorLayout();
    }

    void setManualReference() {
        auto* layout = layoutForReferencing();

        if (!layout)
            return;

        double position = 0.0;

        if (!parseFiniteDouble(referencePositionText_, position))
        {
            setReferenceResult("Invalid reference position");

            return;
        }

        if (!layout->allowsReference(position))
        {
            setReferenceResult("Reference outside physical travel");

            return;
        }

        if (!layout->referencePosition(position)) {
            setReferenceResult("Failed to set reference");

            return;
        }

        setReferenceResult("Position referenced");
    }

    void confirmRestoredReference() {
        auto* layout = layoutForReferencing();

        if (!layout)
            return;

        if (layout->positionState() != PositionState::Restored)
        {
            setReferenceResult("No restored position to confirm");

            return;
        }

        const double position =
            layout->positionMm();

        if (!layout->allowsReference(position))
        {
            setReferenceResult("Restored position outside travel");

            return;
        }

        if (!layout->referencePosition(position)) {
            setReferenceResult("Failed to confirm reference");

            return;
        }

        setReferenceResult("Restored position confirmed");
    }

    void clearPositionReference() {
        auto* layout = layoutForReferencing();

        if (!layout)
            return;

        layout->invalidatePosition();

        setReferenceResult("Position reference invalidated");
    }

    // Motion validation and completion

    MotorLayoutBase* layoutForMotion(MotorStatus& status) {
        if (!ready() || !getMotorStatus(status) || status.state != MotorState::Idle)
        {
            return nullptr;
        }

        syncLayoutPosition(status);

        updateMotionCompletion(status);
        rebaseRotaryPosition(status);

        auto* layout = motorLayout();

        return layout && layout->positionValid()
            ? layout
            : nullptr;
    }

    bool motionLimits( const MotorLayoutBase& layout, double& minimum, double& maximum) const {
        if (!std::isfinite(registeredStepsPerMm_) || registeredStepsPerMm_ <= 0.0)
        {
            return false;
        }

        if (layout.continuousRotation()) {
            minimum = -std::numeric_limits<double>::max() / 4.0;
            maximum = -minimum;
            return true;
        }

        const double margin =
            static_cast<double>(softLimitMarginSteps_) /
            registeredStepsPerMm_;

        minimum = layout.minPosition() + margin;
        maximum = layout.maxPosition() - margin;

        return std::isfinite(minimum) &&
            std::isfinite(maximum) &&
            minimum < maximum;
    }

    MotionWarning limitMotionTarget(double current, double minimum, double maximum, double& target) const {
        if (target > current && target >= maximum) {
            target = current >= maximum
                ? current
                : maximum;

            return MotionWarning::PositiveEnd;
        }

        if (target < current && target <= minimum) {
            target = current <= minimum
                ? current
                : minimum;

            return MotionWarning::NegativeEnd;
        }

        return MotionWarning::None;
    }

    bool calculateMoveDelta(const MotorLayoutBase& layout, const MotorStatus& status, double positionMm,
                            int32_t& deltaSteps, MotionWarning& warning) const {
        double minimum = 0, maximum = 0;
        const double current = layout.positionMm();
        if (!std::isfinite(positionMm) || !std::isfinite(current) || !motionLimits(layout, minimum, maximum)) return false;
        warning = limitMotionTarget(current, minimum, maximum, positionMm);
        if (!toSignedSteps((positionMm - current) * registeredStepsPerMm_, deltaSteps)) return false;
        const double actualTarget = current + static_cast<double>(deltaSteps) / registeredStepsPerMm_;
        if (deltaSteps > 0 && actualTarget > maximum) {
            --deltaSteps;
            warning = MotionWarning::PositiveEnd;
        } else if (deltaSteps < 0 && actualTarget < minimum) {
            ++deltaSteps;
            warning = MotionWarning::NegativeEnd;
        }
        const int64_t target = static_cast<int64_t>(status.position) + deltaSteps;
        return target >= INT32_MIN && target <= INT32_MAX;
    }

    MotionResult moveToLayoutPosition(const MotorLayoutBase& layout, const MotorStatus& status, double positionMm,
                                      double speedMmPerSec, const MotionProfile* profile = nullptr) {
        uint32_t speed = 0;
        int32_t deltaSteps = 0;
        MotionWarning warning{};
        if (!speedToSteps(speedMmPerSec, speed) || !calculateMoveDelta(layout, status, positionMm, deltaSteps, warning)) return {};
        if (!deltaSteps) return {true, false, warning};
        const double current = layout.positionMm();
        const int64_t target = static_cast<int64_t>(status.position) + deltaSteps;

        MotionId motionId = InvalidMotionId;

        if (!service_->moveTo(motorId_, static_cast<int32_t>(target), speed, &motionId, profile))
        {
            return {};
        }

        trackedMotionId_ = motionId;

        trackedMotionWarning_ = warning;

        trackedTargetPositionMm_ =
            current +
            static_cast<double>(deltaSteps) /
            registeredStepsPerMm_;

        return {
            true,
            true,
            warning,
            motionId
        };
    }

    /// Translate the tracked service completion into physical units.
    void updateMotionCompletion( const MotorStatus& status) {
        if (trackedMotionId_ == InvalidMotionId)
            return;

        const auto& completion =
            status.lastCompletion;

        if (completion.id != trackedMotionId_)
            return;

        lastMotionCompletion_ = MotionCompletionMm{};

        lastMotionCompletion_.motionId =
            completion.id;

        lastMotionCompletion_.reason =
            completion.reason;

        lastMotionCompletion_.targetPositionMm =
            trackedTargetPositionMm_;

        if (std::isfinite(registeredStepsPerMm_) && registeredStepsPerMm_ > 0.0)
        {
            const int64_t errorSteps =
                static_cast<int64_t>(completion.finalPosition) -
                completion.targetPosition;

            lastMotionCompletion_.finalPositionMm =
                trackedTargetPositionMm_ +
                static_cast<double>(errorSteps) /
                registeredStepsPerMm_;

            const auto* layout = registeredLayout();

            lastMotionCompletion_.positionValid =
                layout &&
                layout->positionValid() &&
                completion.reason != MotionCompletion::Fault &&
                completion.reason != MotionCompletion::Aborted;
        }

        if (completion.reason == MotionCompletion::Completed)
        {
            lastMotionCompletion_.warning =
                trackedMotionWarning_;
        }

        trackedMotionId_ = InvalidMotionId;

        trackedMotionWarning_ = MotionWarning::None;

        trackedTargetPositionMm_ = 0.0;
    }

    // Kinematic association display

    void updateKinematicLayoutDisplay() {
        const auto* layout = kinematicLayout();
        const char* text = layout ? layout->name() : "None";
        if (std::strcmp(kinematicLayoutText_, text) == 0) return;
        std::snprintf(kinematicLayoutText_, sizeof(kinematicLayoutText_), "%s", text);
        notifyValuesChanged();
    }

};

} // namespace mm
