#pragma once

#include "motor/kinematics/KinematicsLayerBase.h"
#include "motor/drivers/MotorDriverBase.h"
#include "motor/util/MotorReference.h"

#include <cstring>
#include <cstdio>

namespace mm {

/// Owns the axis assignments and shared kinematic layout for a controller.
/// Names are persisted; selection indices and option arrays are derived UI state.
/// Driver claims are exclusive across motor effects and kinematics. Readiness
/// is checked separately from discovery so unconfigured axes can be assigned.
class KinematicsLayer : public KinematicsLayerBase {
public:

    static constexpr uint8_t MaxAxes = 3;

    uint8_t axisCount() const {
        const auto* layout = kinematicLayout();
        return layout && layout->axisCount() == 3 ? 3 : 2;
    }
    static constexpr uint8_t MaxDrivers = 16;

    static constexpr uint8_t MaxLayouts = 16;

    // Module lifecycle and controls

    const char* acceptsChildRoles() const override {
        return "kinematics";
    }

    void defineControls() override {
        rebuildDriverOptions(0);
        rebuildDriverOptions(1);
        if (axisCount() == 3) rebuildDriverOptions(2);
        definedAxisCount_ = axisCount();

        defineAxisControls(0, "masterDriverName", "masterDriver");

        defineAxisControls(1, "slaveDriverName", "slaveDriver");
        // Persist the third assignment even when the selected layout uses two axes.
        const uint8_t thirdName = controls_.count();
        controls_.addText("thirdDriverName", axes_[2].name, sizeof(axes_[2].name));
        controls_.setHidden(thirdName, true);
        if (axisCount() == 3)
            controls_.addSelect("thirdDriver", axes_[2].selection, axes_[2].options, axes_[2].optionCount);

        const uint8_t hiddenControl = controls_.count();
        controls_.addText("layoutName", layoutName_, sizeof(layoutName_));
        controls_.setHidden(hiddenControl, true);
        controls_.addSelect("layout", layoutSelection_, layoutOptions_, layoutOptionCount_);

        controls_.addButton("stop");
        controls_.setLive(controls_.count() - 1);

        controls_.addReadOnly("masterPositionMm", axes_[0].positionText, sizeof(axes_[0].positionText));

        controls_.addReadOnly("slavePositionMm", axes_[1].positionText, sizeof(axes_[1].positionText));

        if (axisCount() == 3) controls_.addReadOnly("thirdPosition", axes_[2].positionText, sizeof(axes_[2].positionText));

        controls_.addReadOnly("status", statusText_, sizeof(statusText_));

        MoonModule::defineControls();
    }

    void setup() override {
        MoonModule::setup();

        rebuildLayoutOptions();
        rebuildControls();

        syncSelections();

        updateStatus();
    }

    void tick20ms() MM_NONBLOCKING override {
        MoonModule::tick20ms();

        updateStatus();
    }

    void tick1s() MM_NONBLOCKING override {
        MoonModule::tick1s();

        if (definedAxisCount_ != axisCount() || driverOptionsChanged(0) || driverOptionsChanged(1) ||
            (axisCount() == 3 && driverOptionsChanged(2)) || layoutOptionsChanged())
        {
            rebuildLayoutOptions();
            rebuildControls();

            syncSelections();

            notifyValuesChanged();
        }

        updateStatus();
    }

    void onModuleRenamed(const char* from, const char* to) override {
        bool changed = false;
        if (std::strcmp(layoutName_, from) == 0) {
            std::snprintf(layoutName_, sizeof(layoutName_), "%s", to);
            changed = true;
        }
        for (auto& axis : axes_) {
            if (std::strcmp(axis.name, from) != 0) continue;
            std::snprintf(axis.name, sizeof(axis.name), "%s", to);
            changed = true;
        }
        if (changed) markDirty();
    }

    void onControlChanged(const char* name) override
    {
        if (name) {
            if (std::strcmp(name, "masterDriver") == 0) {
                selectDriver(0);

            } else if (std::strcmp(name, "slaveDriver") == 0)
            {
                selectDriver(1);

            } else if (std::strcmp(name, "thirdDriver") == 0 && axisCount() == 3) {
                selectDriver(2);

            } else if (std::strcmp(name, "layout") == 0) {
                selectLayout();

            } else if (std::strcmp(name, "stop") == 0) {
                // Stop controllers as well as pulses: a program may be between moves.
                for (uint8_t i = 0; i < childCount(); ++i) {
                    auto* controller = child(i);
                    if (controller->role() == ModuleRole::Kinematics && controller->effectivelyEnabled())
                        controller->onControlChanged("stop");
                }
                stopMotion();
            }
        }

        MoonModule::onControlChanged(name);
    }

    // Axis ownership and lookup

    const char* driverName(uint8_t axis) const {
        return axis < axisCount()
            ? axes_[axis].name
            : "";
    }

    bool claimsMotorDriver(const char* name) const override
    {
        if (!name || !*name)
            return false;

        for (uint8_t i = 0; i < axisCount(); ++i) {
            if (std::strcmp(axes_[i].name, name) == 0)
                return true;
        }

        return false;
    }

    bool driverAvailable(uint8_t axis, const char* name) const
    {
        if (axis >= axisCount() || !motorDriverAvailable(this, name))
        {
            return false;
        }

        for (uint8_t i = 0; i < axisCount(); ++i) {
            if (i != axis && std::strcmp(axes_[i].name, name) == 0)
            {
                return false;
            }
        }

        return true;
    }

    MotorDriverBase* motorDriver(uint8_t axis) const
    {
        if (axis >= axisCount())
            return nullptr;

        auto* scheduler = Scheduler::instance();

        if (!scheduler)
            return nullptr;

        return static_cast<MotorDriverBase*>(
            findMotorModule(
                scheduler->topOfType("MotorDrivers"),
                axes_[axis].name,
                ModuleRole::MotorDriver));
    }

    MotorDriverBase* activeDriver(uint8_t axis) const
    {
        if (!effectivelyEnabled() || axis >= axisCount() || !driverAvailable(axis, axes_[axis].name))
        {
            return nullptr;
        }

        auto* driver = motorDriver(axis);

        return driver && driver->ready()
            ? driver
            : nullptr;
    }

    // Shared layout and axis state

    KinematicsLayoutBase* kinematicLayout() const override {
        return static_cast<KinematicsLayoutBase*>(
            findMotorModule(layoutRoot(), layoutName_,
                            ModuleRole::KinematicsLayout));
    }

    bool ready() const {
        for (uint8_t i = 0; i < axisCount(); ++i) {
            if (!activeDriver(i))
                return false;
        }

        return true;
    }

    bool referenced() const {
        for (uint8_t i = 0; i < axisCount(); ++i) {
            const auto* driver = activeDriver(i);

            if (!driver || !driver->referenced())
                return false;
        }

        return true;
    }

    bool stationary() const {
        for (uint8_t i = 0; i < axisCount(); ++i) {
            const auto* driver = activeDriver(i);

            if (!driver || !driver->stationary())
                return false;
        }

        return true;
    }

    bool stopMotion() {
        if (!effectivelyEnabled())
            return false;

        bool success = true;
        bool found = false;

        for (uint8_t i = 0; i < axisCount(); ++i) {
            auto* driver = motorDriver(i);

            if (!driver || !driverAvailable(i, axes_[i].name))
            {
                continue;
            }

            found = true;

            if (!driver->stopMotion())
                success = false;
        }

        return found && success;
    }

private:

    // Persisted shared layout name and cached selector options.
    char layoutName_[kNameLen] = "";
    uint8_t layoutSelection_ = 0;
    uint8_t layoutOptionCount_ = 1;
    char layoutNames_[MaxLayouts + 1][kNameLen]{};
    const char* layoutOptions_[MaxLayouts + 1] = {"None"};

    // Per-axis driver reference, selector cache and position display.
    struct Axis {
        char name[kNameLen] = "";

        uint8_t selection = 0;

        uint8_t optionCount = 1;

        char names[MaxDrivers + 1][kNameLen]{};

        const char* options[MaxDrivers + 1]{};

        char positionText[24] = "--";
    };

    Axis axes_[MaxAxes]{};
    uint8_t definedAxisCount_ = 0;

    // Layer readiness display.
    char statusText_[48] = "No drivers selected";

    // Layout selection

    MoonModule* layoutRoot() const {
        auto* scheduler = Scheduler::instance();
        return scheduler ? scheduler->topOfType("MotorLayout") : nullptr;
    }

    bool selectableLayout(const MoonModule* module) const {
        return module &&
            module->role() == ModuleRole::KinematicsLayout;
    }

    void rebuildLayoutOptions() {
        layoutOptionCount_ = 1;
        auto* root = layoutRoot();
        if (!root) return;
        for (uint8_t i = 0; i < root->childCount(); ++i) {
            auto* module = root->child(i);
            if (!selectableLayout(module)) continue;
            if (layoutOptionCount_ > MaxLayouts) break;
            const uint8_t option = layoutOptionCount_++;
            std::snprintf(layoutNames_[option], kNameLen, "%s", module->name());
            layoutOptions_[option] = layoutNames_[option];
        }
    }

    bool layoutOptionsChanged() const {
        auto* root = layoutRoot();
        uint8_t option = 1;
        if (root) {
            for (uint8_t i = 0; i < root->childCount(); ++i) {
                auto* module = root->child(i);
                if (!selectableLayout(module)) continue;
                if (option > MaxLayouts) break;
                if (option >= layoutOptionCount_ || std::strcmp(layoutNames_[option], module->name()) != 0)
                    return true;
                ++option;
            }
        }
        return option != layoutOptionCount_;
    }

    void syncLayoutSelection() {
        layoutSelection_ = 0;
        for (uint8_t i = 1; i < layoutOptionCount_; ++i) {
            if (std::strcmp(layoutName_, layoutNames_[i]) == 0) {
                layoutSelection_ = i;
                break;
            }
        }
    }

    void selectLayout() {
        for (uint8_t i = 0; i < axisCount(); ++i) {
            auto* driver = motorDriver(i);
            MotorStatus status{};
            if (driver && (!driver->getMotorStatus(status) ||
                status.state == MotorState::Moving ||
                status.state == MotorState::Stopping)) {
                syncLayoutSelection();
                notifyValuesChanged();
                return;
            }
        }
        if (layoutSelection_ == 0) {
            layoutName_[0] = '\0';
        } else if (layoutSelection_ < layoutOptionCount_) {
            const char* selected = layoutNames_[layoutSelection_];
            auto* module = findMotorModule(layoutRoot(), selected, ModuleRole::KinematicsLayout);
            if (selectableLayout(module))
                std::memmove(layoutName_, selected, sizeof(layoutName_));
        }
        rebuildControls();
        syncSelections();
        updateStatus();
        notifyValuesChanged();
    }

    // Driver selection

    MoonModule* driverRoot() const {
        auto* scheduler = Scheduler::instance();

        return scheduler
            ? scheduler->topOfType("MotorDrivers")
            : nullptr;
    }

    bool selectableDriver(uint8_t axis, MoonModule* module) const
    {
        return module &&
            module->role() == ModuleRole::MotorDriver &&
            driverAvailable(axis, module->name());
    }

    void rebuildDriverOptions(uint8_t index) {
        auto& axis = axes_[index];

        axis.optionCount = 1;

        axis.names[0][0] = '\0';

        axis.options[0] = "None";

        auto* root = driverRoot();

        if (!root)
            return;

        for (uint8_t i = 0; i < root->childCount(); ++i) {
            auto* module = root->child(i);

            if (!selectableDriver(index, module))
                continue;

            if (axis.optionCount > MaxDrivers)
                break;

            const uint8_t option =
                axis.optionCount++;

            std::snprintf(axis.names[option], kNameLen, "%s", module->name());

            axis.options[option] =
                axis.names[option];
        }
    }

    bool driverOptionsChanged(uint8_t index) const
    {
        const auto& axis = axes_[index];

        auto* root = driverRoot();

        uint8_t option = 1;

        if (root) {
            for (uint8_t i = 0; i < root->childCount(); ++i)
            {
                auto* module = root->child(i);

                if (!selectableDriver(index, module))
                    continue;

                if (option > MaxDrivers)
                    break;

                if (option >= axis.optionCount || std::strcmp(axis.names[option], module->name()) != 0)
                {
                    return true;
                }

                ++option;
            }
        }

        return option != axis.optionCount;
    }

    void defineAxisControls(uint8_t index, const char* nameControl, const char* selectControl)
    {
        auto& axis = axes_[index];

        const uint8_t hiddenControl =
            controls_.count();

        controls_.addText(nameControl, axis.name, sizeof(axis.name));

        controls_.setHidden(hiddenControl, true);

        controls_.addSelect(selectControl, axis.selection, axis.options, axis.optionCount);
    }

    void syncSelections() {
        syncLayoutSelection();

        for (auto& axis : axes_) {
            axis.selection = 0;

            for (uint8_t i = 1; i < axis.optionCount; ++i)
            {
                if (std::strcmp(axis.name, axis.names[i]) == 0)
                {
                    axis.selection = i;

                    break;
                }
            }
        }
    }

    void selectDriver(uint8_t index) {
        auto& axis = axes_[index];

        // Do not reassign axes while an existing
        // assigned motor is moving.
        for (uint8_t i = 0; i < axisCount(); ++i) {
            auto* driver = motorDriver(i);

            MotorStatus status{};

            if (driver &&
                driver->getMotorStatus(status) &&
                (status.state == MotorState::Moving ||
                status.state == MotorState::Stopping))
            {
                syncSelections();

                notifyValuesChanged();

                return;
            }
        }

        if (axis.selection == 0) {
            axis.name[0] = '\0';

        } else if (axis.selection < axis.optionCount) {
            const char* selected =
                axis.names[axis.selection];

            if (driverAvailable(index, selected)) {
                std::memmove(axis.name, selected, sizeof(axis.name));
            }
        }

        rebuildControls();

        syncSelections();

        updateStatus();

        notifyValuesChanged();
    }

    // Status publication

    void updateStatus() {
        bool changed = false;

        for (uint8_t i = 0; i < axisCount(); ++i) {
            auto& axis = axes_[i];

            char position[24] = "--";

            const auto* driver = motorDriver(i);

            const auto* layout = driver
                ? driver->motorLayout()
                : nullptr;

            if (layout && layout->positionState() != PositionState::Unknown)
            {
                std::snprintf(position, sizeof(position), "%.3f", layout->positionMm());
            }

            if (std::strcmp(axis.positionText, position) != 0)
            {
                std::snprintf(axis.positionText, sizeof(axis.positionText), "%s", position);

                changed = true;
            }
        }

        const char* status = "Ready";

        bool assigned = true;
        for (uint8_t i = 0; i < axisCount(); ++i) assigned = assigned && axes_[i].name[0];
        if (!assigned)
        {
            status = "Select all drivers";

        } else if (!ready()) {
            status = "Drivers unavailable";

        } else if (!kinematicLayout() || !kinematicLayout()->effectivelyEnabled() || !kinematicLayout()->valid()) {
            status = "Select valid kinematic layout";

        } else if (!referenced()) {
            status = "Position reference required";

        } else if (!stationary()) {
            status = "Moving";
        }

        if (std::strcmp(statusText_, status) != 0) {
            std::snprintf(statusText_, sizeof(statusText_), "%s", status);

            changed = true;
        }

        if (changed)
            notifyValuesChanged();
    }

};

} // namespace mm
