#pragma once

#include "core/module/MoonModule.h"
#include "motor/kinematics/layers/KinematicsLayer.h"

namespace mm {

/// Common controller access to the parent layer, its assigned axes and geometry.
class KinematicsBase : public MoonModule {
public:

    ModuleRole role() const MM_NONBLOCKING override {
        return ModuleRole::Kinematics;
    }

    KinematicsLayer* kinematicsLayer() const {
        auto* p = parent();

        if (!p || p->role() != ModuleRole::KinematicsLayer)
        {
            return nullptr;
        }

        return static_cast<KinematicsLayer*>(p);
    }

    MotorDriverBase* motorDriver(uint8_t axis) const
    {
        auto* layer = kinematicsLayer();

        return layer
            ? layer->motorDriver(axis)
            : nullptr;
    }

    KinematicsLayoutBase* assignedKinematicLayout() const {
        auto* layer = kinematicsLayer();
        return layer ? layer->kinematicLayout() : nullptr;
    }

    bool ready() const {
        const auto* layer = kinematicsLayer();

        const auto* layout = assignedKinematicLayout();

        return layout && layout->effectivelyEnabled() && layout->valid() &&
            effectivelyEnabled() &&
            layer &&
            layer->ready() &&
            layer->referenced();
    }

    bool stopMotion() {
        auto* layer = kinematicsLayer();

        return layer && layer->stopMotion();
    }
};

} // namespace mm
