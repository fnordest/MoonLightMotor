#pragma once

#include "motor/kinematics/layouts/KinematicsLayoutBase.h"

namespace mm {

// Motor-domain interface; does not depend on MotorDriverBase.
class KinematicsLayerBase : public MoonModule {
public:
    ModuleRole role() const MM_NONBLOCKING final {
        return ModuleRole::KinematicsLayer;
    }

    virtual KinematicsLayoutBase* kinematicLayout() const = 0;
};

} // namespace mm
