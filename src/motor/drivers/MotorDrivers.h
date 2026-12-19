#pragma once

#include "core/module/MoonModule.h"
#include "motor/util/MotorMutationGuard.h"
#include "motor/layers/MotorEffectsLayer.h"

namespace mm {
class MotorEffects;

class MotorDrivers : public MoonModule {
public:
    bool allowsMutation(const MoonModule&, const char* control) const override {
        return motorMutationAllowed(control);
    }


    /// Which child roles the "+ add" picker offers under Drivers, so it is not buried under every generic system module.
    
    const char* acceptsChildRoles() const override {
        return "motordriver";
    }

    void release() override {
        MoonModule::release();
    }
    
    /// Pin one Layer directly, for a rig built outside an Effects container.
    void setLayer(MotorLayer* motorlayer) {
        motoreffects_ = nullptr;  // explicit pin overrides container resolution
        motorlayer_ = motorlayer;
    }


private:

    MotorEffects* motoreffects_ = nullptr;  // bound container; layer_ re-resolved from it at prepareTree
    MotorLayer* motorlayer_ = nullptr;


};

} // namespace mm