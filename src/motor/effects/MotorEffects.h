#pragma once

#include "core/module/MoonModule.h"
#include "motor/util/MotorMutationGuard.h"

namespace mm {

class MotorEffects : public MoonModule {
public:
    bool allowsMutation(const MoonModule&, const char* control) const override {
        return motorMutationAllowed(control);
    }

    const char* acceptsChildRoles() const override {
        return "motorlayer";
    }
};

} // namespace mm