#pragma once

#include "core/module/MoonModule.h"
#include "motor/util/MotorMutationGuard.h"

namespace mm {

class Kinematics : public MoonModule {
public:
    bool allowsMutation(const MoonModule&, const char* control) const override {
        return motorMutationAllowed(control);
    }


    const char* tags() const override {
        return "⚙️";
    }

    const char* acceptsChildRoles() const override {
        return "kinematicslayer";
    }
};

} // namespace mm