#pragma once

#include "core/module/MoonModule.h"

namespace mm {

class KinematicsLayouts : public MoonModule { 
public:

    const char* acceptsChildRoles() const override {
        return "kinematicslayout";
    }
};

} // namespace mm