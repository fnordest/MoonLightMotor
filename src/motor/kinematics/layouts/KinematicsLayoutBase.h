#pragma once

#include "core/module/MoonModule.h"

namespace mm {

/// Base for shared multi-axis geometry, separate from a physical axis reference.
/// Concrete controllers check compatibility before using a specific transform.
class KinematicsLayoutBase : public MoonModule {
public:

    ModuleRole role() const MM_NONBLOCKING override {
        return ModuleRole::KinematicsLayout;
    }

    void defineControls() override {
        controls_.addText("displayName", displayName_, sizeof(displayName_));

        MoonModule::defineControls();
    }

    const char* displayName() const {
        return displayName_[0]
            ? displayName_
            : name();
    }

    virtual uint8_t axisCount() const { return 2; }

    virtual bool valid() const = 0;

private:

    char displayName_[48] = "";
};

} // namespace mm
