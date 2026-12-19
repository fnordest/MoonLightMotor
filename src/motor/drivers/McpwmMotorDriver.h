#pragma once

#include "MotorDriverBase.h"

namespace mm {

class McpwmMotorDriver : public MotorDriverBase {
protected:
    MotorBackendType backendType() const override {
        return MotorBackendType::Mcpwm;
    }
};

} // namespace mm