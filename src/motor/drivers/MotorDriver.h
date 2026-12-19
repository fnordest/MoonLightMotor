#pragma once

#include "motor/drivers/MotorDriverBase.h"

namespace mm {

class MotorDriver : public MotorDriverBase {

protected:

    MotorBackendType backendType() const override {
        return MotorBackendType::Rmt;
    }

};
}