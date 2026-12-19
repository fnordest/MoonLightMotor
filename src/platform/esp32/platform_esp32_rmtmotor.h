#pragma once

#include "core/services/MotorService.h"

namespace mm {

class Esp32RmtMotorBackend final : public MotorBackend {

    public:

    bool init(const MotorConfig& config, void*& outHandle) override;

    bool move(void* handle, int32_t steps, uint32_t stepsPerSecond) override;

    bool moveProfile(void* handle, int32_t steps, uint32_t speed, const MotionProfile& profile) override;

    bool run(void* handle, int8_t dir, uint32_t stepsPerSecond) override;
    
    bool stop(void* handle) override;
    bool abort(void* handle) override;

    bool poll(void* handle, int32_t& completedSteps, bool& busy) override;

    void deinit(void* handle) override;

    bool setSpeed(void* handle, uint32_t stepsPerSecond) override;

    private:

    bool beginMotion(void* handle, int8_t dir, uint32_t steps, uint32_t speed, bool continuous, const MotionProfile* profile = nullptr);
};

} // namespace mm