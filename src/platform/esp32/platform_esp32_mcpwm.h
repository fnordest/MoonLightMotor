#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "core/services/MotorService.h"
#include "driver/pulse_cnt.h"

namespace mm {

class McpwmStepEngine {
public:

    static constexpr uint32_t ResolutionHz = 1000000;
    static constexpr uint32_t StepHighUs = 5;
    static constexpr uint32_t MinSpeed = 16;
    static constexpr uint32_t MaxSpeed = 10000;

    McpwmStepEngine() = default;
    ~McpwmStepEngine();

    McpwmStepEngine(const McpwmStepEngine&) = delete;

    McpwmStepEngine& operator=(
        const McpwmStepEngine&) = delete;

    bool attach(int8_t stepPin, int8_t dirPin, bool invertDirection = false);
    void detach();

    bool run(int8_t direction, uint32_t speed);
    bool stop();
    bool setSpeed(uint32_t speed);

    bool service();

    bool readSteps(uint32_t& steps) const;

    bool busy() const {
        return active_ || starting_;
    }

    bool starting() const {
        return starting_;
    }

private:

    bool allocate(int groupId);
    bool releaseResources();

    bool allocateCounter();
    bool releaseCounter();

    static uint32_t periodForSpeed(uint32_t speed);

    gpio_num_t stepPin_ = GPIO_NUM_NC;
    gpio_num_t dirPin_ = GPIO_NUM_NC;
    bool invertDirection_ = false;

    mcpwm_timer_handle_t timer_ = nullptr;
    mcpwm_oper_handle_t operator_ = nullptr;
    mcpwm_cmpr_handle_t comparator_ = nullptr;
    mcpwm_gen_handle_t generator_ = nullptr;

    pcnt_unit_handle_t counter_ = nullptr;
    pcnt_channel_handle_t counterChannel_ = nullptr;

    bool counterEnabled_ = false;
    bool counterStarted_ = false;

    bool enabled_ = false;
    bool started_ = false;
    bool active_ = false;
    bool starting_ = false;

    int64_t startReadyAtUs_ = 0;

    uint32_t periodTicks_ = 1000;
};





class Esp32McpwmMotorBackend : public MotorBackend {
public:
    bool init(const MotorConfig& config,
              void*& outHandle) override;

    bool move(void* handle,
              int32_t steps,
              uint32_t speed) override;

    bool moveProfile(void* handle, int32_t steps, uint32_t speed, const MotionProfile& profile) override;

    bool run(void* handle,
             int8_t direction,
             uint32_t speed) override;

    bool stop(void* handle) override;
    bool abort(void* handle) override;

    bool poll(void* handle,
              int32_t& completedSteps,
              bool& busy) override;

    bool setSpeed(void* handle,
                  uint32_t speed) override;

    void deinit(void* handle) override;
};

} // namespace mm