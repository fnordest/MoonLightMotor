#include "platform_esp32_mcpwm.h"
#include "core/services/MotionPlanner.h"

#include <algorithm>
#include <cmath>
#include <new>
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "soc/soc_caps.h"
#include "esp_timer.h"

namespace mm {

namespace {
    constexpr char Tag[] = "McpwmStepEngine";
}

McpwmStepEngine::~McpwmStepEngine() {
    detach();
}

uint32_t McpwmStepEngine::periodForSpeed(uint32_t speed){

    if (speed < MinSpeed || speed > MaxSpeed)
        return 0;

    return (ResolutionHz + speed / 2) / speed;
}

bool McpwmStepEngine::allocate(int groupId) {

    mcpwm_timer_config_t timerConfig{};
    timerConfig.group_id = groupId;
    timerConfig.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
    timerConfig.resolution_hz = ResolutionHz;
    timerConfig.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
    timerConfig.period_ticks = 1000;
    timerConfig.flags.update_period_on_empty = true;
    periodTicks_ = timerConfig.period_ticks;

    if (mcpwm_new_timer(
            &timerConfig, &timer_) != ESP_OK)
        return false;

    mcpwm_operator_config_t operatorConfig{};
    operatorConfig.group_id = groupId;

    if (mcpwm_new_operator(
            &operatorConfig, &operator_) != ESP_OK)
        return false;

    if (mcpwm_operator_connect_timer(
            operator_, timer_) != ESP_OK)
        return false;

    mcpwm_comparator_config_t comparatorConfig{};

    if (mcpwm_new_comparator(
            operator_,
            &comparatorConfig,
            &comparator_) != ESP_OK)
        return false;

    if (mcpwm_comparator_set_compare_value(
            comparator_, StepHighUs) != ESP_OK)
        return false;

    mcpwm_generator_config_t generatorConfig{};
    generatorConfig.gen_gpio_num = stepPin_;

    if (mcpwm_new_generator(
            operator_,
            &generatorConfig,
            &generator_) != ESP_OK)
        return false;

    // Keep STEP low while configuring the generator.
    if (mcpwm_generator_set_force_level(
            generator_, 0, true) != ESP_OK)
        return false;

    // Rising edge at the beginning of each period.
    if (mcpwm_generator_set_action_on_timer_event(
            generator_,
            MCPWM_GEN_TIMER_EVENT_ACTION(
                MCPWM_TIMER_DIRECTION_UP,
                MCPWM_TIMER_EVENT_EMPTY,
                MCPWM_GEN_ACTION_HIGH)) != ESP_OK)
        return false;

    // Falling edge after StepHighUs ticks.
    if (mcpwm_generator_set_action_on_compare_event(
            generator_,
            MCPWM_GEN_COMPARE_EVENT_ACTION(
                MCPWM_TIMER_DIRECTION_UP,
                comparator_,
                MCPWM_GEN_ACTION_LOW)) != ESP_OK)
        return false;

    if (mcpwm_timer_enable(timer_) != ESP_OK)
        return false;

    enabled_ = true;

    if (mcpwm_timer_start_stop(
            timer_,
            MCPWM_TIMER_START_NO_STOP) != ESP_OK)
        return false;

    started_ = true;

    return true;
}

bool McpwmStepEngine::allocateCounter() {

    constexpr int HighLimit = 32767;
    constexpr int LowLimit = -32768;

    pcnt_unit_config_t unitConfig{};

    unitConfig.high_limit = HighLimit;
    unitConfig.low_limit = LowLimit;
    unitConfig.flags.accum_count = true;

    if (pcnt_new_unit(
            &unitConfig, &counter_) != ESP_OK)
        return false;

    pcnt_chan_config_t channelConfig{};

    channelConfig.edge_gpio_num = stepPin_;
    channelConfig.level_gpio_num = -1;

    if (pcnt_new_channel(
            counter_,
            &channelConfig,
            &counterChannel_) != ESP_OK)
        return false;

    // Count rising STEP edges only.
    if (pcnt_channel_set_edge_action(
            counterChannel_,
            PCNT_CHANNEL_EDGE_ACTION_INCREASE,
            PCNT_CHANNEL_EDGE_ACTION_HOLD) != ESP_OK)
        return false;

    if (pcnt_channel_set_level_action(
            counterChannel_,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP) != ESP_OK)
        return false;

    if (pcnt_unit_add_watch_point(
            counter_, HighLimit) != ESP_OK)
        return false;

    if (pcnt_unit_add_watch_point(
            counter_, LowLimit) != ESP_OK)
        return false;

    if (pcnt_unit_enable(counter_) != ESP_OK)
        return false;

    counterEnabled_ = true;

    if (pcnt_unit_clear_count(counter_) != ESP_OK)
        return false;

    if (pcnt_unit_start(counter_) != ESP_OK)
        return false;

    counterStarted_ = true;

    return true;
}

bool McpwmStepEngine::releaseCounter() {

    if (counterStarted_) {

        if (pcnt_unit_stop(counter_) != ESP_OK)
            return false;

        counterStarted_ = false;
    }

    if (counterEnabled_) {

        if (pcnt_unit_disable(counter_) != ESP_OK)
            return false;

        counterEnabled_ = false;
    }

    if (counterChannel_) {

        if (pcnt_del_channel(
                counterChannel_) != ESP_OK)
            return false;

        counterChannel_ = nullptr;
    }

    if (counter_) {

        if (pcnt_del_unit(counter_) != ESP_OK)
            return false;

        counter_ = nullptr;
    }

    return true;
}

bool McpwmStepEngine::readSteps(uint32_t& steps) const {

    steps = 0;

    if (!counter_)
        return false;

    int count = 0;

    if (pcnt_unit_get_count(
            counter_, &count) != ESP_OK)
        return false;

    if (count < 0)
        return false;

    steps = static_cast<uint32_t>(count);

    return true;
}

bool McpwmStepEngine::attach(int8_t stepPin, int8_t dirPin, bool invertDirection) {
    if (timer_ || operator_ || generator_)
        return false;

    if (!GPIO_IS_VALID_OUTPUT_GPIO(stepPin) ||
        !GPIO_IS_VALID_OUTPUT_GPIO(dirPin) ||
        stepPin == dirPin)
        return false;

    stepPin_ = static_cast<gpio_num_t>(stepPin);
    dirPin_ = static_cast<gpio_num_t>(dirPin);
    invertDirection_ = invertDirection;

    gpio_config_t config{};
    config.pin_bit_mask =
        (1ULL << stepPin) | (1ULL << dirPin);

    config.mode = GPIO_MODE_OUTPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;

    if (gpio_config(&config) != ESP_OK)
        return false;

    if (gpio_set_level(stepPin_, 0) != ESP_OK ||
        gpio_set_level(dirPin_, motorDirectionLevel(-1, invertDirection_)) != ESP_OK)
        return false;

    constexpr int GroupCount = 2; // ESP32-S3

    for (int group = 0; group < GroupCount; ++group)
    {
        if (allocate(group)) {

            if (!allocateCounter()) {

                ESP_LOGE(Tag, "PCNT allocation failed");

                detach();

                return false;
            }

            // Enable the STEP input path without
            // disconnecting the peripheral output.
            if (gpio_input_enable(stepPin_) != ESP_OK) {

                detach();

                return false;
            }

            ESP_LOGI(Tag,
                "Motor attached: STEP=%d DIR=%d group=%d",
                stepPin_, dirPin_, group);

            return true;
        }

        if (!releaseResources())
            return false;
    }

    ESP_LOGE(Tag, "MCPWM allocation failed");

    return false;
}

bool McpwmStepEngine::run(int8_t direction, uint32_t speed) {

    if (!started_ || busy() || !counter_)
        return false;

    if (direction != -1 && direction != 1)
        return false;

    const uint32_t period = periodForSpeed(speed);

    if (period == 0)
        return false;

    if (gpio_set_level(
            dirPin_, motorDirectionLevel(direction, invertDirection_)) != ESP_OK)
        return false;

    if (pcnt_unit_clear_count(counter_) != ESP_OK)
        return false;

    if (mcpwm_timer_set_period(
            timer_, period) != ESP_OK)
        return false;

    // Wait for the previous hardware period
    // to finish and the new period to load.
    startReadyAtUs_ =
        esp_timer_get_time() + periodTicks_ + 5;

    periodTicks_ = period;

    starting_ = true;

    return true;
}

bool McpwmStepEngine::setSpeed(uint32_t speed) {

    if (!active_)
        return false;

    const uint32_t period = periodForSpeed(speed);

    if (period == 0)
        return false;

    if (period == periodTicks_)
        return true;

    if (mcpwm_timer_set_period(
            timer_, period) != ESP_OK)
        return false;

    periodTicks_ = period;

    return true;
}

bool McpwmStepEngine::stop() {

    if (!busy())
        return false;

    if (mcpwm_generator_set_force_level(
            generator_, 0, true) != ESP_OK)
        return false;

    starting_ = false;
    active_ = false;

    return true;
}

bool McpwmStepEngine::releaseResources() {

    if (generator_) {
        if (mcpwm_generator_set_force_level(
                generator_, 0, true) != ESP_OK)
            return false;
    }

    active_ = false;

    if (started_) {
        if (mcpwm_timer_start_stop(
                timer_,
                MCPWM_TIMER_STOP_EMPTY) != ESP_OK)
            return false;

        // Allow the longest possible period to finish.
        esp_rom_delay_us(62505);

        started_ = false;
    }

    if (enabled_) {
        if (mcpwm_timer_disable(timer_) != ESP_OK)
            return false;

        enabled_ = false;
    }

    if (generator_) {
        if (mcpwm_del_generator(generator_) != ESP_OK)
            return false;

        generator_ = nullptr;
    }

    if (comparator_) {
        if (mcpwm_del_comparator(comparator_) != ESP_OK)
            return false;

        comparator_ = nullptr;
    }

    if (operator_) {
        if (mcpwm_del_operator(operator_) != ESP_OK)
            return false;

        operator_ = nullptr;
    }

    if (timer_) {
        if (mcpwm_del_timer(timer_) != ESP_OK)
            return false;

        timer_ = nullptr;
    }

    return true;
}

void McpwmStepEngine::detach() {

    if (busy()) {
        if (!stop()) {
            ESP_LOGE(Tag, "STEP stop failed");
            return;
        }
    }

    if (!releaseCounter()) {
        ESP_LOGE(Tag, "PCNT release failed");
        return;
    }

    if (!releaseResources()) {
        ESP_LOGE(Tag, "MCPWM release failed");
        return;
    }

    if (stepPin_ != GPIO_NUM_NC) {

        gpio_reset_pin(stepPin_);
        stepPin_ = GPIO_NUM_NC;
    }

    if (dirPin_ != GPIO_NUM_NC) {

        gpio_reset_pin(dirPin_);
        dirPin_ = GPIO_NUM_NC;
    }
}

bool McpwmStepEngine::service() {

    if (!starting_)
        return true;

    if (esp_timer_get_time() < startReadyAtUs_)
        return true;

    if (mcpwm_generator_set_force_level(
            generator_, -1, true) != ESP_OK)
        return false;

    starting_ = false;
    active_ = true;

    return true;
}



namespace {

struct BackendHandle {

    McpwmStepEngine engine;

    MotionPlanner planner;
    MotionConfig motionConfig{};

    uint32_t maxSpeed = 0;

    uint32_t reportedSteps = 0;
    uint32_t appliedSpeed = 0;

    uint32_t targetSteps = 0;    // NEW

    int8_t direction = 1;

    bool motionActive = false;
    bool continuous = false;    // NEW
};

bool validSpeed(const BackendHandle* handle, uint32_t speed) {

    return handle &&
           speed >= McpwmStepEngine::MinSpeed &&
           speed <= handle->maxSpeed;
}

uint32_t speedFromSample(const BackendHandle& handle, const MotionSample& sample) {

    const double speed =
        std::sqrt(
            static_cast<double>(sample.speedSquared));

    const double limited = std::clamp(
        speed,
        static_cast<double>(McpwmStepEngine::MinSpeed),
        static_cast<double>(handle.maxSpeed));

    return static_cast<uint32_t>(limited + 0.5);
}

bool failMotion(BackendHandle& handle) {

    if (handle.engine.busy())
        handle.engine.stop();

    handle.motionActive = false;

    return false;
}

bool beginMotion(BackendHandle& h, int8_t direction, uint32_t steps, uint32_t speed, bool continuous, const MotionProfile* profile = nullptr) {
    if (!validSpeed(&h, speed))
        return false;

    if (direction != -1 && direction != 1)
        return false;

    if (h.motionActive || h.engine.busy())
        return false;

    if (!continuous && steps == 0)
        return false;

    MotionConfig config = h.motionConfig;
    config.cruiseSpeed = speed;
    if (profile) {
        if (profile->startSpeed) config.startSpeed = profile->startSpeed;
        if (profile->acceleration) config.acceleration = profile->acceleration;
        if (profile->deceleration) config.deceleration = profile->deceleration;
        if (profile->brakeAcceleration) config.brakeAcceleration = profile->brakeAcceleration;
        config.pendulum = profile->pendulum;
    }

    // Initialize the appropriate motion profile.
    const bool accepted =
        continuous
            ? h.planner.beginContinuous(config)
            : h.planner.begin(steps, config);

    if (!accepted)
        return false;

    // Obtain the initial speed from MotionPlanner.
    const MotionSample sample =
        h.planner.sample(0);

    if (sample.complete)
        return false;

    const uint32_t startSpeed =
        speedFromSample(h, sample);

    // Start the hardware pulse generator.
    // engine.run() also resets the PCNT counter.
    if (!h.engine.run(direction, startSpeed))
        return false;

    h.direction = direction;
    h.reportedSteps = 0;
    h.appliedSpeed = startSpeed;

    h.targetSteps = steps;
    h.continuous = continuous;

    h.motionActive = true;

    return true;
}

}

bool Esp32McpwmMotorBackend::init(const MotorConfig& config, void*& outHandle) {

    outHandle = nullptr;

    if (config.maxSpeed < McpwmStepEngine::MinSpeed ||
        config.maxSpeed > McpwmStepEngine::MaxSpeed ||
        config.acceleration == 0 ||
        config.deceleration == 0 ||
        config.brakeAcceleration == 0)
        return false;

    auto* handle =
        new (std::nothrow) BackendHandle{};

    if (!handle)
        return false;

    if (!handle->engine.attach(
            config.stepPin, config.dirPin, config.invertDirection))
    {
        delete handle;
        return false;
    }

    handle->maxSpeed = config.maxSpeed;

    handle->motionConfig.startSpeed = 100;

    handle->motionConfig.acceleration =
        config.acceleration;

    handle->motionConfig.deceleration =
        config.deceleration;

    handle->motionConfig.brakeAcceleration =
        config.brakeAcceleration;

    outHandle = handle;

    return true;
}

bool Esp32McpwmMotorBackend::move(void* handle, int32_t steps, uint32_t speed) {
    return moveProfile(handle, steps, speed, MotionProfile{});
}

bool Esp32McpwmMotorBackend::moveProfile(void* handle, int32_t steps, uint32_t speed, const MotionProfile& profile) {

    auto* h = static_cast<BackendHandle*>(handle);

    if (!h || steps == 0)
        return false;

    const int8_t direction =
        steps < 0 ? -1 : 1;

    const uint32_t distance =
        static_cast<uint32_t>(
            steps < 0
                ? -static_cast<int64_t>(steps)
                : steps
        );

    return beginMotion(
        *h,
        direction,
        distance,
        speed,
        false, &profile
    );
}

bool Esp32McpwmMotorBackend::run(void* handle, int8_t direction, uint32_t speed) {

    auto* h = static_cast<BackendHandle*>(handle);

    if (!h)
        return false;

    return beginMotion(
        *h,
        direction,
        0,
        speed,
        true
    );
}

bool Esp32McpwmMotorBackend::stop(void* handle) {

    auto* h = static_cast<BackendHandle*>(handle);

    if (!h || !h->motionActive)
        return false;

    if (h->engine.starting()) {

        if (!h->engine.stop())
            return false;

        h->motionActive = false;

        return true;
    }

    h->planner.requestStop();

    return true;
}

bool Esp32McpwmMotorBackend::setSpeed(void* handle, uint32_t speed) {

    auto* h = static_cast<BackendHandle*>(handle);

    if (!validSpeed(h, speed) ||
        !h->motionActive)
        return false;

    if (h->planner.isStopping())
        return false;

    return h->planner.setCruiseSpeed(speed);
}

bool Esp32McpwmMotorBackend::abort(void* handle) {
    auto* h = static_cast<BackendHandle*>(handle);
    if (!h) return false;
    if (h->engine.busy() && !h->engine.stop()) return false;
    h->motionActive = false;
    return true;
}

bool Esp32McpwmMotorBackend::poll(void* handle, int32_t& completedSteps, bool& busy) {

    completedSteps = 0;
    busy = false;

    auto* h = static_cast<BackendHandle*>(handle);

    if (!h)
        return false;

    if (!h->motionActive)
        return true;

    if (!h->engine.service())
        return failMotion(*h);

    if (h->engine.starting()) {

        busy = true;

        return true;
    }

    uint32_t stepIndex = 0;

    if (!h->engine.readSteps(stepIndex))
        return failMotion(*h);

    // Detect an unexpected counter reset or
    // an inconsistent counter reading.
    if (stepIndex < h->reportedSteps)
        return failMotion(*h);

    const MotionSample sample =
        h->planner.sample(stepIndex);

    if (sample.complete) {

        if (!h->engine.stop())
            return failMotion(*h);

        // Include pulses generated between the
        // previous counter read and stopping.
        if (!h->engine.readSteps(stepIndex))
            return failMotion(*h);



        h->motionActive = false;

        if (!h->continuous) {

            const int64_t error =
                static_cast<int64_t>(stepIndex) -
                h->planner.plannedSteps();

            ESP_LOGI(
                "MCPWM",
                "Move complete: target=%lu actual=%lu error=%lld",
                static_cast<unsigned long>(
                    h->planner.plannedSteps()),
                static_cast<unsigned long>(stepIndex),
                static_cast<long long>(error)
            );
        }

    }
    else {

        const uint32_t speed =
            speedFromSample(*h, sample);

        if (speed != h->appliedSpeed) {

            if (!h->engine.setSpeed(speed))
                return failMotion(*h);

            h->appliedSpeed = speed;
        }
    }

    if (stepIndex < h->reportedSteps)
        return failMotion(*h);

    const uint32_t delta =
        stepIndex - h->reportedSteps;

    if (delta >
        static_cast<uint32_t>(
            std::numeric_limits<int32_t>::max()))
        return failMotion(*h);

    completedSteps =
        static_cast<int32_t>(delta) *
        h->direction;

    h->reportedSteps = stepIndex;

    busy = h->motionActive;

    return true;
}

void Esp32McpwmMotorBackend::deinit(void* handle) {

    auto* h = static_cast<BackendHandle*>(handle);

    if (!h)
        return;

    // Resource destruction must not wait
    // for the normal braking profile.
    if (h->engine.busy())
        h->engine.stop();

    delete h;
}


} // namespace mm