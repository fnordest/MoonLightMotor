
#include "platform_esp32_rmtmotor.h"
#include "core/services/MotionPlanner.h"
#include <algorithm>

#include <cstdint>
#include <cmath>
#include <new>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include <limits>


namespace mm {

    namespace {
    
    constexpr uint32_t RmtResolutionHz = 1'000'000;
    constexpr uint32_t StepHighUs = 5;

    constexpr uint32_t MinSpeed = 32;
    constexpr uint32_t MaxSpeed = 50'000;

    constexpr uint32_t DefaultStartSpeed = 100;
    constexpr uint32_t DefaultAcceleration = 1000;
    constexpr uint32_t DefaultDeceleration = 1000;

    inline uint32_t IRAM_ATTR integerSqrt32(uint32_t x) {

        uint32_t result = 0;
        uint32_t bit = 1u << 30;

        while (bit > x) {
            bit >>= 2;
        }

        while (bit != 0) {
            if (x >= result + bit) {
                x -= result + bit;
                result = (result >> 1) + bit;
            } else {
                result >>= 1;
            }

            bit >>= 2;
        }

        return result;
    }

    // Calculate v² = baseSpeed² + 2 * acceleration * steps,
    // saturating at maxSpeed² to prevent overflow.
    inline uint32_t IRAM_ATTR rampSpeedSquared(uint32_t baseSpeed, uint32_t acceleration, uint32_t steps, uint32_t maxSpeedSquared) {
        const uint32_t baseSquared = baseSpeed * baseSpeed;

        if (baseSquared >= maxSpeedSquared) {
            return maxSpeedSquared;
        }

        if (acceleration == 0) {
            return baseSquared;
        }

        const uint32_t perStep = acceleration * 2;
        const uint32_t headroom = maxSpeedSquared - baseSquared;
        const uint32_t maxSteps = headroom / perStep;

        if (steps > maxSteps) {
            return maxSpeedSquared;
        }

        return baseSquared + steps * perStep;
    }


    struct TxPayload {
        uint32_t steps = 0;
    };

    struct MotionMove {
        int32_t steps = 0;
        uint32_t speed = 0;
    };

    struct MotorHandle {
        gpio_num_t stepGpio = GPIO_NUM_NC;
        gpio_num_t dirGpio = GPIO_NUM_NC;

        rmt_channel_handle_t channel = nullptr;
        rmt_encoder_handle_t encoder = nullptr;

        TxPayload txPayload{};

        uint32_t speed = 0;
        uint32_t periodTicks = 0;
        uint32_t totalSteps = 0;

        // Logical motion direction; the electrical DIR level is selected separately.
        int32_t directionSign = 1;
        bool invertDirection = false;

        int64_t directionReadyAtUs = 0;

        // Shared between application task and RMT ISR callbacks.
        portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

        uint32_t stopRequested = 0;
        uint32_t txDone = 0;
        uint32_t completedSteps = 0;

        // Owned exclusively by the RMT encoder callback during a transaction.
        bool stopPhaseActive = false;
        uint32_t stopStartIndex = 0;
        uint32_t stopStartSpeedSquared = 0;
        uint32_t stopSteps = 0;

        uint32_t reportedSteps = 0;
        int64_t txStartedAtUs = 0;

        bool enabled = false;
        bool txActive = false;
        bool motionActive = false;

        uint32_t startSpeed = DefaultStartSpeed;
        uint32_t acceleration = DefaultAcceleration;
        uint32_t deceleration = DefaultDeceleration;
        uint32_t brakeAcceleration = DefaultDeceleration;

        MotionPlanner planner;

        MotionConfig motionConfig{};

        pcnt_unit_handle_t counter = nullptr;
        pcnt_channel_handle_t counterChannel = nullptr;

        bool counterEnabled = false;
        bool counterStarted = false;

    };



    MotorHandle* stateFrom(void* handle) {
        return static_cast<MotorHandle*>(handle);
    }

    bool validGpio(int8_t pin) {
        return pin >= 0 &&
            GPIO_IS_VALID_OUTPUT_GPIO(static_cast<gpio_num_t>(pin));
    }

    uint32_t getProfileSpeedSquared(const MotorHandle& state, uint32_t stepIndex, uint32_t totalSteps) {

        const uint32_t maxSpeedSquared = state.speed * state.speed;

        const uint32_t startSpeed =
            std::min(state.startSpeed, state.speed);

        const uint32_t stepsRemaining = totalSteps - stepIndex;

        const uint32_t accelerationSquared =
            rampSpeedSquared(
                startSpeed,
                state.acceleration,
                stepIndex,
                maxSpeedSquared);

        const uint32_t decelerationSquared =
            rampSpeedSquared(
                0,
                state.deceleration,
                stepsRemaining,
                maxSpeedSquared);

        return std::min(accelerationSquared, decelerationSquared);
    }

    size_t RMT_ENCODER_FUNC_ATTR encodeStepStream(const void* data, size_t dataSize,
        size_t symbolsWritten, size_t symbolsFree, rmt_symbol_word_t* symbols, bool* done, void* arg) {

        auto* state = static_cast<MotorHandle*>(arg);
        const auto* payload = static_cast<const TxPayload*>(data);

        *done = false;

        if (!state || !payload || dataSize != sizeof(TxPayload)) {
            *done = true;
            return 0;
        }

        if (symbolsFree == 0) {
            return 0;
        }

        if (symbolsWritten >= payload->steps ||
            symbolsWritten > UINT32_MAX) {
            *done = true;
            return 0;
        }

        const size_t countLimit =
            std::min<size_t>(symbolsFree, payload->steps - symbolsWritten);

        size_t generated = 0;

        for (; generated < countLimit; ++generated) {
            const uint32_t stepIndex =
                static_cast<uint32_t>(symbolsWritten + generated);

            const MotionSample sample =
                state->planner.sample(stepIndex);

            if (sample.complete) {
                *done = true;
                break;
            }

            const uint32_t speedSquared =
                static_cast<uint32_t>(sample.speedSquared);

            uint32_t stepSpeed = integerSqrt32(speedSquared);

            stepSpeed = std::max(stepSpeed, MinSpeed);

            const uint32_t periodTicks =
                RmtResolutionHz / stepSpeed;

            const uint32_t lowTicks =
                periodTicks - StepHighUs;

            symbols[generated].level0 = 1;
            symbols[generated].duration0 = StepHighUs;
            symbols[generated].level1 = 0;
            symbols[generated].duration1 = lowTicks;
        }

        return generated;
    }

    // One RMT symbol represents one complete step pulse.
    //
    // The callback can be called repeatedly during the same transaction.
    // symbols_written is the number of step symbols already generated.

    // Called by the RMT driver from ISR context when the entire
    // transaction, including its EOF symbol, has completed.
    bool IRAM_ATTR onTxDone(rmt_channel_handle_t channel, const rmt_tx_done_event_data_t* eventData, void* userContext) {

        (void)channel;

        auto* state = static_cast<MotorHandle*>(userContext);

        if (!state || !eventData) {
            return false;
        }

        // ESP-IDF includes one EOF symbol in num_symbols.
        const size_t transmitted =
            eventData->num_symbols > 0
                ? eventData->num_symbols - 1
                : 0;

        const uint32_t actualSteps = static_cast<uint32_t>(
            std::min(
                transmitted,
                static_cast<size_t>(UINT32_MAX)
            )
        );

        portENTER_CRITICAL_ISR(&state->mux);
        state->completedSteps = actualSteps;
        state->txDone = 1;
        portEXIT_CRITICAL_ISR(&state->mux);

        return false;
    }

    bool startTransmission(MotorHandle& state) {

        if (!state.counter)
            return false;

        if (pcnt_unit_clear_count(state.counter) != ESP_OK)
            return false;

        state.reportedSteps = 0;

        rmt_transmit_config_t txConfig{};

        txConfig.loop_count = 0;
        txConfig.flags.queue_nonblocking = true;

        const esp_err_t err = rmt_transmit(
            state.channel,
            state.encoder,
            &state.txPayload,
            sizeof(state.txPayload),
            &txConfig);

        if (err != ESP_OK) {

            state.txActive = false;

            return false;
        }

        state.txStartedAtUs = esp_timer_get_time();

        state.txActive = true;

        return true;
    }

    bool releaseCounter(MotorHandle& state) {

        if (state.counterStarted) {

            if (pcnt_unit_stop(state.counter) != ESP_OK)
                return false;

            state.counterStarted = false;
        }

        if (state.counterEnabled) {

            if (pcnt_unit_disable(state.counter) != ESP_OK)
                return false;

            state.counterEnabled = false;
        }

        if (state.counterChannel) {

            if (pcnt_del_channel(
                    state.counterChannel) != ESP_OK)
            {
                return false;
            }

            state.counterChannel = nullptr;
        }

        if (state.counter) {

            if (pcnt_del_unit(state.counter) != ESP_OK)
                return false;

            state.counter = nullptr;
        }

        return true;
    }

    void cleanup(MotorHandle* state) {

        if (!state)
            return;

        if (state->channel && state->enabled) {

            // Deinitialization is an abort,
            // not a normal controlled stop.
            if (rmt_disable(state->channel) != ESP_OK) {

                ESP_LOGE("RMT", "Channel disable failed");

                return;
            }

            state->enabled = false;
            state->txActive = false;
            state->motionActive = false;
        }

        if (!releaseCounter(*state)) {

            ESP_LOGE("RMT", "PCNT release failed");
        }

        if (state->encoder) {

            if (rmt_del_encoder(state->encoder) != ESP_OK) {

                ESP_LOGE("RMT", "Encoder release failed");

                return;
            }

            state->encoder = nullptr;
        }

        if (state->channel) {

            if (rmt_del_channel(state->channel) != ESP_OK) {

                ESP_LOGE("RMT", "Channel release failed");

                return;
            }

            state->channel = nullptr;
        }

        if (state->stepGpio != GPIO_NUM_NC) {

            gpio_reset_pin(state->stepGpio);
        }

        if (state->dirGpio != GPIO_NUM_NC) {

            gpio_reset_pin(state->dirGpio);
        }

        delete state;
    }

    bool allocateCounter(MotorHandle& state) {

        constexpr int HighLimit = 32767;
        constexpr int LowLimit = -32768;

        pcnt_unit_config_t unitConfig{};

        unitConfig.high_limit = HighLimit;
        unitConfig.low_limit = LowLimit;
        unitConfig.flags.accum_count = true;

        if (pcnt_new_unit(
                &unitConfig,
                &state.counter) != ESP_OK)
        {
            return false;
        }

        pcnt_chan_config_t channelConfig{};

        channelConfig.edge_gpio_num = state.stepGpio;
        channelConfig.level_gpio_num = -1;

        if (pcnt_new_channel(
                state.counter,
                &channelConfig,
                &state.counterChannel) != ESP_OK)
        {
            return false;
        }

        // Count rising STEP edges only.
        if (pcnt_channel_set_edge_action(
                state.counterChannel,
                PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                PCNT_CHANNEL_EDGE_ACTION_HOLD) != ESP_OK)
        {
            return false;
        }

        if (pcnt_channel_set_level_action(
                state.counterChannel,
                PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                PCNT_CHANNEL_LEVEL_ACTION_KEEP) != ESP_OK)
        {
            return false;
        }

        if (pcnt_unit_add_watch_point(
                state.counter,
                HighLimit) != ESP_OK)
        {
            return false;
        }

        if (pcnt_unit_add_watch_point(
                state.counter,
                LowLimit) != ESP_OK)
        {
            return false;
        }

        if (pcnt_unit_enable(state.counter) != ESP_OK)
            return false;

        state.counterEnabled = true;

        if (pcnt_unit_clear_count(state.counter) != ESP_OK)
            return false;

        if (pcnt_unit_start(state.counter) != ESP_OK)
            return false;

        state.counterStarted = true;

        // Enable the GPIO input path without
        // disconnecting the RMT peripheral output.
        if (gpio_input_enable(state.stepGpio) != ESP_OK)
            return false;

        return true;
    }



    bool readSteps(const MotorHandle& state, uint32_t& steps) {

        steps = 0;

        if (!state.counter)
            return false;

        int count = 0;

        if (pcnt_unit_get_count(
                state.counter,
                &count) != ESP_OK)
        {
            return false;
        }

        if (count < 0)
            return false;

        steps = static_cast<uint32_t>(count);

        return true;
    }

    bool failMotion(MotorHandle& state) {

        ESP_LOGE("RMT", "Motion feedback failed");

        if (state.enabled && state.txActive) {

            if (rmt_disable(state.channel) == ESP_OK) {

                state.enabled = false;
                state.txActive = false;

            } else {

                ESP_LOGE("RMT", "Emergency channel disable failed");
            }
        }

        state.motionActive = false;

        return false;
    }





} // namespace

uint32_t estimateProfileSteps(const MotorHandle& state, int64_t elapsedUs) {

    const double distance = state.totalSteps;
    const double cruiseSpeed = state.speed;

    const double startSpeed =
        std::min<double>(
            state.motionConfig.startSpeed,
            cruiseSpeed
        );

    const double acceleration =
        std::max<double>(
            1,
            state.motionConfig.acceleration
        );

    const double deceleration =
        std::max<double>(
            1,
            state.motionConfig.deceleration
        );

    if (distance <= 0 || elapsedUs <= 0) {
        return 0;
    }

    double peakSpeedSquared = cruiseSpeed * cruiseSpeed;

    double accelDistance =
        (peakSpeedSquared - startSpeed * startSpeed) /
        (2.0 * acceleration);

    double decelDistance =
        peakSpeedSquared / (2.0 * deceleration);

    if (accelDistance + decelDistance > distance) {
        peakSpeedSquared =
            (2.0 * acceleration * deceleration * distance +
             deceleration * startSpeed * startSpeed) /
            (acceleration + deceleration);

        peakSpeedSquared = std::min(
            peakSpeedSquared,
            cruiseSpeed * cruiseSpeed
        );
    }

    const double peakSpeed = std::sqrt(peakSpeedSquared);

    accelDistance =
        (peakSpeedSquared - startSpeed * startSpeed) /
        (2.0 * acceleration);

    decelDistance =
        peakSpeedSquared / (2.0 * deceleration);

    const double cruiseDistance =
        std::max(
            0.0,
            distance - accelDistance - decelDistance
        );

    const double accelTime =
        (peakSpeed - startSpeed) / acceleration;

    const double cruiseTime =
        peakSpeed > 0
            ? cruiseDistance / peakSpeed
            : 0.0;

    const double decelTime =
        peakSpeed / deceleration;

    const double elapsed =
        elapsedUs / 1'000'000.0;

    double position = 0.0;

    if (elapsed <= accelTime) {
        position =
            startSpeed * elapsed +
            0.5 * acceleration * elapsed * elapsed;
    } else if (elapsed <= accelTime + cruiseTime) {
        const double cruiseElapsed = elapsed - accelTime;

        position =
            accelDistance + peakSpeed * cruiseElapsed;
    } else {
        const double decelElapsed =
            elapsed - accelTime - cruiseTime;

        position =
            accelDistance + cruiseDistance +
            peakSpeed * decelElapsed -
            0.5 * deceleration * decelElapsed * decelElapsed;
    }

    position = std::clamp(position, 0.0, distance);

    return static_cast<uint32_t>(position);
}

bool Esp32RmtMotorBackend::init( const MotorConfig& config, void*& outHandle) {

    outHandle = nullptr;

    if (!validGpio(config.stepPin) ||
        !validGpio(config.dirPin) ||
        config.stepPin == config.dirPin ||
        config.maxSpeed < MinSpeed ||
        config.maxSpeed > MaxSpeed)
    {
        return false;
    }

    auto* state = new (std::nothrow) MotorHandle();

    if (!state)
        return false;

    state->stepGpio =
        static_cast<gpio_num_t>(config.stepPin);

    state->dirGpio =
        static_cast<gpio_num_t>(config.dirPin);

    state->invertDirection = config.invertDirection;
    state->acceleration = config.acceleration;
    state->deceleration = config.deceleration;
    state->brakeAcceleration = config.brakeAcceleration;

    state->motionConfig.startSpeed = DefaultStartSpeed;
    state->motionConfig.cruiseSpeed = config.maxSpeed;
    state->motionConfig.acceleration = config.acceleration;
    state->motionConfig.deceleration = config.deceleration;
    state->motionConfig.brakeAcceleration =
        config.brakeAcceleration;

    gpio_config_t gpioConfig{};

    gpioConfig.pin_bit_mask = 1ULL << state->dirGpio;
    gpioConfig.mode = GPIO_MODE_OUTPUT;
    gpioConfig.pull_up_en = GPIO_PULLUP_DISABLE;
    gpioConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpioConfig.intr_type = GPIO_INTR_DISABLE;

    if (gpio_config(&gpioConfig) != ESP_OK) {

        cleanup(state);

        return false;
    }

    if (gpio_set_level(state->dirGpio, motorDirectionLevel(-1, state->invertDirection)) != ESP_OK) {

        cleanup(state);

        return false;
    }

    rmt_tx_channel_config_t channelConfig{};

    channelConfig.gpio_num = state->stepGpio;
    channelConfig.clk_src = RMT_CLK_SRC_DEFAULT;
    channelConfig.resolution_hz = RmtResolutionHz;
    channelConfig.mem_block_symbols = 64;
    channelConfig.trans_queue_depth = 1;
    channelConfig.flags.invert_out = false;
    channelConfig.flags.with_dma = false;

    esp_err_t err = rmt_new_tx_channel(
        &channelConfig,
        &state->channel);

    if (err != ESP_OK) {

        cleanup(state);

        return false;
    }

    rmt_simple_encoder_config_t encoderConfig{};

    encoderConfig.callback = encodeStepStream;
    encoderConfig.arg = state;
    encoderConfig.min_chunk_size = 1;

    err = rmt_new_simple_encoder(
        &encoderConfig,
        &state->encoder);

    if (err != ESP_OK) {

        cleanup(state);

        return false;
    }

    rmt_tx_event_callbacks_t callbacks{};

    callbacks.on_trans_done = onTxDone;

    err = rmt_tx_register_event_callbacks(
        state->channel,
        &callbacks,
        state);

    if (err != ESP_OK) {

        cleanup(state);

        return false;
    }

    err = rmt_enable(state->channel);

    if (err != ESP_OK) {

        cleanup(state);

        return false;
    }

    state->enabled = true;

    // Allocate hardware pulse feedback.
    if (!allocateCounter(*state)) {

        ESP_LOGE("RMT", "PCNT allocation failed");

        cleanup(state);

        return false;
    }

    outHandle = state;

    return true;
}

bool Esp32RmtMotorBackend::move(void* handle, int32_t steps, uint32_t speed) {
    return moveProfile(handle, steps, speed, MotionProfile{});
}

bool Esp32RmtMotorBackend::moveProfile(void* handle, int32_t steps, uint32_t speed, const MotionProfile& profile) {

    if (steps == 0)
        return false;

    const int64_t signedSteps = steps;

    const uint32_t magnitude = static_cast<uint32_t>(
        signedSteps < 0 ? -signedSteps : signedSteps);

    return beginMotion(
        handle,
        steps > 0 ? 1 : -1,
        magnitude,
        speed,
        false, &profile);
}

bool Esp32RmtMotorBackend::run(void* handle, int8_t dir, uint32_t speed) {

    return beginMotion(handle, dir, 0, speed, true);
}

bool Esp32RmtMotorBackend::beginMotion(void* handle, int8_t dir, uint32_t steps, uint32_t speed, bool continuous, const MotionProfile* profile) {

    MotorHandle* state = stateFrom(handle);

    if (!state ||
        !state->counter ||
        (dir != -1 && dir != 1) ||
        (!continuous && steps == 0) ||
        speed < MinSpeed ||
        speed > MaxSpeed ||
        state->motionActive ||
        state->txActive)
    {
        return false;
    }

    const uint32_t periodTicks =
        RmtResolutionHz / speed;

    if (periodTicks <= StepHighUs ||
        periodTicks > 32767)
    {
        return false;
    }

    state->directionSign = dir;
    state->totalSteps = steps;
    state->txPayload.steps = UINT32_MAX;
    state->periodTicks = periodTicks;
    state->speed = speed;
    state->startSpeed = state->motionConfig.startSpeed;

    MotionConfig moveConfig = state->motionConfig;

    moveConfig.cruiseSpeed = speed;
    moveConfig.acceleration = state->acceleration;
    moveConfig.deceleration = state->deceleration;
    moveConfig.brakeAcceleration = state->brakeAcceleration;

    if (profile) {
        if (profile->startSpeed) moveConfig.startSpeed = profile->startSpeed;
        if (profile->acceleration) moveConfig.acceleration = profile->acceleration;
        if (profile->deceleration) moveConfig.deceleration = profile->deceleration;
        if (profile->brakeAcceleration) moveConfig.brakeAcceleration = profile->brakeAcceleration;
        moveConfig.pendulum = profile->pendulum;
    }
    const bool plannerReady = continuous
        ? state->planner.beginContinuous(moveConfig)
        : state->planner.begin(steps, moveConfig);

    if (!plannerReady)
        return false;

    if (gpio_set_level(
            state->dirGpio,
            motorDirectionLevel(state->directionSign, state->invertDirection)) != ESP_OK)
    {
        return false;
    }

    state->directionReadyAtUs =
        esp_timer_get_time() + 5;

    portENTER_CRITICAL(&state->mux);

    state->stopRequested = 0;
    state->txDone = 0;
    state->completedSteps = 0;

    portEXIT_CRITICAL(&state->mux);

    state->stopPhaseActive = false;
    state->stopStartIndex = 0;
    state->stopStartSpeedSquared = 0;
    state->stopSteps = 0;

    state->reportedSteps = 0;

    state->txActive = false;
    state->motionActive = true;

    return true;
}

bool Esp32RmtMotorBackend::stop(void* handle) {

    MotorHandle* state = stateFrom(handle);

    if (!state || !state->motionActive) {
        return false;
    }

    state->planner.requestStop();

    return true;
}

bool Esp32RmtMotorBackend::abort(void* handle) {
    auto* state = stateFrom(handle);
    if (!state) return false;
    // Disable the channel before resetting transaction state shared with the ISR.
    if (state->enabled && state->txActive) {
        if (rmt_disable(state->channel) != ESP_OK) return false;
        state->enabled = false;
    }
    state->txActive = false;
    state->motionActive = false;
    portENTER_CRITICAL(&state->mux);
    state->txDone = 0;
    state->completedSteps = 0;
    portEXIT_CRITICAL(&state->mux);
    // Re-arm the channel for a later, newly referenced move.
    if (!state->enabled) {
        if (rmt_encoder_reset(state->encoder) != ESP_OK || rmt_enable(state->channel) != ESP_OK) return false;
        state->enabled = true;
    }
    return true;
}

bool Esp32RmtMotorBackend::poll(void* handle, int32_t& completedSteps, bool& busy) {

        completedSteps = 0;
        busy = false;

        MotorHandle* state = stateFrom(handle);

        if (!state)
            return false;

        if (!state->motionActive)
            return true;

        // Wait for DIR setup time.
        if (!state->txActive) {

            if (esp_timer_get_time() <
                state->directionReadyAtUs)
            {
                busy = true;

                return true;
            }

            if (!startTransmission(*state))
                return failMotion(*state);
        }

        bool transmissionDone = false;
        uint32_t transmittedSteps = 0;

        portENTER_CRITICAL(&state->mux);

        transmissionDone = state->txDone != 0;

        if (transmissionDone) {

            transmittedSteps = state->completedSteps;
        }

        portEXIT_CRITICAL(&state->mux);

        // Read physically emitted STEP pulses.
        uint32_t actualSteps = 0;

        if (!readSteps(*state, actualSteps))
            return failMotion(*state);

        // The hardware counter may temporarily lag
        // during an accumulated-count overflow.
        if (actualSteps < state->reportedSteps) {

            if (!transmissionDone) {

                busy = true;

                return true;
            }

            return failMotion(*state);
        }

        // Report only pulses not previously reported.
        const uint32_t delta =
            actualSteps - state->reportedSteps;

        if (delta >
            static_cast<uint32_t>(
                std::numeric_limits<int32_t>::max()))
        {
            return failMotion(*state);
        }

        if (transmissionDone) {

            // Independent verification of the final
            // RMT symbol count against the STEP counter.
            if (actualSteps != transmittedSteps) {

                ESP_LOGE(
                    "RMT",
                    "Pulse count mismatch: RMT=%lu PCNT=%lu",
                    static_cast<unsigned long>(transmittedSteps),
                    static_cast<unsigned long>(actualSteps));

                return failMotion(*state);
            }
        }

        completedSteps =
            static_cast<int32_t>(delta) *
            state->directionSign;

        state->reportedSteps = actualSteps;

        if (transmissionDone) {

            portENTER_CRITICAL(&state->mux);

            state->txDone = 0;

            portEXIT_CRITICAL(&state->mux);

            state->txActive = false;
            state->motionActive = false;

            ESP_LOGI(
                "RMT",
                "Move complete: RMT=%lu PCNT=%lu",
                static_cast<unsigned long>(transmittedSteps),
                static_cast<unsigned long>(actualSteps));

            return true;
        }

        busy = true;

        return true;
}

bool Esp32RmtMotorBackend::setSpeed(void* handle, uint32_t stepsPerSecond) {

    MotorHandle* state = stateFrom(handle);

    if (!state ||
        !state->motionActive ||
        stepsPerSecond < MinSpeed ||
        stepsPerSecond > MaxSpeed) {
        return false;
    }

    const uint32_t periodTicks =
        RmtResolutionHz / stepsPerSecond;

    if (periodTicks <= StepHighUs ||
        periodTicks > 32767) {
        return false;
    }

    return state->planner.setCruiseSpeed(stepsPerSecond);
}

void Esp32RmtMotorBackend::deinit(void* handle) {
    cleanup(stateFrom(handle));
}

} // namespace mm
