#include "core/services/MotorService.h"
#include "motor/util/MotorPlatform.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <initializer_list>

namespace mm {
    
namespace {
void releaseSwitches(const MotorSwitchConfig& config) {
    for (int8_t pin : {config.minPin, config.maxPin, config.indexPin}) if (pin >= 0) motorSwitchRelease(pin);
}
bool initSwitches(const MotorSwitchConfig& config) {
    const bool up = config.pull == 1 || (config.pull == 0 && !config.activeHigh);
    const bool down = config.pull == 2 || (config.pull == 0 && config.activeHigh);
    int8_t configured[3] = {-1, -1, -1};
    unsigned n = 0;
    for (int8_t pin : {config.minPin, config.maxPin, config.indexPin}) {
        if (pin < 0) continue;
        if (!motorSwitchInit(pin, up, down)) {
            for (unsigned i = 0; i < n; ++i) motorSwitchRelease(configured[i]);
            return false;
        }
        configured[n++] = pin;
    }
    return true;
}
} // namespace

void MotorService::setup() {

    if (auto* backend = motorBackend(MotorBackendType::Rmt)) setBackend(MotorBackendType::Rmt, *backend);
    if (auto* backend = motorBackend(MotorBackendType::Mcpwm)) setBackend(MotorBackendType::Mcpwm, *backend);
    if (isWiredByCode()) instance_ = this;

    MoonModule::setup();
}

void MotorService::release() {
    if (instance_ == this) {
        instance_ = nullptr;
    }

    MoonModule::release();
}

MotorService::~MotorService() {

    for (auto& motor : motors_) {

        if (motor.registered) {
            unregisterMotor(motor.id);
        }
    }

    if (instance_ == this) {
        instance_ = nullptr;
    }
}

MotorId MotorService::allocateId() {
    // IDs are nonzero. Avoid IDs currently assigned to registered motors.
    // With only eight motors, a linear scan is sufficient.
    for (uint32_t attempt = 0;
         attempt < std::numeric_limits<MotorId>::max();
         ++attempt) {

        MotorId candidate = nextId_++;

        if (nextId_ == InvalidMotorId) {
            nextId_ = 1;
        }

        if (candidate == InvalidMotorId) {
            continue;
        }

        bool used = false;

        for (const auto& motor : motors_) {
            if (motor.registered && motor.id == candidate) {
                used = true;
                break;
            }
        }

        if (!used) {
            return candidate;
        }
    }

    return InvalidMotorId;
}


const MotorService::MotorRecord* MotorService::findMotor(MotorId id) const {
    if (id == InvalidMotorId) {
        return nullptr;
    }

    for (const auto& motor : motors_) {
        if (motor.registered && motor.id == id) {
            return &motor;
        }
    }

    return nullptr;
}

MotorService::MotorRecord* MotorService::findMotor(MotorId id) {
    if (id == InvalidMotorId) {
        return nullptr;
    }

    for ( auto& motor : motors_) {
        if (motor.registered && motor.id == id) {
            return &motor;
        }
    }

    return nullptr;
}


bool MotorService::registerMotor( const MotorConfig& config, MotorId& outId) {

    outId = InvalidMotorId;

    if (config.stepPin < 0 ||
        config.dirPin < 0 ||
        config.stepPin == config.dirPin ||
        config.maxSpeed == 0) {

        return false;
    }

    // Select the requested backend.
    MotorBackend* backend = backendFor(config.backendType);

    if (!backend) {

        printf(
            "MotorService: backend type %u not available\n",
            static_cast<unsigned>(config.backendType));

        return false;
    }

    // Each motor exclusively owns its STEP, DIR and configured switch GPIOs.
    const int8_t pins[] = {config.stepPin, config.dirPin, config.switches.minPin, config.switches.maxPin, config.switches.indexPin};
    if (config.switches.pull > 3) return false;
    for (unsigned i = 0; i < 5; ++i) {
        if (pins[i] < -1) return false;
        if (pins[i] < 0) continue;
        for (unsigned j = 0; j < i; ++j) if (pins[i] == pins[j]) return false;
        for (const auto& motor : motors_) {
            if (!motor.registered) continue;
            const auto& c = motor.config;
            for (int8_t pin : {c.stepPin, c.dirPin, c.switches.minPin, c.switches.maxPin, c.switches.indexPin})
                if (pins[i] == pin) return false;
        }
    }

    MotorRecord* freeRecord = nullptr;

    for (auto& motor : motors_) {

        if (!motor.registered) {

            freeRecord = &motor;
            break;
        }
    }

    if (!freeRecord) return false;

    // Initialize the selected backend.
    void* handle = nullptr;

    if (!backend->init(config, handle)) {

        printf(
            "MotorService: backend type %u init failed\n",
            static_cast<unsigned>(config.backendType));

        return false;
    }

    if (!handle) return false;
    if (!initSwitches(config.switches)) { backend->deinit(handle); return false; }

    const MotorId id = allocateId();

    if (id == InvalidMotorId) {

        releaseSwitches(config.switches);
        backend->deinit(handle);
        return false;
    }

    freeRecord->registered = true;
    freeRecord->id = id;
    freeRecord->config = config;
    freeRecord->status = MotorStatus{};

    // Remember the selected backend for this motor.
    freeRecord->backend = backend;
    freeRecord->backendHandle = handle;

    outId = id;

    printf(
        "MotorService: motor %u registered with backend %u\n",
        static_cast<unsigned>(id),
        static_cast<unsigned>(config.backendType));

    return true;
}

void MotorService::unregisterMotor(MotorId id) {

    auto* motor = findMotor(id);

    if (!motor) {
        return;
    }

    if (motor->backend && motor->backendHandle) {

        motor->backend->abort(motor->backendHandle);
        motor->backend->deinit(motor->backendHandle);
    }

    releaseSwitches(motor->config.switches);
    *motor = MotorRecord{};
}

bool MotorService::setSpeed(MotorId id, uint32_t speed) {

    auto* motor = findMotor(id);

    if (!motor ||
        !motor->backend ||
        !motor->backendHandle ||
        motor->status.state != MotorState::Moving || motor->homing)
    {
        return false;
    }

    if (speed == 0 || speed > motor->config.maxSpeed)
        return false;

    if (!motor->backend->setSpeed(
            motor->backendHandle, speed))
    {
        return false;
    }

    motor->status.speed = speed;

    return true;
}

void MotorService::beginMotion(
    MotorRecord& motor,
    MotionMode mode,
    int32_t targetPosition,
    uint32_t speed,
    MotionId* outMotionId)
{
    auto& status = motor.status;

    status.activeMotionId = allocateMotionId();

    status.targetPosition = targetPosition;

    status.speed = speed;

    status.mode = mode;

    status.state = MotorState::Moving;

    if (outMotionId) {
        *outMotionId = status.activeMotionId;
    }
}

void MotorService::finishMotion(
    MotorRecord& motor,
    MotionCompletion reason)
{
    auto& status = motor.status;

    if (status.activeMotionId != InvalidMotionId) {

        status.lastCompletion.switchHit = MotorSwitch::None;
        status.lastCompletion.id =
            status.activeMotionId;

        status.lastCompletion.reason =
            reason;

        status.lastCompletion.targetPosition =
            status.targetPosition;

        status.lastCompletion.finalPosition =
            status.position;
    }

    if (reason != MotionCompletion::Completed ||
        status.mode == MotionMode::Continuous)
    {
        status.targetPosition = status.position;
    }

    status.activeMotionId = InvalidMotionId;

    status.speed = 0;

    status.mode = MotionMode::None;
    motor.direction = 0;
    motor.homeSwitch = MotorSwitch::None;

    status.state =
        reason == MotionCompletion::Fault
            ? MotorState::Error
            : MotorState::Idle;
}

bool MotorService::readSwitches(const MotorConfig& config, MotorSwitchState& state) {
    state = {};
    auto read = [&](int8_t pin, bool& active) {
        if (pin < 0) return true;
        bool high = false;
        if (!motorSwitchRead(pin, high)) return false;
        active = high == config.switches.activeHigh;
        return true;
    };
    state.valid = read(config.switches.minPin, state.minimum) && read(config.switches.maxPin, state.maximum) &&
        read(config.switches.indexPin, state.index);
    return state.valid;
}

MotorSwitch MotorService::blockingSwitch(const MotorSwitchState& state, int8_t direction) {
    if (!state.valid || (state.minimum && state.maximum)) return MotorSwitch::InputFault;
    if (direction < 0 && state.minimum) return MotorSwitch::Minimum;
    if (direction > 0 && state.maximum) return MotorSwitch::Maximum;
    return MotorSwitch::None;
}

bool MotorService::getSwitches(MotorId id, MotorSwitchState& state) const {
    state = {};
    const auto* motor = findMotor(id);
    return motor && readSwitches(motor->config, state);
}

bool MotorService::beginHoming(MotorId id) {
    auto* motor = findMotor(id);
    if (!motor || motor->homing || motor->status.state != MotorState::Idle) return false;
    motor->homing = true;
    return true;
}

void MotorService::endHoming(MotorId id) {
    auto* motor = findMotor(id);
    if (motor) { motor->homing = false; motor->homeSwitch = MotorSwitch::None; }
}

bool MotorService::homeMove(MotorId id, int32_t target, uint32_t speed, MotorSwitch stopAt, MotionId& motionId) {
    motionId = InvalidMotionId;
    auto* motor = findMotor(id);
    if (!motor || !motor->homing || (stopAt != MotorSwitch::None && motor->config.switches.pin(stopAt) < 0)) return false;
    return moveToImpl(*motor, target, speed, &motionId, nullptr, stopAt) && motionId != InvalidMotionId;
}

bool MotorService::moveTo(MotorId id, int32_t target, uint32_t speed, MotionId* outMotionId, const MotionProfile* profile) {
    if (outMotionId) *outMotionId = InvalidMotionId;
    auto* motor = findMotor(id);
    return motor && !motor->homing && moveToImpl(*motor, target, speed, outMotionId, profile, MotorSwitch::None);
}

bool MotorService::moveToImpl(MotorRecord& motor, int32_t target, uint32_t speed, MotionId* outMotionId,
                              const MotionProfile* profile, MotorSwitch homeSwitch) {
    if (!motor.backend || !motor.backendHandle || motor.status.state != MotorState::Idle ||
        !speed || speed > motor.config.maxSpeed) return false;
    const int64_t delta = int64_t(target) - motor.status.position;
    if (!delta) { motor.status.targetPosition = target; return true; }
    if (delta < INT32_MIN || delta > INT32_MAX) return false;
    const int8_t direction = delta < 0 ? -1 : 1;
    MotorSwitchState switches{};
    if (!readSwitches(motor.config, switches) || blockingSwitch(switches, direction) != MotorSwitch::None ||
        (homeSwitch != MotorSwitch::None && switches.active(homeSwitch))) return false;
    if (profile && (profile->startSpeed > speed || profile->acceleration > motor.config.acceleration ||
        profile->deceleration > motor.config.deceleration || profile->brakeAcceleration > motor.config.brakeAcceleration)) return false;
    const bool accepted = profile ? motor.backend->moveProfile(motor.backendHandle, static_cast<int32_t>(delta), speed, *profile) :
        motor.backend->move(motor.backendHandle, static_cast<int32_t>(delta), speed);
    if (!accepted) return false;
    motor.direction = direction;
    motor.homeSwitch = homeSwitch;
    beginMotion(motor, MotionMode::Finite, target, speed, outMotionId);
    return true;
}

bool MotorService::run(
    MotorId id,
    int8_t dir,
    uint32_t speed,
    MotionId* outMotionId)
{
    if (outMotionId) {
        *outMotionId = InvalidMotionId;
    }

    auto* motor = findMotor(id);

    if (!motor ||
        !motor->backend ||
        !motor->backendHandle ||
        motor->status.state != MotorState::Idle || motor->homing)
    {
        return false;
    }

    if (dir != -1 && dir != 1)
        return false;

    if (speed == 0 ||
        speed > motor->config.maxSpeed)
    {
        return false;
    }

    MotorSwitchState switches{};
    if (!readSwitches(motor->config, switches) || blockingSwitch(switches, dir) != MotorSwitch::None) return false;

    if (!motor->backend->run(
            motor->backendHandle,
            dir,
            speed))
    {
        return false;
    }

    motor->direction = dir;
    beginMotion(
        *motor,
        MotionMode::Continuous,
        motor->status.position,
        speed,
        outMotionId);

    return true;
}

bool MotorService::stop(MotorId id) {

    auto* motor = findMotor(id);

    if (!motor)
        return false;

    if (motor->status.state == MotorState::Idle)
        return true;

    if (motor->status.state == MotorState::Error)
        return false;

    if (motor->status.state == MotorState::Stopping)
        return true;

    if (!motor->backend ||
        !motor->backendHandle ||
        !motor->backend->stop(motor->backendHandle))
    {
        if (motor->backend && motor->backendHandle) motor->backend->abort(motor->backendHandle);
        finishMotion(*motor, MotionCompletion::Fault);

        return false;
    }

    motor->status.state = MotorState::Stopping;

    return true;
}

bool MotorService::anyMotionActive() const {
    for (const auto& motor : motors_) {
        if (motor.registered && (motor.status.state != MotorState::Idle || motor.homing)) return true;
    }
    return false;
}

bool MotorService::abort(MotorId id) {
    auto* motor = findMotor(id);
    if (!motor || !motor->backend || !motor->backendHandle) return false;
    if (motor->status.state == MotorState::Idle) return true;
    const bool stopped = motor->backend->abort(motor->backendHandle);
    const bool fault = motor->status.state == MotorState::Error || !stopped;
    finishMotion(*motor, fault ? MotionCompletion::Fault : MotionCompletion::Aborted);
    return stopped;
}

void MotorService::tick() MM_NONBLOCKING {

    for (auto& motor : motors_) {

        if (!motor.registered)
            continue;

        auto& status = motor.status;

        if (status.state == MotorState::Idle ||
            status.state == MotorState::Error)
        {
            continue;
        }

        // Raw limit assertion stops pulses immediately on the next service tick.
        // Do not wait for a debounce interval while approaching a physical stop.
        MotorSwitchState switches{};
        readSwitches(motor.config, switches);
        MotorSwitch hit = blockingSwitch(switches, motor.direction);
        if (hit == MotorSwitch::None && motor.homeSwitch != MotorSwitch::None && switches.active(motor.homeSwitch))
            hit = motor.homeSwitch;
        if (hit != MotorSwitch::None) {
            const bool stopped = motor.backend && motor.backendHandle && motor.backend->abort(motor.backendHandle);
            finishMotion(motor, stopped ? MotionCompletion::Aborted : MotionCompletion::Fault);
            status.lastCompletion.switchHit = hit;
            continue;
        }

        int32_t completedSteps = 0;

        bool busy = false;

        if (!motor.backend ||
            !motor.backendHandle ||
            !motor.backend->poll(
                motor.backendHandle,
                completedSteps,
                busy))
        {
            if (motor.backend && motor.backendHandle) motor.backend->abort(motor.backendHandle);
            finishMotion(motor, MotionCompletion::Fault);

            continue;
        }

        const int64_t updatedPosition =
            static_cast<int64_t>(status.position) +
            static_cast<int64_t>(completedSteps);

        if (updatedPosition <
                std::numeric_limits<int32_t>::min() ||
            updatedPosition >
                std::numeric_limits<int32_t>::max())
        {
            if (motor.backend && motor.backendHandle) motor.backend->abort(motor.backendHandle);
            finishMotion(motor, MotionCompletion::Fault);

            continue;
        }

        status.position =
            static_cast<int32_t>(updatedPosition);

        if (!busy) {

            const auto reason =
                status.state == MotorState::Stopping
                    ? MotionCompletion::Stopped
                    : MotionCompletion::Completed;

            finishMotion(motor, reason);
        }
    }
}

bool MotorService::getMotionCompletion(
    MotorId id,
    MotionId motionId,
    MotionCompletionResult& result) const
{
    result = MotionCompletionResult{};

    if (motionId == InvalidMotionId)
        return false;

    const auto* motor = findMotor(id);

    if (!motor)
        return false;

    const auto& completion =
        motor->status.lastCompletion;

    if (completion.id != motionId)
        return false;

    result = completion;

    return true;
}

bool MotorService::getStatus(MotorId id, MotorStatus& outStatus) const {
    const MotorRecord* motor = findMotor(id);

    if (!motor) {
        return false;
    }

    outStatus = motor->status;
    return true;
}

bool MotorService::rebaseIdlePosition(MotorId id, int32_t expectedPosition) {
    auto* motor = findMotor(id);
    if (!motor || motor->status.state != MotorState::Idle ||
        motor->status.activeMotionId != InvalidMotionId || motor->status.position != expectedPosition)
        return false;

    motor->status.position = 0;
    motor->status.targetPosition = 0;
    return true;
}

MotionId MotorService::allocateMotionId() {

    const MotionId id = nextMotionId_++;

    if (nextMotionId_ == InvalidMotionId) {
        nextMotionId_ = 1;
    }

    return id;
}

} // namespace mm