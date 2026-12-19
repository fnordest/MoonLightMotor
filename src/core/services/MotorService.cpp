#include "core/services/MotorService.h"
#include "motor/util/MotorPlatform.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

namespace mm {
    
namespace {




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

    // Check GPIO conflicts across all backends.
    for (const auto& motor : motors_) {

        if (!motor.registered) continue;

        if (motor.config.stepPin == config.stepPin ||
            motor.config.stepPin == config.dirPin ||
            motor.config.dirPin == config.stepPin ||
            motor.config.dirPin == config.dirPin) {

            return false;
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

    const MotorId id = allocateId();

    if (id == InvalidMotorId) {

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

    *motor = MotorRecord{};
}

bool MotorService::setSpeed(MotorId id, uint32_t speed) {

    auto* motor = findMotor(id);

    if (!motor ||
        !motor->backend ||
        !motor->backendHandle ||
        motor->status.state != MotorState::Moving)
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

    status.state =
        reason == MotionCompletion::Fault
            ? MotorState::Error
            : MotorState::Idle;
}

bool MotorService::moveTo(
    MotorId id,
    int32_t targetPosition,
    uint32_t speed,
    MotionId* outMotionId, const MotionProfile* profile)
{
    if (outMotionId) {
        *outMotionId = InvalidMotionId;
    }

    auto* motor = findMotor(id);

    if (!motor ||
        !motor->backend ||
        !motor->backendHandle ||
        motor->status.state != MotorState::Idle)
    {
        return false;
    }

    if (speed == 0 ||
        speed > motor->config.maxSpeed)
    {
        return false;
    }

    const int64_t delta64 =
        static_cast<int64_t>(targetPosition) -
        motor->status.position;

    if (delta64 == 0) {

        motor->status.targetPosition =
            targetPosition;

        return true;
    }

    if (delta64 < std::numeric_limits<int32_t>::min() ||
        delta64 > std::numeric_limits<int32_t>::max())
    {
        return false;
    }

    const int32_t delta =
        static_cast<int32_t>(delta64);

    if (profile && (profile->startSpeed > speed || profile->acceleration > motor->config.acceleration ||
        profile->deceleration > motor->config.deceleration || profile->brakeAcceleration > motor->config.brakeAcceleration)) return false;
    const bool accepted = profile ? motor->backend->moveProfile(motor->backendHandle, delta, speed, *profile) :
        motor->backend->move(motor->backendHandle, delta, speed);
    if (!accepted)
    {
        return false;
    }

    beginMotion(
        *motor,
        MotionMode::Finite,
        targetPosition,
        speed,
        outMotionId);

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
        motor->status.state != MotorState::Idle)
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

    if (!motor->backend->run(
            motor->backendHandle,
            dir,
            speed))
    {
        return false;
    }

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
        if (motor.registered && motor.status.state != MotorState::Idle) return true;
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