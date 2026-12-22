#pragma once

#include <cstdint>

#include "core/module/MoonModule.h"
#include "motor/util/MotorSwitches.h"
#include "motor/util/MotorProgramLock.h"


namespace mm {    

    using MotorId = uint16_t;
    constexpr MotorId InvalidMotorId = 0;

    using MotionId = uint64_t;
    constexpr MotionId InvalidMotionId = 0;
        
    enum class MotorState : uint8_t {

        Idle, Moving, Stopping, Error
    };

    enum class MotorBackendType : uint8_t {
        Rmt,
        Mcpwm,
        Count
    };

    struct MotorConfig {

        int8_t stepPin = -1;
        int8_t dirPin = -1;

        uint32_t maxSpeed = 5000;
        uint32_t acceleration = 1000;
        uint32_t deceleration = 1000;
        uint32_t brakeAcceleration = 1000;

        MotorBackendType backendType = MotorBackendType::Rmt;
        bool invertDirection = false;
        MotorSwitchConfig switches{};
    };

    // Electrical DIR polarity only; service coordinates and pulse feedback remain logical.
    constexpr uint32_t motorDirectionLevel(int direction, bool inverted) {
        return (direction > 0) != inverted ? 1u : 0u;
    }

    /// Optional per-move limits in steps/s and steps/s²; zero keeps the registered default.
    struct MotionProfile {
        uint32_t startSpeed = 0;
        uint32_t acceleration = 0;
        uint32_t deceleration = 0;
        uint32_t brakeAcceleration = 0;
        bool pendulum = false;  // Finite move only; ordinary profiles are unchanged.
    };

    enum class MotionMode : uint8_t {
        None,
        Finite,
        Continuous
    };

    enum class MotionCompletion : uint8_t {

        None,
        Completed,
        Stopped,
        Aborted,
        Fault
    };    

    struct MotionCompletionResult {

        MotionId id = InvalidMotionId;

        MotionCompletion reason =
            MotionCompletion::None;

        int32_t targetPosition = 0;

        int32_t finalPosition = 0;
        MotorSwitch switchHit = MotorSwitch::None;
    };    

    struct MotorStatus {

        MotorState state = MotorState::Idle;

        MotionMode mode = MotionMode::None;

        int32_t position = 0;

        int32_t targetPosition = 0;

        uint32_t speed = 0;

        MotionId activeMotionId = InvalidMotionId;

        MotionCompletionResult lastCompletion{};
    };

    class MotorBackend {
    public:

        virtual ~MotorBackend() = default;

        virtual bool init(const MotorConfig&, void*& outHandle) = 0;

        virtual bool move(void*, int32_t, uint32_t) = 0;

        virtual bool moveProfile(void*, int32_t, uint32_t, const MotionProfile&) { return false; }

        virtual bool run(void*, int8_t, uint32_t) = 0;

        virtual bool stop(void*) = 0;

        /// Terminate pulse output without a braking profile.
        virtual bool abort(void*) = 0;

        virtual bool poll(void*, int32_t&, bool&) = 0;

        virtual void deinit(void*) = 0;

        virtual bool setSpeed(void* handle, uint32_t stepsPerSecond) = 0;
    };

    class MotorService : public MoonModule {
    public:

        ModuleRole role() const MM_NONBLOCKING override { return ModuleRole::Service; };

        MotorService() = default;
        ~MotorService() override;

        MotorService(const MotorService&) = delete;
        MotorService& operator=(const MotorService&) = delete;

        static MotorService* instance() {
            return instance_;
        }

        bool userEditable() const override { return !isWiredByCode(); }
        void setup() override;
        void prepare() override { if (isWiredByCode()) instance_ = this; }

        void release() override;

        void tick() MM_NONBLOCKING override;

        bool registerMotor(const MotorConfig& config, MotorId& outId);
        
        void unregisterMotor(MotorId id);

        bool setSpeed(MotorId id, uint32_t speed);

        bool getStatus(MotorId id, MotorStatus& outStatus) const;

        /// Reset idle step coordinates without changing hardware or historical completions.
        bool rebaseIdlePosition(MotorId id, int32_t expectedPosition);

bool moveTo(
    MotorId id,
    int32_t targetPosition,
    uint32_t speed,
    MotionId* outMotionId = nullptr, const MotionProfile* profile = nullptr);

bool run(
    MotorId id,
    int8_t dir,
    uint32_t speed,
    MotionId* outMotionId = nullptr);

        bool getSwitches(MotorId id, MotorSwitchState& state) const;
        bool beginHoming(MotorId id);
        void endHoming(MotorId id);
        bool homeMove(MotorId id, int32_t target, uint32_t speed, MotorSwitch stopAt, MotionId& motionId);
        bool stop(MotorId id);
        bool abort(MotorId id);
        bool anyMotionActive() const;

        bool allowsMutation(const MoonModule&, const char*) const override {
            return !anyMotionActive() && !MotorProgramLock::held();
        }

bool getMotionCompletion(
    MotorId id,
    MotionId motionId,
    MotionCompletionResult& result) const;


protected:

    void setBackend(
        MotorBackendType type,
        MotorBackend& backend) {

        const auto index = static_cast<uint8_t>(type);

        if (index < static_cast<uint8_t>(MotorBackendType::Count)) {
            backends_[index] = &backend;
        }
    }

    private:

        inline static MotorService* instance_ = nullptr;

        static constexpr uint8_t MaxMotors = 8;

        struct MotorRecord {

            bool registered = false;
            MotorId id = InvalidMotorId;

            MotorConfig config{};
            MotorStatus status{};

            int8_t direction = 0;
            bool homing = false;
            MotorSwitch homeSwitch = MotorSwitch::None;
            MotorBackend* backend = nullptr;
            void* backendHandle = nullptr;
        };

        MotorBackend* backends_[
            static_cast<uint8_t>(MotorBackendType::Count)]{};

        MotorRecord motors_[MaxMotors]{};

        MotorId nextId_ = 1;

inline static MotionId nextMotionId_ = 1;

MotionId allocateMotionId();

void beginMotion(
    MotorRecord& motor,
    MotionMode mode,
    int32_t targetPosition,
    uint32_t speed,
    MotionId* outMotionId);

void finishMotion(
    MotorRecord& motor,
    MotionCompletion reason);        

        static bool readSwitches(const MotorConfig& config, MotorSwitchState& state);
        static MotorSwitch blockingSwitch(const MotorSwitchState& state, int8_t direction);
        bool moveToImpl(MotorRecord& motor, int32_t target, uint32_t speed, MotionId* outMotionId,
                        const MotionProfile* profile, MotorSwitch homeSwitch);
        MotorRecord* findMotor(MotorId id);

        const MotorRecord* findMotor(MotorId id) const;
        
        MotorId allocateId();

        MotorBackend* backendFor(MotorBackendType type) const {

            const auto index = static_cast<uint8_t>(type);

            if (index >= static_cast<uint8_t>(MotorBackendType::Count)) {
                return nullptr;
            }

            return  backends_[index];
        }


    };

} // namespace mm