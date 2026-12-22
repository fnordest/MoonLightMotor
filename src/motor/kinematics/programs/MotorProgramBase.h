#pragma once

#include "core/module/MoonModule.h"
#include <cstdint>
#include <cstring>

namespace mm {

// Snapshot only: programs never receive motor/service pointers or motion IDs.
struct MotorProgramContext {
    static constexpr uint8_t MaxAxes = 3;
    struct Axis { double position = 0.0, stepsPerUnit = 0.0; bool idle = false; double minimum = 0.0, maximum = 0.0; };
    Axis axes[MaxAxes]{};
    uint8_t count = 0;
    bool linear = false; // one bounded virtual master axis, otherwise independent rotary axes
    int64_t nowUs = 0, requestedUs = 0;
};

// Wait: retry on a later idle tick. Move: propose a finite target. Settled:
// no more requests for this axis until the next begin(). Fault: abort the host.
enum class ProgramStep : uint8_t { Wait, Move, Settled, Fault };

struct MotorProgramMove {
    double target = 0.0, speedPercent = 0.0;
    uint32_t durationMs = 0; // zero: speedPercent; nonzero: timed pendulum (250–10000 ms)
    bool pendulum = false;
};

/// A program proposes finite moves; its host owns execution and completion.
/// Selecting a tab, enabling a child or loading stored state never starts motion.
class MotorProgramBase : public MoonModule {
public:
    ModuleRole role() const MM_NONBLOCKING override { return ModuleRole::MotorProgram; }
    void defineControls() override {
        controls_.addButton("start");
        controls_.setLive(controls_.count() - 1);
    }
    void onControlChanged(const char* name) override {
        if (name && !std::strcmp(name, "start") && effectivelyEnabled()) startRequested_ = true;
    }
    void onEnabled(bool enabled) override { if (!enabled) cancelStart(); }
    void release() override { cancelStart(); MoonModule::release(); }

    bool linearHost() const {
        return parent() && !std::strcmp(parent()->typeName(), "MasterSlave");
    }

    bool takeStart() { const bool requested = startRequested_; startRequested_ = false; return requested && effectivelyEnabled(); }
    void cancelStart() { startRequested_ = false; }
    virtual bool canStart() const = 0;
    virtual const char* unavailableMessage() const = 0;
    // On failure, begin must leave no active resources. A successful begin is paired
    // with end() after a controlled stop, or immediately after a fault/abort.
    virtual bool begin(const MotorProgramContext& context) = 0;
    virtual ProgramStep nextMove(uint8_t axis, const MotorProgramContext& context, MotorProgramMove& move) = 0;
    virtual void moved(uint8_t /*axis*/, double /*target*/, const MotorProgramMove& /*move*/) {}
    virtual void completed(uint8_t /*axis*/, int64_t /*nowUs*/) {}
    // Natural completion returns to the host default (clock tracking or stopped).
    // All axes settling does not itself finish a program: Gravity holds its pose.
    virtual bool finished(int64_t /*nowUs*/) const { return false; }
    virtual bool interrupted() const { return false; }
    virtual const char* programStatus() const = 0;
    virtual const char* faultMessage() const = 0;
    virtual void end() {}

private:
    bool startRequested_ = false;
};

} // namespace mm
