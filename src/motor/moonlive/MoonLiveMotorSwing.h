#pragma once

#include "core/moonlive/MoonLiveScript.h"
#include "motor/kinematics/programs/MotorProgramMotion.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace mm::moonlive {

// A script supplies a bounded turning point and a desired half-period, not motor commands.
// Signed hundredths of the physical unit (degrees or mm) avoid fixed-point ambiguity.
inline constexpr const char* kGravityTemplate = R"ML(class Gravity {
    int nextAngle() {
        return dampedAngle;
    }

    int swingMs() {
        return halfPeriodMs;
    }
}
)ML";
inline constexpr const char* kGravityPick[3] = {kScriptDir, kServiceExt, kGravityTemplate};

inline SysVarTable motorSwingSysVars() {
    SysVarTable t;
    t.add({"axis", SysVarKind::Arena, kCtrlBytes});
    t.add({"displacement", SysVarKind::Arena, kCtrlBytes + 4});
    t.add({"damping", SysVarKind::Arena, kCtrlBytes + 8});
    t.add({"hourHalfMs", SysVarKind::Arena, kCtrlBytes + 12});
    t.add({"minuteHalfMs", SysVarKind::Arena, kCtrlBytes + 16});
    t.add({"swingIndex", SysVarKind::Arena, kCtrlBytes + 20});
    t.add({"dampedAngle", SysVarKind::Arena, kCtrlBytes + 24});
    t.add({"halfPeriodMs", SysVarKind::Arena, kCtrlBytes + 28});
    return t;
}

inline const BuiltinTable& motorSwingBuiltins() {
    static const BuiltinTable table = [] {
        BuiltinTable t;
        addCommonBuiltins(t);
        return t;
    }();
    return table;
}

inline bool motorSwingReady(const MoonLive& engine) {
    return engine.ok() && engine.hasEntry("nextAngle") && engine.retTypeOf("nextAngle") == RetType::Int &&
        engine.hasEntry("swingMs") && engine.retTypeOf("swingMs") == RetType::Int;
}

// Exact undamped pendulum period factor K(sin(A/2))/(pi/2), via AGM.
// Clamp near the unstable upright position to keep the theatrical drop finite.
inline int32_t motorSwingHalfPeriod(int32_t displacement, uint16_t baseMs, bool finalSwing) {
    constexpr double pi = 3.14159265358979323846;
    const double amplitude = std::min(165.0, std::abs(double(displacement)) / 100.0);
    double a = 1.0, b = std::cos(amplitude * pi / 360.0);
    for (uint8_t i = 0; i < 6; ++i) {
        const double next = (a + b) * 0.5;
        b = std::sqrt(a * b);
        a = next;
    }
    const double ms = baseMs / a * (finalSwing ? 0.5 : 1.0);
    return static_cast<int32_t>(std::lround(std::clamp(ms, 250.0, 10000.0)));
}

inline bool motorSwing(MoonLive& engine, uint8_t axis, int32_t displacement, uint8_t damping,
                       uint16_t hourHalfMs, uint16_t minuteHalfMs, uint8_t swingIndex,
                       int32_t& next, int32_t& durationMs, bool linear = false) {
    const int32_t limit = linear ? 1000000 : 18000;
    if (!motorSwingReady(engine) || axis > 1 || displacement < -limit || displacement > limit ||
        damping < 10 || damping > 90) return false;
    const int32_t damped = std::abs(displacement) <= (linear ? 1 : 50) ? 0 : -(displacement * damping) / 100;
    const uint16_t base = axis == 0 ? hourHalfMs : minuteHalfMs;
    const int32_t period = linear ? std::clamp<int32_t>(damped == 0 ? base / 2 : base, 250, 10000) :
        motorSwingHalfPeriod(displacement, base, damped == 0);
    const int32_t values[] = {axis, displacement, damping, hourHalfMs, minuteHalfMs, swingIndex, damped, period};
    for (uint8_t i = 0; i < 8; ++i) engine.writeSlot(kCtrlBytes + i * 4, values[i]);
    constexpr int32_t invalid = std::numeric_limits<int32_t>::min();
    next = signedArg(engine.runValue("nextAngle", RetType::Int, static_cast<uint32_t>(invalid)));
    durationMs = signedArg(engine.runValue("swingMs", RetType::Int, static_cast<uint32_t>(invalid)));
    if (durationMs < 250 || durationMs > 10000 || next < -limit || next > limit) return false;
    // Gravity's contract: each nonzero turning point crosses the bottom and loses amplitude.
    return next == 0 || (std::abs(next) < std::abs(displacement) && ((next < 0) != (displacement < 0)));
}

inline bool motorSwingProfile(const CoordinatedMotionPlanner::Axis& axis, int32_t durationMs,
                              CoordinatedMotionPlanner::Profile& profile) {
    return motorProgramTimedProfile(axis, durationMs, profile);
}

} // namespace mm::moonlive
