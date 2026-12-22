#pragma once
#include "core/moonlive/MoonLiveScript.h"
#include <limits>

namespace mm::moonlive {
inline constexpr const char* kMotorProgramTemplate = R"ML(class Sweep {
    int nextDelta() {
        if (moveIndex >= 6) { return 0; }
        int distance = 3000;
        if (linear == 1) { distance = 300; }
        if (mod(moveIndex + axis, 2) == 0) {
            if (maxDelta >= distance) { return distance; }
            return max(-distance, minDelta);
        }
        if (minDelta <= -distance) { return -distance; }
        return min(distance, maxDelta);
    }
    int moveSpeed() { return 20; }
    int moveMs() { return 0; }
}
)ML";
inline constexpr const char* kMotorProgramPick[3] = {kScriptDir, kServiceExt, kMotorProgramTemplate};

inline SysVarTable motorProgramSysVars() {
    SysVarTable t;
    const char* const names[] = {"axis", "axisCount", "linear", "position", "minDelta", "maxDelta", "moveIndex", "elapsedMs"};
    for (uint8_t i = 0; i < 8; ++i) t.add({names[i], SysVarKind::Arena, static_cast<uint8_t>(kCtrlBytes + i * 4)});
    return t;
}

inline const BuiltinTable& motorProgramBuiltins() {
    static const BuiltinTable table = [] {
        BuiltinTable t;
        addCommonBuiltins(t);
        // Script-defined UI controls are not supported by this binding.
        uint8_t count = 0;
        for (uint8_t i = 0; i < t.count; ++i) {
            const auto& b = t.items[i];
            if (std::strcmp(b.name, "addControl") && std::strcmp(b.name, "addSelect")) t.items[count++] = b;
        }
        t.count = count;
        return t;
    }();
    return table;
}

inline bool motorProgramReady(const MoonLive& engine) {
    if (!engine.ok()) return false;
    for (const char* name : {"nextDelta", "moveSpeed", "moveMs"})
        if (!engine.hasEntry(name) || engine.retTypeOf(name) != RetType::Int) return false;
    return true;
}

inline int32_t motorProgramValue(MoonLive& engine, const char* name, uint32_t elapsedMs) {
    constexpr int32_t invalid = std::numeric_limits<int32_t>::min();
    for (uint8_t i = 0; i < kMaxScriptArgs; ++i) engine.writeSlot(scriptArgOffset(i), 0);
    return signedArg(engine.runValue(name, RetType::Int, static_cast<uint32_t>(invalid), nullptr, 0, 0, elapsedMs));
}
} // namespace mm::moonlive
