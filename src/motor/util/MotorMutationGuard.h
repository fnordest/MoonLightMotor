#pragma once

#include "core/services/MotorService.h"
#include "motor/util/MotorProgramLock.h"
#include <cstring>

namespace mm {

/// Keep configuration fixed while any axis is active. Runtime commands still use their own motion guards.
inline bool motorMutationAllowed(const char* control) {
    const auto* service = MotorService::instance();
    if (!MotorProgramLock::held() && (!service || !service->anyMotionActive())) return true;
    if (!control) return false;
    const char* const runtime[] = {"speedMmPerSec", "distanceMm", "targetPositionMm", "resyncSpeedMmPerSec",
        "direction", "stop", "abort", "cue", "forward", "reverse", "start", "jogForward", "jogReverse",
        "runForward", "runReverse", "resync", "normal", "gravityDamping", "syncTime"};
    for (const char* name : runtime) if (std::strcmp(control, name) == 0) return true;
    return false;
}

} // namespace mm
