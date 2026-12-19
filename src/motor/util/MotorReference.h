#pragma once

#include "core/module/MoonModule.h"
#include "core/module/Scheduler.h"

#include <cstring>

namespace mm {

inline MoonModule* findMotorModule(
    MoonModule* root,
    const char* name,
    ModuleRole role)
{
    if (!root || !name || !*name)
        return nullptr;

    for (uint8_t i = 0; i < root->childCount(); ++i) {

        auto* module = root->child(i);

        if (module &&
            module->role() == role &&
            std::strcmp(module->name(), name) == 0)
        {
            return module;
        }
    }

    return nullptr;
}

inline bool motorDriverClaimed(
    const MoonModule* root,
    const MoonModule* requester,
    const char* driverName)
{
    if (!root)
        return false;

    if (root != requester &&
        root->claimsMotorDriver(driverName))
    {
        return true;
    }

    for (uint8_t i = 0; i < root->childCount(); ++i) {

        if (motorDriverClaimed(
                root->child(i),
                requester,
                driverName))
        {
            return true;
        }
    }

    return false;
}

inline bool motorDriverAvailable(
    const MoonModule* requester,
    const char* driverName)
{
    if (!driverName || !*driverName)
        return false;

    auto* scheduler = Scheduler::instance();

    if (!scheduler)
        return false;

    return
        !motorDriverClaimed(
            scheduler->topOfType("MotorEffects"),
            requester,
            driverName) &&

        !motorDriverClaimed(
            scheduler->topOfType("Kinematics"),
            requester,
            driverName);
}

} // namespace mm