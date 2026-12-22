#pragma once
#include "core/util/ModuleFactory.h"
#include "core/services/MotorService.h"
#include "motor/layouts/MotorLayouts.h"
#include "motor/layouts/LinearMotorLayout.h"
#include "motor/layouts/RotaryMotorLayout.h"
#include "motor/drivers/MotorDrivers.h"
#include "motor/drivers/MotorDriver.h"
#include "motor/drivers/McpwmMotorDriver.h"
#include "motor/effects/MotorEffects.h"
#include "motor/layers/MotorEffectsLayer.h"
#include "motor/effects/JogEffect.h"
#include "motor/effects/RunEffect.h"
#include "motor/kinematics/Kinematics.h"
#include "motor/kinematics/layers/KinematicsLayer.h"
#include "motor/kinematics/layouts/MasterSlaveLayout.h"
#include "motor/kinematics/layouts/WatchtowerLayout.h"
#include "motor/kinematics/controllers/MasterSlave.h"
#include "motor/kinematics/controllers/Watchtower.h"
#include "motor/kinematics/programs/CrazyProgram.h"
#include "motor/kinematics/programs/GravityProgram.h"
#include "motor/kinematics/programs/ScriptProgram.h"

namespace mm {
inline void registerMotorModuleTypes() {
    ModuleFactory::registerType<MotorService>("MotorService");
    ModuleFactory::registerType<MotorLayout>("MotorLayout");
    ModuleFactory::registerType<LinearMotorLayout>("LinearMotorLayout");
    ModuleFactory::registerType<RotaryMotorLayout>("RotaryLayout");
    ModuleFactory::registerType<MotorDrivers>("MotorDrivers");
    ModuleFactory::registerType<MotorDriver>("MotorDriver");
    ModuleFactory::registerType<McpwmMotorDriver>("McpwmMotorDriver");
    ModuleFactory::registerType<MotorEffects>("MotorEffects");
    ModuleFactory::registerType<MotorLayer>("MotorLayer");
    ModuleFactory::registerType<JogEffect>("JogEffect");
    ModuleFactory::registerType<RunEffect>("RunEffect");
    ModuleFactory::registerType<Kinematics>("Kinematics");
    ModuleFactory::registerType<KinematicsLayer>("KinLayer");
    ModuleFactory::registerType<MasterSlaveLayout>("MSLayout");
    ModuleFactory::registerType<WatchtowerLayout>("ClockLayout");
    ModuleFactory::registerType<MasterSlave>("MasterSlave");
    ModuleFactory::registerType<Watchtower>("Watchtower");
    ModuleFactory::registerType<CrazyProgram>("CrazyProgram");
    ModuleFactory::registerType<GravityProgram>("GravityProgram");
    ModuleFactory::registerType<ScriptProgram>("ScriptProgram");
}
} // namespace mm
