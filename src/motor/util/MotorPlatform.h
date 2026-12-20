#pragma once
#include <cstdint>

namespace mm {
class MotorBackend;
enum class MotorBackendType : uint8_t;
MotorBackend* motorBackend(MotorBackendType type);
uint32_t motorRandom();
// Configured and released by MotorService; reads occur in the scheduler task.
bool motorSwitchInit(int8_t pin, bool pullUp, bool pullDown);
void motorSwitchRelease(int8_t pin);
bool motorSwitchRead(int8_t pin, bool& high);
} // namespace mm
