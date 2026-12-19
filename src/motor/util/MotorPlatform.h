#pragma once
#include <cstdint>

namespace mm {
class MotorBackend;
enum class MotorBackendType : uint8_t;
MotorBackend* motorBackend(MotorBackendType type);
uint32_t motorRandom();
} // namespace mm
