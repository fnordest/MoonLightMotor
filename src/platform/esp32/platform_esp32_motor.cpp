#include "motor/util/MotorPlatform.h"
#include "platform/esp32/platform_esp32_rmtmotor.h"
#include "platform/esp32/platform_esp32_mcpwm.h"
#include "esp_random.h"

namespace mm {
MotorBackend* motorBackend(MotorBackendType type) {
    static Esp32RmtMotorBackend rmt;
    static Esp32McpwmMotorBackend mcpwm;
    switch (type) {
        case MotorBackendType::Rmt: return &rmt;
        case MotorBackendType::Mcpwm: return &mcpwm;
        default: return nullptr;
    }
}
uint32_t motorRandom() { return esp_random(); }
} // namespace mm
