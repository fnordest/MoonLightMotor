#include "motor/util/MotorPlatform.h"
#include "platform/esp32/platform_esp32_rmtmotor.h"
#include "platform/esp32/platform_esp32_mcpwm.h"
#include "esp_random.h"
#include "driver/gpio.h"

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
bool motorSwitchInit(int8_t pin, bool pullUp, bool pullDown) {
    if (!GPIO_IS_VALID_GPIO(pin)) return false;
    gpio_config_t config{};
    config.pin_bit_mask = uint64_t(1) << pin;
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = pullUp ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    config.pull_down_en = pullDown ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;
    return gpio_config(&config) == ESP_OK;
}
void motorSwitchRelease(int8_t pin) { if (GPIO_IS_VALID_GPIO(pin)) gpio_reset_pin(static_cast<gpio_num_t>(pin)); }
bool motorSwitchRead(int8_t pin, bool& high) {
    if (!GPIO_IS_VALID_GPIO(pin)) return false;
    high = gpio_get_level(static_cast<gpio_num_t>(pin)) != 0;
    return true;
}
} // namespace mm
