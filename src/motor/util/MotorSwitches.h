#pragma once
#include <cstdint>

namespace mm {
// GPIO inputs use logical axis directions, independent of electrical DIR polarity.
enum class MotorSwitch : uint8_t { None, Minimum, Maximum, Index, InputFault };
struct MotorSwitchConfig {
    int8_t minPin = -1, maxPin = -1, indexPin = -1;
    bool activeHigh = false;
    uint8_t pull = 0; // Auto, pull-up, pull-down, external
    bool operator==(const MotorSwitchConfig&) const = default;
    int8_t pin(MotorSwitch s) const {
        switch (s) {
            case MotorSwitch::Minimum: return minPin;
            case MotorSwitch::Maximum: return maxPin;
            case MotorSwitch::Index: return indexPin;
            default: return -1;
        }
    }
};
struct MotorSwitchState {
    bool minimum = false, maximum = false, index = false;
    bool valid = false;
    bool active(MotorSwitch s) const {
        return s == MotorSwitch::Minimum ? minimum : s == MotorSwitch::Maximum ? maximum : s == MotorSwitch::Index && index;
    }
};
inline const char* const motorSwitchPullOptions[] = {"Auto", "Pull-up", "Pull-down", "External"};
inline const char* motorSwitchText(int8_t pin, bool valid, bool active) {
    return pin < 0 ? "Not configured" : !valid ? "Unavailable" : active ? "Active" : "Released";
}
} // namespace mm
