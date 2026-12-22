#pragma once
#include <cstdint>

namespace mm {

/// The scheduler owns program transitions. Hold configuration across idle gaps,
/// not just while a backend is emitting pulses. Multiple hosts may run independently.
class MotorProgramLock {
public:
    MotorProgramLock() = default;
    MotorProgramLock(const MotorProgramLock&) = delete;
    MotorProgramLock& operator=(const MotorProgramLock&) = delete;
    ~MotorProgramLock() { set(false); }

    void set(bool value) {
        if (value == held_) return;
        held_ = value;
        if (value) ++count_; else --count_;
    }

    static bool held() { return count_ != 0; }

private:
    inline static uint32_t count_ = 0;
    bool held_ = false;
};

} // namespace mm
