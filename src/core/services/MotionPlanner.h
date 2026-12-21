#pragma once

#include <atomic>
#include <cstdint>

namespace mm {

struct MotionConfig {
    
    uint32_t startSpeed = 100;
    uint32_t cruiseSpeed = 1000;
    uint32_t acceleration = 1000;
    uint32_t deceleration = 1000;
    uint32_t brakeAcceleration = 1000;
    bool pendulum = false;  // Optional smooth finite-move velocity envelope.
};

struct MotionSample {

    uint64_t speedSquared = 0;
    bool complete = false;
};

struct MotionFeedback {

    // Number of STEP pulses already generated.
    uint32_t stepIndex = 0;

    // Speed currently applied by the pulse generator.
    uint64_t appliedSpeedSquared = 0;
};

class MotionPlanner {
public:



    bool begin(uint32_t steps, const MotionConfig& config);

    void requestStop();

    // stepIndex is zero-based: the index of the next pulse to generate.
    MotionSample sample(uint32_t stepIndex);

    MotionSample sample(const MotionFeedback& feedback);

    // May grow after an explicit stop request.
    uint32_t plannedSteps() const;

    bool isStopping() const;

    bool setCruiseSpeed(uint32_t stepsPerSecond);

    bool beginContinuous(const MotionConfig& config);



private:

    uint64_t normalSpeedSquared(uint32_t stepIndex) const;

    uint32_t totalSteps_ = 0;
    uint32_t plannedSteps_ = 0;

    MotionConfig config_{};

    uint64_t effectiveStartSpeedSquared_ = 0;
    uint64_t peakSpeedSquared_ = 0;
    uint64_t pendulumPhaseScale_ = 0, pendulumPeakSquared_ = 0;

    std::atomic<bool> stopRequested_{false};

    bool active_ = false;
    bool stopping_ = false;
    bool continuous_ = false;
    

    uint32_t stopStartIndex_ = 0;
    uint32_t stopSteps_ = 0;
    uint32_t activeBrakeAcceleration_ = 0;
    uint64_t stopStartSpeedSquared_ = 0;
    
    void updateCruiseSpeed(uint32_t stepIndex, uint32_t cruiseSpeed);

    void rebaseProfile(uint32_t stepIndex, uint64_t currentSpeedSquared, uint32_t cruiseSpeed);


    uint32_t profileStartIndex_ = 0;
    uint64_t profileStartSpeedSquared_ = 0;
    uint32_t appliedCruiseSpeed_ = 0;

    std::atomic<uint32_t> requestedCruiseSpeed_{0};

    
};

}