#include "MotionPlanner.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mm {
namespace {

uint64_t saturatingAdd(uint64_t a, uint64_t b) {
    
    if (b > std::numeric_limits<uint64_t>::max() - a) {
        return std::numeric_limits<uint64_t>::max();
    }

    return a + b;
}

uint64_t saturatingMultiply(uint64_t a, uint64_t b) {

    if (a != 0 && b > std::numeric_limits<uint64_t>::max() / a) {
        return std::numeric_limits<uint64_t>::max();
    }

    return a * b;
}

uint64_t twiceAccelerationDistance(uint32_t acceleration, uint32_t steps) {

    return saturatingMultiply(
        saturatingMultiply(2, acceleration),
        steps
    );
}

uint64_t square(uint32_t value) {

    return static_cast<uint64_t>(value) * value;
}



} // namespace

bool MotionPlanner::setCruiseSpeed(uint32_t stepsPerSecond) {

    if (stepsPerSecond == 0) {
        return false;
    }

    requestedCruiseSpeed_.store(
        stepsPerSecond,
        std::memory_order_release
    );

    return true;
}

void MotionPlanner::updateCruiseSpeed(uint32_t stepIndex, uint32_t cruiseSpeed) {

    rebaseProfile(
        stepIndex,
        normalSpeedSquared(stepIndex),
        cruiseSpeed
    );
}

void MotionPlanner::rebaseProfile(uint32_t stepIndex, uint64_t currentSpeedSquared, uint32_t cruiseSpeed) {

    profileStartIndex_ = stepIndex;
    profileStartSpeedSquared_ = currentSpeedSquared;
    appliedCruiseSpeed_ = cruiseSpeed;

    const uint64_t cruiseSquared = square(cruiseSpeed);

    if (continuous_) {

        peakSpeedSquared_ =
            std::max(currentSpeedSquared, cruiseSquared);

        return;
    }

    const uint32_t remainingSteps =
        stepIndex < totalSteps_
            ? totalSteps_ - stepIndex
            : 0;

    const long double a = config_.acceleration;
    const long double d = config_.deceleration;
    const long double distance = remainingSteps;
    const long double v0Squared = currentSpeedSquared;

    const long double triangularPeakSquared =
        d * (v0Squared + 2.0L * a * distance) /
        (a + d);

    const uint64_t calculatedPeakSquared =
        triangularPeakSquared >=
            static_cast<long double>(cruiseSquared)
                ? cruiseSquared
                : static_cast<uint64_t>(
                    triangularPeakSquared);

    peakSpeedSquared_ =
        std::max(
            currentSpeedSquared,
            calculatedPeakSquared);
}

bool MotionPlanner::begin(uint32_t steps, const MotionConfig& config) {

    continuous_ = false;
    active_ = false;
    stopping_ = false;
    stopRequested_.store(false, std::memory_order_relaxed);

    if (steps == 0 ||
        config.startSpeed == 0 ||
        config.cruiseSpeed == 0 ||
        config.acceleration == 0 ||
        config.deceleration == 0 ||
        config.brakeAcceleration == 0) {
        return false;
    }

    config_ = config;

    if (config_.startSpeed > config_.cruiseSpeed) {
        config_.startSpeed = config_.cruiseSpeed;
    }

    totalSteps_ = steps;
    plannedSteps_ = steps;

    const uint64_t cruiseSpeedSquared = square(config_.cruiseSpeed);
    const uint64_t requestedStartSpeedSquared = square(config_.startSpeed);

    // The initial speed must be low enough to decelerate to zero
    // within this move's distance.
    const uint64_t maximumFeasibleStartSpeedSquared =
        twiceAccelerationDistance(config_.deceleration, steps);

    effectiveStartSpeedSquared_ =
        std::min(requestedStartSpeedSquared,
                 maximumFeasibleStartSpeedSquared);

    profileStartIndex_ = 0;
    profileStartSpeedSquared_ = effectiveStartSpeedSquared_;
    appliedCruiseSpeed_ = config_.cruiseSpeed;

    requestedCruiseSpeed_.store(
        config_.cruiseSpeed,
        std::memory_order_release
    );                 

    // Solve the intersection of:
    //   v² = v0² + 2*a*x
    //   v² = 2*d*(distance-x)
    //
    // This gives the peak speed squared for a triangular profile.
    // A longer move can reach cruise speed, producing a trapezoid.
    const long double a = config_.acceleration;
    const long double d = config_.deceleration;
    const long double distance = steps;
    const long double v0Squared = effectiveStartSpeedSquared_;

    const long double triangularPeakSquared =
        d * (v0Squared + 2.0L * a * distance) / (a + d);

    const uint64_t calculatedPeakSquared =
        triangularPeakSquared >=
                static_cast<long double>(cruiseSpeedSquared)
            ? cruiseSpeedSquared
            : static_cast<uint64_t>(triangularPeakSquared);

    peakSpeedSquared_ =
        std::max(effectiveStartSpeedSquared_,
                 calculatedPeakSquared);

    if (config_.pendulum) {
        // v² = 4*V²*x*(1-x), x = travelled fraction. Maximum |a| = 2*V²/d.
        // Precompute a Q48 reciprocal; no floating point or division per pulse.
        pendulumPhaseScale_ = (uint64_t{1} << 48) / steps;
        pendulumPeakSquared_ = std::min(cruiseSpeedSquared,
            uint64_t(std::min(config_.acceleration, config_.deceleration)) * steps / 2);
    } else {
        pendulumPhaseScale_ = pendulumPeakSquared_ = 0;
    }

    active_ = true;

    return true;
}

bool MotionPlanner::beginContinuous(const MotionConfig& config) {

    active_ = false;
    stopping_ = false;
    continuous_ = true;

    stopRequested_.store(
        false, std::memory_order_relaxed);

    if (config.startSpeed == 0 ||
        config.cruiseSpeed == 0 ||
        config.acceleration == 0 ||
        config.deceleration == 0 ||
        config.brakeAcceleration == 0) {
        return false;
    }

    config_ = config;
    config_.pendulum = false;
    pendulumPhaseScale_ = pendulumPeakSquared_ = 0;

    config_.startSpeed = std::min(
        config_.startSpeed,
        config_.cruiseSpeed);

    totalSteps_ = 0;
    plannedSteps_ = 0;

    effectiveStartSpeedSquared_ =
        square(config_.startSpeed);

    peakSpeedSquared_ =
        square(config_.cruiseSpeed);

    profileStartIndex_ = 0;
    profileStartSpeedSquared_ =
        effectiveStartSpeedSquared_;

    appliedCruiseSpeed_ = config_.cruiseSpeed;

    requestedCruiseSpeed_.store(
        config_.cruiseSpeed,
        std::memory_order_release);

    stopStartIndex_ = 0;
    stopSteps_ = 0;
    stopStartSpeedSquared_ = 0;

    active_ = true;

    return true;
}

void MotionPlanner::requestStop() {

    stopRequested_.store(true, std::memory_order_release);
}

MotionSample MotionPlanner::sample(uint32_t stepIndex) {

    if (!active_) {
        return {0, true};
    }

    if ((!continuous_ || stopping_) &&
        stepIndex >= plannedSteps_) {

        active_ = false;
        return {0, true};
    }

    if (!stopping_) {
        const uint32_t requestedSpeed =
            requestedCruiseSpeed_.load(std::memory_order_acquire);

        if (requestedSpeed != appliedCruiseSpeed_) {
            updateCruiseSpeed(stepIndex, requestedSpeed);
        }
    }
    // The step generator notices the stop request and establishes
    // the braking profile at the next step it is about to generate.
    if (!stopping_ &&
        stopRequested_.load(std::memory_order_acquire)) {

        stopStartIndex_ = stepIndex;
        stopStartSpeedSquared_ = normalSpeedSquared(stepIndex);

        activeBrakeAcceleration_ = continuous_ ? config_.brakeAcceleration :
            std::max(config_.brakeAcceleration, config_.deceleration);
        const uint64_t denominator = static_cast<uint64_t>(2) * activeBrakeAcceleration_;

        if (stopStartSpeedSquared_ == 0) {
            stopSteps_ = 0;
        } else {
        const uint64_t brakingSteps =
            stopStartSpeedSquared_ / denominator +
            (stopStartSpeedSquared_ % denominator != 0);

            const uint64_t maximumSteps =
                continuous_ ? std::numeric_limits<uint32_t>::max() - stepIndex : totalSteps_ - stepIndex;

            stopSteps_ = static_cast<uint32_t>(
                std::min(brakingSteps, maximumSteps)
            );
        }

        plannedSteps_ = stopStartIndex_ + stopSteps_;
        stopping_ = true;
    }

    if ((!continuous_ || stopping_) &&
        stepIndex >= plannedSteps_) {

        active_ = false;
        return {0, true};
    }

    if (stopping_) {
        const uint32_t brakingStep = stepIndex - stopStartIndex_;

        const uint64_t speedReduction =
            twiceAccelerationDistance(activeBrakeAcceleration_,
                                       brakingStep);

        const uint64_t speedSquared =
            speedReduction >= stopStartSpeedSquared_
                ? 0
                : stopStartSpeedSquared_ - speedReduction;

        return {speedSquared, false};
    }

    return {normalSpeedSquared(stepIndex), false};
}
 
uint64_t MotionPlanner::normalSpeedSquared(uint32_t stepIndex) const {

    if (!continuous_ && stepIndex >= totalSteps_) {
        return 0;
    }

    const uint32_t profileSteps =
        stepIndex - profileStartIndex_;

    const uint64_t accelerationLimit =
        saturatingAdd(
            profileStartSpeedSquared_,
            twiceAccelerationDistance(
                config_.acceleration,
                profileSteps
            )
        );

    const uint64_t decelerationLimit =
        continuous_
            ? std::numeric_limits<uint64_t>::max()
            : twiceAccelerationDistance(
                config_.deceleration,
                totalSteps_ - stepIndex
            );

    uint64_t speedLimit = peakSpeedSquared_;

    if (profileStartSpeedSquared_ >
        square(appliedCruiseSpeed_)) {

        const uint64_t reduction =
            twiceAccelerationDistance(
                config_.deceleration,
                profileSteps
            );

        const uint64_t cruiseSquared =
            square(appliedCruiseSpeed_);

        const uint64_t transitionLimit =
            reduction >=
                profileStartSpeedSquared_ - cruiseSquared
                ? cruiseSquared
                : profileStartSpeedSquared_ - reduction;

        speedLimit = std::min(
            speedLimit, transitionLimit);
    }

    if (config_.pendulum) {
        constexpr uint64_t one = uint64_t{1} << 16;
        const uint64_t x = std::min(one, (uint64_t(stepIndex) * pendulumPhaseScale_ + (uint64_t{1} << 31)) >> 32);
        const uint64_t factor = (4 * x * (one - x)) >> 16;
        // Split the multiplication so even a full uint64_t peak cannot overflow.
        const uint64_t curved = (pendulumPeakSquared_ >> 16) * factor +
            ((pendulumPeakSquared_ & (one - 1)) * factor >> 16);
        speedLimit = std::min(speedLimit, std::max(effectiveStartSpeedSquared_, curved));
    }

    return std::min({speedLimit, accelerationLimit, decelerationLimit});
}

bool MotionPlanner::isStopping() const {

    return stopping_;
}

uint32_t MotionPlanner::plannedSteps() const {
    return plannedSteps_;
}

} // namespace mm