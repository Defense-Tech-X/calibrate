#pragma once

#include "experiments/throttle_step/ClimbOut.hpp"

#include <cstdint>

// What the stop ramp saw: the throttle at the highest height (the climb stopped: the top of the
// balance band seen from above) and the throttle of the first clean descent.
struct ClimbStop {
    bool apexSeen = false;
    uint16_t apexThrottle = 0;
    double apexPx = 0.0;
    bool descentSeen = false;
    uint16_t descentThrottle = 0;
};

// From the climb-out throttle the stick goes down at kCountsPerSecond until the drone clearly
// descends (vertical speed at most kDescentPxPerSecond on a clean sample). The phase ends there,
// on that throttle. Throttle 0 without it fails the run.
class StopRamp : public Phase {
public:
    explicit StopRamp(const ClimbOut& climb) : climb_(climb) {}

    const char* name() const override { return "stop_ramp"; }
    std::string intent() const override;
    void start(uint64_t nowUs) override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const ClimbStop& seen() const { return seen_; }

    static constexpr double kCountsPerSecond = 100.0;
    static constexpr double kDescentPxPerSecond = -0.3;

private:
    const ClimbOut& climb_;
    uint16_t startThrottle_ = 0;
    uint16_t throttle_ = 0;
    ClimbStop seen_;
};
