#pragma once

#include "experiments/throttle_step/LiftRamp.hpp"

#include <cstdint>

// What the stop ramp saw: the throttle at the highest height (the climb stopped: the top of the
// balance band seen from above) and the throttle on which the drone was seen going down.
struct ClimbStop {
    bool apexSeen = false;
    uint16_t apexThrottle = 0;
    double apexPx = 0.0;
    bool descentSeen = false;
    uint16_t descentThrottle = 0;
};

// The stick drops back to the start of the liftoff region (at or under the throttle the drone
// lifted on), then goes down at kCountsPerSecond until the height has stayed kDropPx under the
// highest one for kSustainUs: a descent a pilot sees, not one noisy sample. The phase ends there,
// on that throttle. Throttle 0 without it fails the run.
class StopRamp : public Phase {
public:
    explicit StopRamp(const LiftRamp& lift) : lift_(lift) {}

    const char* name() const override { return "stop_ramp"; }
    std::string intent() const override;
    void start(uint64_t nowUs) override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const ClimbStop& seen() const { return seen_; }

    static constexpr double kCountsPerSecond = 100.0;
    static constexpr double kDropPx = 2.0;
    static constexpr uint64_t kSustainUs = 500000;

private:
    bool descentSustained(double heightPx, uint64_t nowUs);

    const LiftRamp& lift_;
    uint16_t startThrottle_ = 0;
    uint16_t throttle_ = 0;
    bool belowApex_ = false;
    uint64_t belowApexSinceUs_ = 0;
    ClimbStop seen_;
};
