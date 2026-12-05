#pragma once

#include "experiments/throttle_step/LiftRamp.hpp"

#include <cstdint>

// Takes the drone that has just left the ground up out of its cushion: from the throttle it was
// seen lifting at, the throttle rises by kStepCounts every kStepUs while the drone climbs slower
// than kClimbPxPerSecond, until the height reaches kTargetPx (limit kLimitUs, else the run fails).
class ClimbOut : public Phase {
public:
    explicit ClimbOut(const LiftRamp& lift) : lift_(lift) {}

    const char* name() const override { return "climb_out"; }
    std::string intent() const override;
    void start(uint64_t nowUs) override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    uint16_t throttle() const { return throttle_; }

    static constexpr uint16_t kStepCounts = 200;
    static constexpr uint64_t kStepUs = 500000;
    static constexpr double kTargetPx = 5.0;
    static constexpr double kClimbPxPerSecond = 0.5;
    static constexpr uint64_t kLimitUs = 15000000;

private:
    const LiftRamp& lift_;
    uint16_t throttle_ = 0;
    uint64_t lastStepUs_ = 0;
};
