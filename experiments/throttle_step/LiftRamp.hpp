#pragma once

#include "flight/Phase.hpp"

#include <cstdint>
#include <vector>

// One leg of a lift ramp: the throttle rises at countsPerSecond up to `until`.
struct RampLeg {
    double countsPerSecond = 0.0;
    uint16_t until = kAxisMax;
};

// Where the drone was seen lifting: the throttle and how fast the stick was rising there.
struct LiftSeen {
    bool seen = false;
    uint16_t throttle = 0;
    double countsPerSecond = 0.0;
};

// A pilot's liftoff: from 0 the throttle rises through the legs until the drone is seen lifting,
// a valid visual height (a rise of 1 px), as a pilot sees it; the jolt of a fast stick moves the
// points less. The phase ends there, on that throttle. Reaching the end of the last leg without
// it fails the run.
class LiftRamp : public Phase {
public:
    explicit LiftRamp(std::vector<RampLeg> legs) : legs_(std::move(legs)) {}

    const char* name() const override { return "lift_ramp"; }
    std::string intent() const override;
    void start(uint64_t nowUs) override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const LiftSeen& seen() const { return seen_; }

private:
    PhaseStatus rise(const PlantState& state);

    std::vector<RampLeg> legs_;
    size_t leg_ = 0;
    double throttle_ = 0.0;
    uint64_t lastUs_ = 0;
    LiftSeen seen_;
};
