#pragma once

#include "flight/Phase.hpp"

#include <cstdint>

// Where the drone was seen lifting.
struct LiftSeen {
    bool seen = false;
    uint16_t throttle = 0;
};

// A pilot's liftoff: from 0 the throttle rises at kCountsPerSecond until the drone is seen lifting,
// a valid visual height (a rise of 1 px), as a pilot sees it; the jolt of a fast stick moves the
// points less. The phase ends there, on that throttle. Full throttle without it fails the run.
// Slower ramps keep the drone on the ground for long: it skates, and its front seems to catch the grass
// (1246631262812).
class LiftRamp : public Phase {
public:
    const char* name() const override { return "lift_ramp"; }
    std::string intent() const override;
    void start(uint64_t nowUs) override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const LiftSeen& seen() const { return seen_; }
    // The drone answers the stick late, so it really lifted within [regionStart, seen().throttle].
    uint16_t regionStart() const;

    static constexpr double kCountsPerSecond = 1000.0;
    static constexpr uint16_t kRegionCounts = 1000;

private:
    PhaseStatus rise(const PlantState& state);

    double throttle_ = 0.0;
    uint64_t lastUs_ = 0;
    LiftSeen seen_;
};
