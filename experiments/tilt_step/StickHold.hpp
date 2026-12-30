#pragma once

#include "flight/Phase.hpp"

#include <cstdint>
#include <string>

// Over the center of the stick or under it.
enum class StickSide { Over, Under };

struct StickHoldReport {
    double heldS = 0.0;
    // Mean tilt over the second half of the hold, degrees along the axis.
    double tiltDegrees = 0.0;
    // Place on the axis when the stick was released and when the coast is over, px from the start.
    double releasedPx = 0.0;
    double endPx = 0.0;
    bool measured = false;
};

// Holds the roll or pitch stick off the center, so in Angle mode the drone keeps a constant tilt
// and flies along the axis, then centers it and lets the drone coast. The hold laws keep the
// height, and the place on the other axis when the model knows it.
class StickHold : public Phase {
public:
    StickHold(std::string name, const PlantModel& model, HorizontalAxis axis, StickSide side, uint16_t offset, double heightPx);

    const char* name() const override { return name_.c_str(); }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const StickHoldReport& report() const { return report_; }

private:
    void sample(const PlantState& state);

    std::string name_;
    HorizontalAxis axis_;
    HorizontalAxis other_;
    bool otherKnown_;
    uint16_t heldStick_;
    double heightPx_;
    double placePx_ = 0.0;
    double tiltSum_ = 0.0;
    int tiltCount_ = 0;
    uint64_t lastSeenUs_ = 0;
    bool released_ = false;
    StickHoldReport report_;
};
