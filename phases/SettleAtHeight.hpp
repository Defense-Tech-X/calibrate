#pragma once

#include "flight/Phase.hpp"
#include "phases/HeightRamp.hpp"
#include "phases/Takeoff.hpp"

#include <cstdint>
#include <optional>

// How the drone came to rest at the target height. Times are from the moment the reference
// reached the target.
struct SettleReport {
    double startPx = 0.0;
    double targetPx = 0.0;
    // How far the smoothed height went past the target on the side away from the start.
    double overshootPx = 0.0;
    // When the smoothed height entered the band for good.
    double settleS = 0.0;
};

// From the height the takeoff ended at the reference travels to the target at a fixed speed, then the
// model's hold law keeps it there, over the place of the takeoff. Done once the smoothed height has stayed in the band long enough.
class SettleAtHeight : public Phase {
public:
    SettleAtHeight(const Takeoff& takeoff, double targetPx) : takeoff_(takeoff), targetPx_(targetPx) {}

    const char* name() const override { return "settle"; }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const SettleReport& report() const { return report_; }

private:
    void follow(const PlantState& state, PlantCommand& command);
    void smoothHeight(const VisualChannelReport& vertical);
    void watchBand(uint64_t nowUs);

    const Takeoff& takeoff_;
    double targetPx_;
    std::optional<HeightRamp> ramp_;
    uint64_t lastUs_ = 0;
    uint64_t arrivalUs_ = 0;
    std::optional<double> smoothPx_;
    uint64_t lastHeightUs_ = 0;
    std::optional<uint64_t> inBandSinceUs_;
    SettleReport report_;
};
