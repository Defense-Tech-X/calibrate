#pragma once

#include "flight/Phase.hpp"
#include "phases/AcquireHover.hpp"
#include "phases/HeightRamp.hpp"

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

// From the acquired hover height the reference travels to the target at a fixed speed, then the
// model's hold law keeps it there. Done once the smoothed height has stayed in the band long enough.
class SettleAtHeight : public Phase {
public:
    SettleAtHeight(const AcquireHover& hover, double targetPx) : hover_(hover), targetPx_(targetPx) {}

    const char* name() const override { return "settle"; }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const SettleReport& report() const { return report_; }

private:
    void follow(const PlantState& state, PlantCommand& command);
    void smoothHeight(const VisualChannelReport& vertical);
    void watchBand(uint64_t nowUs);

    const AcquireHover& hover_;
    double targetPx_;
    std::optional<HeightRamp> ramp_;
    uint64_t lastUs_ = 0;
    uint64_t arrivalUs_ = 0;
    std::optional<double> smoothPx_;
    uint64_t lastHeightUs_ = 0;
    std::optional<uint64_t> inBandSinceUs_;
    SettleReport report_;
};
