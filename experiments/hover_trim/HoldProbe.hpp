#pragma once

#include "flight/Phase.hpp"
#include "phases/AcquireHover.hpp"
#include "phases/HeightRamp.hpp"

#include <cstdint>
#include <optional>

// How the height behaved in the judged window against the band around the target.
enum class HoldVerdict { None, InBand, OneSided, Oscillating };

const char* verdictText(HoldVerdict verdict);

// What the hold showed. Times are from the moment the reference reached the target.
struct HoldReport {
    double startPx = 0.0;
    double targetPx = 0.0;
    // How far the height went past the target on the side away from the start.
    double overshootPx = 0.0;
    // Last time the height was outside the band; 0 when it never left it.
    double settleS = 0.0;
    // The judged window at the end of the hold.
    double minPx = 0.0;
    double maxPx = 0.0;
    // Mean throttle at the end of the hold: the equilibrium throttle at the target height once
    // the drone has settled (the judged window no wider than the band).
    double holdThrottle = 0.0;
    bool settled = false;
    HoldVerdict verdict = HoldVerdict::None;
};

// From the acquired hover height the reference travels to the target height at a fixed speed,
// then the model's hold law keeps it there. The hold is judged on its
// end, when the arrival is over.
class HoldProbe : public Phase {
public:
    HoldProbe(const AcquireHover& hover, double targetPx) : hover_(hover), targetPx_(targetPx) {}

    const char* name() const override { return "hold_probe"; }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const HoldReport& report() const { return report_; }

private:
    void follow(const PlantState& state, PlantCommand& command);
    void sample(const PlantState& state, uint64_t sinceArrivalUs);
    HoldVerdict judge() const;

    const AcquireHover& hover_;
    double targetPx_;
    std::optional<HeightRamp> ramp_;
    uint64_t lastUs_ = 0;
    uint64_t arrivalUs_ = 0;
    HoldReport report_;
    bool judged_ = false;
    bool aboveRef_ = false;
    bool belowRef_ = false;
    bool inBandAll_ = true;
    double throttleSum_ = 0.0;
    int throttleCount_ = 0;
};
