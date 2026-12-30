#pragma once

#include "flight/Phase.hpp"

#include <cstdint>

// How the height behaved in the judged window against the band around the target.
enum class HoldVerdict { None, InBand, OneSided, Oscillating };

const char* verdictText(HoldVerdict verdict);

// What the hold showed.
struct HoldReport {
    double targetPx = 0.0;
    // The judged window at the end of the hold.
    double minPx = 0.0;
    double maxPx = 0.0;
    // Mean throttle at the end of the hold: the equilibrium throttle at the target height once
    // the drone has settled (the judged window no wider than the band).
    double holdThrottle = 0.0;
    bool settled = false;
    HoldVerdict verdict = HoldVerdict::None;
};

// From the start position the model's hold law keeps the target height. The hold is judged on
// its end.
class HoldProbe : public Phase {
public:
    explicit HoldProbe(double targetPx) { report_.targetPx = targetPx; }

    const char* name() const override { return "hold_probe"; }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const HoldReport& report() const { return report_; }

private:
    void sample(const PlantState& state);
    HoldVerdict judge() const;

    HoldReport report_;
    bool judged_ = false;
    bool aboveRef_ = false;
    bool belowRef_ = false;
    bool inBandAll_ = true;
    double throttleSum_ = 0.0;
    int throttleCount_ = 0;
};
