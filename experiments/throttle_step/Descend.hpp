#pragma once

#include "experiments/throttle_step/StopRamp.hpp"

#include <cstdint>

// Brings the drone down without a model: holds kBelowCounts under the throttle of the detected
// descent until the height is down to kTouchdownPx (or kLimitUs passes), then the stick goes down
// to 0 over kStickDownUs, as a pilot lowers it.
class Descend : public Phase {
public:
    explicit Descend(const StopRamp& stop) : stop_(stop) {}

    const char* name() const override { return "descend"; }
    std::string intent() const override;
    void start(uint64_t nowUs) override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    bool touchdownSeen() const { return touchdownSeen_; }

    static constexpr uint16_t kBelowCounts = 200;
    static constexpr double kTouchdownPx = 0.5;
    static constexpr uint64_t kLimitUs = 40000000;
    static constexpr uint64_t kStickDownUs = 2000000;

private:
    PhaseStatus stickDown(const PlantState& state);

    const StopRamp& stop_;
    uint16_t holdThrottle_ = 0;
    double throttle_ = 0.0;
    bool touchdownSeen_ = false;
    bool stickGoingDown_ = false;
    uint64_t stickDownStartUs_ = 0;
};
