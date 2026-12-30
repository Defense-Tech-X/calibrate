#pragma once

#include "flight/Phase.hpp"
#include "phases/HeightRamp.hpp"

#include <cstdint>
#include <optional>

// Lands on the model: the hold law follows a height reference that goes down from the current
// height and slows near the ground, so the speed is close to zero at the ground. Until the height
// is valid the throttle stays at startThrottle. Just over the ground reference of the flight's
// scale, or once the height near the ground no longer goes down, the throttle winds down to 0
// within two seconds. A drone whose vertical scale never locked
// has not left the ground: the throttle goes to 0 at once.
class Land : public Phase {
public:
    explicit Land(uint16_t startThrottle) : startThrottle_(startThrottle) {}

    const char* name() const override { return "land"; }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

private:
    PhaseStatus descend(const PlantState& state);
    void followReference(const PlantState& state, const VisualChannelReport* report);
    bool standsStill(uint64_t nowUs, double heightPx);
    PhaseStatus windDown(const PlantState& state);
    void writeCommand(PlantCommand& command) const;
    PhaseStatus cutThrottle();

    uint16_t startThrottle_;
    std::optional<HeightRamp> ramp_;
    uint64_t lastRampUs_ = 0;
    bool started_ = false;
    uint16_t throttle_ = 0;
    uint64_t lastSpeedUs_ = 0;
    uint64_t lowestSinceUs_ = 0;
    double lowestPx_ = 0.0;
    std::optional<uint64_t> windDownStartUs_;
    uint16_t windDownStartThrottle_ = 0;
};
