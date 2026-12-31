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
// has not left the ground: the throttle goes to 0 at once. On the way down the drone stays over the
// place where the landing began.
class Land : public Phase {
public:
    explicit Land(uint16_t startThrottle) : startThrottle_(startThrottle) {}

    const char* name() const override { return "land"; }
    std::string intent() const override;
    bool bringsToGround() const override { return true; }
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

private:
    struct GroundPlace {
        double sidewaysPx = 0.0;
        double forwardPx = 0.0;
    };

    PhaseStatus descend(const PlantState& state);
    void followReference(const PlantState& state, const VisualChannelReport* report);
    bool standsStill(uint64_t nowUs, double heightPx);
    PhaseStatus windDown(const PlantState& state);
    void writeCommand(PlantCommand& command) const;
    void stayWhereStarted(const PlantState& state, PlantCommand& command);
    PhaseStatus cutThrottle();

    uint16_t startThrottle_;
    std::optional<HeightRamp> ramp_;
    std::optional<GroundPlace> place_;
    uint64_t lastRampUs_ = 0;
    bool started_ = false;
    uint16_t throttle_ = 0;
    uint64_t lastSpeedUs_ = 0;
    uint64_t lowestSinceUs_ = 0;
    double lowestPx_ = 0.0;
    std::optional<uint64_t> windDownStartUs_;
    uint16_t windDownStartThrottle_ = 0;
};
