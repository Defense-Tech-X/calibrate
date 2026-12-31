#pragma once

#include "phases/Takeoff.hpp"

#include <cstdint>
#include <optional>

// From the ground straight to a target height: climb at uClimb until the model's coast reaches the
// target, then follow that coast on the hold law. At u_eq the model loses speed at kV, so from
// height h and speed v it coasts v / kV further up, and a drone on its way there keeps
// v = kV * (target - h). All the way it stays over the place it took off from.
class ClimbToHeight : public Takeoff {
public:
    ClimbToHeight(uint16_t uClimb, double kV, double targetPx) : uClimb_(uClimb), kV_(kV), targetPx_(targetPx) {}

    const char* name() const override { return "climb_to_height"; }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    double hRefPx() const override { return hRefPx_.value_or(0.0); }

private:
    bool coastReachesTarget(const PlantState& state) const;

    uint16_t uClimb_;
    double kV_;
    double targetPx_;
    std::optional<double> hRefPx_;
    uint64_t lastUs_ = 0;
};
