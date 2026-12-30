#pragma once

#include "phases/Takeoff.hpp"

#include <cstdint>

// From the ground to a hover reference: climb at uClimb for 1 s after the visual height
// becomes valid, then coast at uEq for a fixed time. The height at its end is hRef. A fixed
// time rather than the apex: a false descent in the estimate would end an apex search early.
class AcquireHover : public Takeoff {
public:
    AcquireHover(uint16_t uClimb, uint16_t uEq) : uClimb_(uClimb), uEq_(uEq) {}

    const char* name() const override { return "acquire_hover"; }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    double hRefPx() const override { return hRefPx_; }

private:
    PhaseStatus climb(const PlantState& state, bool heightSample);
    PhaseStatus coast(const PlantState& state);

    uint16_t uClimb_;
    uint16_t uEq_;
    bool coasting_ = false;
    uint64_t heightValidUs_ = 0;
    uint64_t coastStartUs_ = 0;
    double hRefPx_ = 0.0;
};
