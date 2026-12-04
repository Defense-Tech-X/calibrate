#pragma once

#include "flight/Phase.hpp"

#include <cstdint>

// From the ground to a hover reference: climb at uLift for 1 s after the visual height
// becomes valid, then coast at uEq until the vertical speed crosses zero. That inertial
// apex is hRef.
class AcquireHover : public Phase {
public:
    AcquireHover(uint16_t uLift, uint16_t uEq) : uLift_(uLift), uEq_(uEq) {}

    const char* name() const override { return "acquire_hover"; }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    bool locked() const { return locked_; }
    double hRefPx() const { return hRefPx_; }

private:
    PhaseStatus climb(const PlantState& state, bool heightSample);
    PhaseStatus coast(const PlantState& state, bool fullSample);

    uint16_t uLift_;
    uint16_t uEq_;
    bool coasting_ = false;
    uint64_t heightValidUs_ = 0;
    uint64_t coastStartUs_ = 0;
    bool havePrevSpeed_ = false;
    double prevSpeed_ = 0.0;
    bool locked_ = false;
    double hRefPx_ = 0.0;
};
