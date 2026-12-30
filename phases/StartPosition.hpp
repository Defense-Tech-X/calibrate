#pragma once

#include "phases/AcquireHover.hpp"
#include "phases/AnchorScene.hpp"
#include "phases/SettleAtHeight.hpp"

#include <cmath>
#include <string>
#include <vector>

// Precondition "start position": the drone hangs steadily at kHeightPx and all motion channels are
// measured from there. Every experiment that starts in the air takes it from "grounded" with these
// phases and goes on holding kHeightPx.
struct StartPosition {
    // Above the ground cushion (~3 px) with room for an overshoot, below the usual coast height (~15 px).
    static constexpr double kHeightPx = 8.0;

    explicit StartPosition(Plant& plant)
        : acquire(
              static_cast<uint16_t>(std::lround(plant.model().sticks().climbOutThrottle)),
              static_cast<uint16_t>(std::lround(plant.model().sticks().stopClimbThrottle))),
          settle(acquire, kHeightPx),
          anchor(plant, kHeightPx) {}

    std::vector<Phase*> phases() { return { &acquire, &settle, &anchor }; }

    // Empty when the model can take the drone there and hold it.
    static std::string missingCoefficients(const PlantModel& model) {
        if (!(model.sticks().climbOutThrottle > 0.0) || !(model.sticks().stopClimbThrottle > 0.0)) {
            return "climbOutThrottle and stopClimbThrottle required on the active model";
        }
        if (!(model.vertical().kU > 0.0) || !(model.vertical().kV > 0.0) || !(model.vertical().kH > 0.0)) {
            return "vertical.kU, kV and kH required on the active model";
        }
        return {};
    }

    AcquireHover acquire;
    SettleAtHeight settle;
    AnchorScene anchor;
};
