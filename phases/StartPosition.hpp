#pragma once

#include "phases/AnchorScene.hpp"
#include "phases/SettleAtHeight.hpp"
#include "phases/Takeoff.hpp"

#include <string>
#include <vector>

// Precondition "start position": the drone hangs steadily at kHeightPx over the place it took off
// from; its places are measured from there. Every experiment that starts in the air takes it from
// "grounded" with a takeoff of its choice and these phases, and goes on holding kHeightPx.
struct StartPosition {
    // Above the ground cushion (~3 px) with room for an overshoot, below the usual coast height (~15 px).
    static constexpr double kHeightPx = 8.0;

    StartPosition(Plant& plant, Takeoff& takeoff)
        : takeoff(takeoff), settle(takeoff, kHeightPx), anchor(plant, kHeightPx) {}

    std::vector<Phase*> phases() { return { &takeoff, &settle, &anchor }; }

    // Empty when the model can take the drone there and hold it.
    static std::string missingCoefficients(const PlantModel& model) {
        if (!(model.sticks().climbOutThrottle > 0.0) || !(model.sticks().stopClimbThrottle > 0.0)) {
            return "climbOutThrottle and stopClimbThrottle required on the active model";
        }
        if (!(model.vertical().kU > 0.0) || !(model.vertical().kV > 0.0) || !(model.vertical().kH > 0.0)) {
            return "vertical.kU, kV and kH required on the active model";
        }
        if (!model.along(HorizontalAxis::Sideways).known() || !model.along(HorizontalAxis::Forward).known()) {
            return "the coefficients of both horizontal axes are required on the active model";
        }
        return {};
    }

    Takeoff& takeoff;
    SettleAtHeight settle;
    AnchorScene anchor;
};
