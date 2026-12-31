#pragma once

#include "Plant.hpp"

// The drone stays over a place of the ground, px to the right of and ahead of where it took off.
// Until its way is seen the roll and pitch sticks are neutral.
inline void stayOver(const PlantState& state, double sidewaysPx, double forwardPx, PlantCommand& command) {
    if (state.motion == nullptr) {
        return;
    }
    const auto keep = [](HorizontalCommand& along, double placePx) {
        along.mode = HorizontalCommand::Mode::HoldPlace;
        along.soon = { placePx, 0.0, 0.0 };
        along.ahead = along.soon;
    };
    keep(command.sideways, sidewaysPx);
    keep(command.forward, forwardPx);
}

inline void stayOverTakeoff(const PlantState& state, PlantCommand& command) {
    stayOver(state, 0.0, 0.0, command);
}
