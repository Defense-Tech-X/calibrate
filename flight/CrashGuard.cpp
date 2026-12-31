#include "flight/CrashGuard.hpp"

#include "flight/Phase.hpp"

#include <cmath>

bool CrashGuard::healthy(const PlantState& state) {
    if (!state.verticalUpdated || !state.vertical->heightValid || !state.vertical->speedValid) {
        return true;
    }
    const double height = state.vertical->visualHeightPx;
    const double speed = state.vertical->visualVerticalSpeedPxPerSecond;
    if (height >= kLowestPx && std::fabs(speed) <= kFastestPxPerSecond) {
        return true;
    }
    problem_ = phaseText("crashed: height %.1f px, vertical speed %.1f px/s", height, speed);
    return false;
}
