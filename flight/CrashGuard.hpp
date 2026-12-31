#pragma once

#include "Plant.hpp"

#include <string>

// Watches the height of a flight for what no flying drone does: a fall under the ground it took off
// from or a jump. That is a crash, or an estimate gone wrong; both ways the throttle must be cut.
class CrashGuard {
public:
    // False from the tick the drone is found crashed; problem() says why.
    bool healthy(const PlantState& state);
    const std::string& problem() const { return problem_; }

    // A touchdown reads down to about -2.5 px.
    static constexpr double kLowestPx = -5.0;
    // The fastest climb and descent of a flight stay under 10 px/s.
    static constexpr double kFastestPxPerSecond = 30.0;

private:
    std::string problem_;
};
