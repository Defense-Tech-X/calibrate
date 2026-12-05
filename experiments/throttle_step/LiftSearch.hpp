#pragma once

#include "experiments/throttle_step/LiftRamp.hpp"

#include <cstdint>
#include <vector>

// A pilot's search for u_lift in two experiments: up fast until the drone is seen lifting, which
// marks the region of throttle it lifts in; then again from the start of that region, slower. The
// answer of the slower experiment is u_lift. Slower still does not work on this stand: at 10/s and
// 1/s the drone skates on its cushion for over a minute, drifts off and is never seen lifting
// (736850033657, 733082266125).
//
// regionBelow: how far below the throttle it was seen lifting at the drone may have really lifted.
// The faster the stick, the shorter the drone's answer delay: seen ~0.3 s after 12000 at 1000/s
// (736342048062), ~2 s at 100/s. Both with margin. A region kept too wide costs a long skate on
// the ground cushion, and the skate itself delays seeing the liftoff.
struct ExperimentSpeed {
    double countsPerSecond;
    double regionBelow;
};
inline constexpr ExperimentSpeed kExperiments[] = { { 1000.0, 1000.0 }, { 100.0, 300.0 } };
inline constexpr size_t kExperimentCount = sizeof(kExperiments) / sizeof(kExperiments[0]);

// The throttle the drone was seen lifting at, one per finished experiment.
struct LiftSearch {
    std::vector<double> answers;
};

bool searchFinished(const LiftSearch& search);

// The start of the region of a liftoff seen at `answer` while the stick rose at countsPerSecond.
uint16_t regionStart(double answer, double countsPerSecond);

// The next experiment rises at the speeds of the earlier ones up to their region starts, as a
// pilot brings the stick quickly to where the drone does not lift yet (a jump there hops it off),
// then at its own speed until the drone is seen lifting, at most to the region's width above the
// last answer: past that the drone is not going to be seen.
std::vector<RampLeg> planNextExperiment(const LiftSearch& search);

// The answer of the slowest experiment; only for a finished search.
double liftoffThrottle(const LiftSearch& search);
