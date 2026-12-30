#pragma once

#include "Experiment.hpp"
#include "flight/FlightRunner.hpp"
#include "flight/Phase.hpp"

#include <string>
#include <vector>

struct FlownFromStart {
    FlightOutcome outcome;
    std::string sessionDir;
};

// Flies an experiment that starts in the air: from "grounded" to the start position, the given
// phases, the landing; all in a session of its own. Throws when the model cannot take the drone to
// the start position.
FlownFromStart flyFromStartPosition(ExperimentContext& context, const char* experiment, const std::vector<Phase*>& phases);

// "\n  <phase>: <why>" for a flight that did not complete, else empty.
std::string whyNotCompleted(const FlightOutcome& outcome);
