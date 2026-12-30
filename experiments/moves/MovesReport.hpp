#pragma once

#include "flight/FlightRunner.hpp"
#include "phases/MoveAndHold.hpp"

#include <string>
#include <vector>

// One line on how a move and the hold after it went.
std::string moveText(const MoveAndHold& move);

// What the moves taught the plant about the px of this flight.
std::string learntText(const Plant& plant);

// experiment.json of a flight made of moves.
void writeMovesJson(
    const std::string& sessionDir,
    const char* experiment,
    const Plant& plant,
    const FlightOutcome& outcome,
    const char* hypothesis,
    const std::vector<MoveAndHold>& moves);
