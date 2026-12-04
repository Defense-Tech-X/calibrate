#pragma once

#include "Plant.hpp"
#include "flight/Phase.hpp"
#include "journal/JournalWriter.hpp"

#include <string>
#include <vector>

struct FlightOutcome {
    enum class Kind { Completed, Aborted, Failed };
    Kind kind = Kind::Aborted;
    // The phase that failed or was running at Ctrl+C.
    std::string phase;
    std::string message;
    bool completed() const { return kind == Kind::Completed; }
};

// Runs the phases one after another on the plant loop. A phase that finishes hands the same
// tick to the next one, so no sample falls between phases. The journal gets the flight's
// start, each phase with its intent, the phases' notes and the outcome.
FlightOutcome runFlight(Plant& plant, const std::vector<Phase*>& phases, JournalWriter& journal);
