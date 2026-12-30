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
    // The landing phase finished: the throttle came down by itself, not by a cut.
    bool landed = false;
    bool completed() const { return kind == Kind::Completed; }
    const char* kindName() const {
        switch (kind) {
        case Kind::Completed:
            return "completed";
        case Kind::Failed:
            return "failed";
        case Kind::Aborted:
            break;
        }
        return "aborted";
    }
};

// Runs the phases one after another on the plant loop, then the landing phase. A phase that
// finishes hands the same tick to the next one, so no sample falls between phases. A failed
// phase goes straight to the landing; Ctrl+C or a failed landing leave the throttle cut.
// Without a landing phase (nullptr) the throttle is cut when the phases end.
// Lost vision (VisionGuard) fails the flight at once and cuts the throttle, also in the landing:
// without points neither the measurement nor the landing can be trusted.
// The journal gets the flight's start, each phase with its intent, the phases' notes, the
// outcome of the measuring phases and whether the flight landed.
// The flight's start and end are also announced in shared memory (FlightSignal) for observers.
FlightOutcome runFlight(Plant& plant, const std::vector<Phase*>& phases, Phase* landing, JournalWriter& journal);
