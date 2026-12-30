#include "experiments/FromStartPosition.hpp"

#include "phases/ClimbToHeight.hpp"
#include "phases/Grounded.hpp"
#include "phases/Land.hpp"
#include "phases/StartPosition.hpp"

#include <cmath>
#include <stdexcept>

FlownFromStart flyFromStartPosition(
    ExperimentContext& context, const char* experiment, const std::vector<Phase*>& phases) {
    Plant& plant = context.plant;
    const std::string missing = StartPosition::missingCoefficients(plant.model());
    if (!missing.empty()) {
        throw std::runtime_error(missing);
    }
    openSession(context, experiment);
    Grounded grounded(plant);
    ClimbToHeight climb(
        static_cast<uint16_t>(std::lround(plant.model().sticks().climbOutThrottle)),
        plant.model().vertical().kV,
        StartPosition::kHeightPx);
    StartPosition start(plant, climb);
    Land land(static_cast<uint16_t>(std::lround(plant.model().sticks().stopClimbThrottle)));
    std::vector<Phase*> flight = grounded.phases();
    for (Phase* phase : start.phases()) {
        flight.push_back(phase);
    }
    flight.insert(flight.end(), phases.begin(), phases.end());

    FlownFromStart flown;
    flown.sessionDir = context.session.directory();
    flown.outcome = runFlight(plant, flight, &land, context.journal);
    closeSession(context);
    return flown;
}

std::string whyNotCompleted(const FlightOutcome& outcome) {
    return outcome.completed() ? std::string{} : "\n  " + outcome.phase + ": " + outcome.message;
}
