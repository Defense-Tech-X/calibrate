#include "experiments/throttle_step/ThrottleStep.hpp"

#include "experiments/throttle_step/ClimbOut.hpp"
#include "experiments/throttle_step/Descend.hpp"
#include "experiments/throttle_step/LiftRamp.hpp"
#include "experiments/throttle_step/StopRamp.hpp"
#include "flight/FlightRunner.hpp"
#include "phases/Grounded.hpp"

#include <fstream>
#include <string>
#include <vector>

namespace {

struct ThrottleStepRecord {
    FlightOutcome outcome;
    double modelLift = 0.0;
    double modelEq = 0.0;
    LiftSeen lift;
    uint16_t liftRegionStart = 0;
    uint16_t climbOutThrottle = 0;
    ClimbStop stop;
    bool touchdown = false;

    bool liftConfirmed() const {
        return lift.seen && modelLift >= liftRegionStart && modelLift <= lift.throttle;
    }
};

const char* hypothesisName(const ThrottleStepRecord& record) {
    if (!record.lift.seen) {
        return "not tested";
    }
    return record.liftConfirmed() ? "confirmed" : "refuted";
}

const char* jsonBool(bool value) {
    return value ? "true" : "false";
}

void writeExperimentJson(const std::string& path, const ThrottleStepRecord& record) {
    std::ofstream out(path, std::ios::binary);
    const ClimbStop& stop = record.stop;
    out << "{\n  \"experiment\": \"throttle_step\",\n  \"outcome\": \"" << record.outcome.kindName()
        << "\",\n  \"hypothesis\": \"" << hypothesisName(record) << "\",\n  \"model\": { \"uLift\": " << record.modelLift
        << ", \"uEq\": " << record.modelEq << " },\n  \"lift\": { \"seen\": " << jsonBool(record.lift.seen)
        << ", \"throttle\": " << record.lift.throttle << ", \"regionStart\": " << record.liftRegionStart
        << " },\n  \"climbOutThrottle\": " << record.climbOutThrottle << ",\n  \"stop\": { \"apexSeen\": "
        << jsonBool(stop.apexSeen) << ", \"apexThrottle\": " << stop.apexThrottle << ", \"apexPx\": " << stop.apexPx
        << ", \"descentSeen\": " << jsonBool(stop.descentSeen) << ", \"descentThrottle\": " << stop.descentThrottle
        << " },\n  \"touchdown\": " << jsonBool(record.touchdown) << "\n}\n";
}

std::string reportText(const ThrottleStepRecord& record) {
    std::string text = phaseText("model u_lift %.0f: %s", record.modelLift, hypothesisName(record));
    if (record.lift.seen) {
        text += phaseText(
            "; seen lifting at thr=%u, so it lifts within [%u, %u]",
            record.lift.throttle,
            record.liftRegionStart,
            record.lift.throttle);
    }
    if (record.stop.descentSeen) {
        text += phaseText(
            "\n  out of the cushion at thr=%u; the climb stopped at thr=%u (h=%.1f px; model u_eq %.0f); going down at "
            "thr=%u; %s",
            record.climbOutThrottle,
            record.stop.apexThrottle,
            record.stop.apexPx,
            record.modelEq,
            record.stop.descentThrottle,
            record.touchdown ? "touchdown" : "no touchdown seen");
    }
    if (!record.outcome.completed()) {
        text += "\n  " + record.outcome.phase + ": " + record.outcome.message;
    }
    return text;
}

} // namespace

const char* ThrottleStepExperiment::name() const {
    return "throttle_step";
}

ExperimentResult ThrottleStepExperiment::run(ExperimentContext& context) {
    openSession(context, name());
    const std::string sessionDir = context.session.directory();

    Grounded grounded(context.plant);
    LiftRamp lift;
    ClimbOut climb(lift);
    StopRamp stop(lift);
    Descend descend(stop);
    std::vector<Phase*> phases = grounded.phases();
    phases.insert(phases.end(), { &lift, &climb, &stop, &descend });

    ThrottleStepRecord record;
    record.modelLift = context.plant.model().sticks().liftoffThrottle;
    record.modelEq = context.plant.model().sticks().stopClimbThrottle;
    record.outcome = runFlight(context.plant, phases, nullptr, context.journal);
    closeSession(context);
    record.lift = lift.seen();
    record.liftRegionStart = lift.regionStart();
    record.climbOutThrottle = climb.throttle();
    record.stop = stop.seen();
    record.touchdown = descend.touchdownSeen();
    writeExperimentJson(sessionDir + "/experiment.json", record);

    return { record.outcome.completed(), reportText(record) };
}
