#include "experiments/throttle_step/ThrottleStep.hpp"

#include "experiments/throttle_step/ClimbOut.hpp"
#include "experiments/throttle_step/Descend.hpp"
#include "experiments/throttle_step/LiftRamp.hpp"
#include "experiments/throttle_step/LiftSearch.hpp"
#include "experiments/throttle_step/SearchFiles.hpp"
#include "flight/FlightRunner.hpp"
#include "phases/Grounded.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

struct FlownExperiment {
    FlightOutcome outcome;
    std::string sessionDir;
};

FlownExperiment flyExperiment(ExperimentContext& context, const char* experiment, ExperimentRecord& record) {
    openSession(context, experiment);
    const std::string sessionDir = context.session.directory();
    Grounded grounded(context.plant);
    LiftRamp lift(record.legs);
    ClimbOut climb(lift);
    StopRamp stop(climb);
    Descend descend(stop);
    std::vector<Phase*> phases = grounded.phases();
    phases.insert(phases.end(), { &lift, &climb, &stop, &descend });
    const FlightOutcome outcome = runFlight(context.plant, phases, nullptr, context.journal);
    closeSession(context);
    record.outcome = outcome.kindName();
    record.seen = lift.seen();
    record.climbOutThrottle = climb.throttle();
    record.stop = stop.seen();
    record.touchdown = descend.touchdownSeen();
    return { outcome, sessionDir };
}

std::string answerText(const ExperimentRecord& record, double ownSpeed) {
    const LiftSeen& seen = record.seen;
    std::string text = phaseText(
        "experiment %d: seen lifting at thr=%u on %.0f/s, so it lifts within [%u, %u]",
        record.experiment,
        seen.throttle,
        seen.countsPerSecond,
        regionStart(seen.throttle, seen.countsPerSecond),
        seen.throttle);
    const ClimbStop& stop = record.stop;
    text += phaseText(
        "\n  out of the cushion at thr=%u; the climb stopped at thr=%u (h=%.1f px); clean descent at thr=%u; %s",
        record.climbOutThrottle,
        stop.apexThrottle,
        stop.apexPx,
        stop.descentThrottle,
        record.touchdown ? "touchdown" : "no touchdown seen");
    if (seen.countsPerSecond != ownSpeed) {
        text += phaseText(
            "\n  warning: it lifted before this experiment's own %.0f/s: the region start before it was too high", ownSpeed);
    }
    return text;
}

// Only u_lift: u_eq comes from the model fitted over recorded flights (analysis/model_check.py).
StickCalibration withLiftoff(StickCalibration sticks, const LiftSearch& search) {
    sticks.liftoffThrottle = std::round(liftoffThrottle(search));
    return sticks;
}

} // namespace

const char* ThrottleStepExperiment::name() const {
    return "throttle_step";
}

ExperimentResult ThrottleStepExperiment::run(ExperimentContext& context) {
    const SearchFiles files = searchFilesNextTo(context.activeModelPath);
    if (restartSearch_) {
        archiveSearch(files, context.sessionId);
    }
    LiftSearch search = loadSearch(files.state);
    ExperimentResult result;
    result.model = context.plant.model();
    if (searchFinished(search)) {
        result.ok = true;
        result.message = phaseText(
            "the search is finished with u_lift %.0f; --restart starts a new one", liftoffThrottle(search));
        return result;
    }

    ExperimentRecord record;
    record.sessionId = context.sessionId;
    record.experiment = static_cast<int>(search.answers.size()) + 1;
    record.legs = planNextExperiment(search);
    const double ownSpeed = record.legs.back().countsPerSecond;
    std::printf("throttle_step: experiment %d of %zu, %s\n", record.experiment, kExperimentCount, LiftRamp(record.legs).intent().c_str());
    std::fflush(stdout);

    const auto [outcome, sessionDir] = flyExperiment(context, name(), record);

    result.ok = outcome.completed();
    bool finished = false;
    if (result.ok) {
        search.answers.push_back(record.seen.throttle);
        saveSearch(files.state, search);
        result.message = answerText(record, ownSpeed);
        finished = searchFinished(search);
        if (finished) {
            result.model.setSticks(withLiftoff(result.model.sticks(), search));
            result.message += phaseText("\n  the search is finished: u_lift %.0f goes into the model", liftoffThrottle(search));
        }
    } else {
        result.message = outcome.phase + ": " + outcome.message + " (no answer, the experiment repeats)";
    }
    writeText(sessionDir + "/experiment.json", recordJson(record) + "\n", false);
    writeText(files.history, recordJson(record) + "\n", true);
    saveDraftModel(result.model, sessionDir, context.activeModelPath, finished);
    return result;
}
