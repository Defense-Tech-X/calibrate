#include "experiments/tilt_swing/TiltSwing.hpp"

#include "experiments/FromStartPosition.hpp"
#include "experiments/tilt_swing/StickSwing.hpp"
#include "phases/StartPosition.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <vector>

namespace {

const char* hypothesisName(const std::vector<StickSwing>& swings) {
    const auto measured = [](const StickSwing& swing) { return swing.report().measured; };
    const auto inside = [](const StickSwing& swing) {
        return std::fabs(swing.report().worstPx) <= TiltSwingExperiment::kBandPx;
    };
    if (!std::all_of(swings.begin(), swings.end(), measured)) {
        return "not tested to the end";
    }
    return std::all_of(swings.begin(), swings.end(), inside) ? "confirmed" : "refuted";
}

} // namespace

ExperimentResult TiltSwingExperiment::run(ExperimentContext& context) {
    const PlantModel& model = context.plant.model();
    const double height = StartPosition::kHeightPx;
    std::vector<StickSwing> swings;
    swings.reserve(4);
    swings.emplace_back("roll_right_first", model, HorizontalAxis::Sideways, +1, stickOffset_, height);
    swings.emplace_back("roll_left_first", model, HorizontalAxis::Sideways, -1, stickOffset_, height);
    swings.emplace_back("nose_down_first", model, HorizontalAxis::Forward, +1, stickOffset_, height);
    swings.emplace_back("nose_up_first", model, HorizontalAxis::Forward, -1, stickOffset_, height);
    std::vector<Phase*> phases;
    for (StickSwing& swing : swings) {
        phases.push_back(&swing);
    }
    const FlownFromStart flown = flyFromStartPosition(context, name(), phases);

    const char* hypothesis = hypothesisName(swings);
    std::ofstream json(flown.sessionDir + "/experiment.json", std::ios::binary);
    json << "{\n  \"experiment\": \"" << name() << "\",\n  \"outcome\": \"" << flown.outcome.kindName()
         << "\",\n  \"hypothesis\": \"" << hypothesis << "\",\n  \"stickOffset\": " << stickOffset_;
    ExperimentResult result;
    result.ok = flown.outcome.completed();
    result.message = phaseText("on large tilts the drone is within %.1f px of the model's place: ", kBandPx) + hypothesis;
    for (const StickSwing& swing : swings) {
        const StickSwingReport& report = swing.report();
        json << phaseText(
            ",\n  \"%s\": { \"measured\": %s, \"tiltFrom\": %.1f, \"tiltTo\": %.1f, \"rmsPx\": %.3f, \"worstPx\": %.3f }",
            swing.name(),
            report.measured ? "true" : "false",
            report.underDegrees,
            report.overDegrees,
            report.rmsPx,
            report.worstPx);
        result.message += phaseText(
            "\n  %-17s tilt %+5.1f..%+5.1f deg, off the model rms %.2f, worst %+.2f px",
            swing.name(),
            report.underDegrees,
            report.overDegrees,
            report.rmsPx,
            report.worstPx);
    }
    json << "\n}\n";
    result.message += whyNotCompleted(flown.outcome);
    return result;
}
