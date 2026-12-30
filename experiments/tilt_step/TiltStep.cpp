#include "experiments/tilt_step/TiltStep.hpp"

#include "experiments/FromStartPosition.hpp"
#include "experiments/tilt_step/StickHold.hpp"
#include "phases/StartPosition.hpp"

#include <cmath>
#include <fstream>
#include <string>

namespace {

inline constexpr uint16_t kStickOffset = 512;
// In 4 s of coast a drag of 0.3 1/s leaves 19 % of the way, a stronger one leaves less.
inline constexpr double kReturnTolerance = 0.25;
// A shorter way out is not told from the errors of the place.
inline constexpr double kSeenPx = 1.0;

const char* hypothesisName(const StickHoldReport& over, const StickHoldReport& under) {
    if (!over.measured || !under.measured) {
        return "not tested";
    }
    const double way = std::fabs(over.endPx);
    return way >= kSeenPx && std::fabs(under.endPx) <= kReturnTolerance * way ? "confirmed" : "refuted";
}

std::string holdJson(const StickHoldReport& hold) {
    return phaseText(
        "{ \"measured\": %s, \"heldS\": %.4f, \"tiltDegrees\": %.3f, \"releasedPx\": %.3f, \"endPx\": %.3f }",
        hold.measured ? "true" : "false",
        hold.heldS,
        hold.tiltDegrees,
        hold.releasedPx,
        hold.endPx);
}

std::string holdText(const StickHold& hold) {
    const StickHoldReport& report = hold.report();
    return phaseText(
        "\n  %-12s tilt %+.2f deg, place %+.2f px at the release, %+.2f px after the coast",
        hold.name(),
        report.tiltDegrees,
        report.releasedPx,
        report.endPx);
}

} // namespace

ExperimentResult TiltStepExperiment::run(ExperimentContext& context) {
    const PlantModel& model = context.plant.model();
    StickHold over("stick_over", model, axis_, StickSide::Over, kStickOffset, StartPosition::kHeightPx);
    StickHold under("stick_under", model, axis_, StickSide::Under, kStickOffset, StartPosition::kHeightPx);
    const FlownFromStart flown = flyFromStartPosition(context, name(), { &over, &under });

    const char* hypothesis = hypothesisName(over.report(), under.report());
    std::ofstream(flown.sessionDir + "/experiment.json", std::ios::binary)
        << "{\n  \"experiment\": \"" << name() << "\",\n  \"outcome\": \"" << flown.outcome.kindName()
        << "\",\n  \"hypothesis\": \"" << hypothesis << "\",\n  \"stickOffset\": " << kStickOffset
        << ",\n  \"over\": " << holdJson(over.report()) << ",\n  \"under\": " << holdJson(under.report()) << "\n}\n";

    ExperimentResult result;
    result.ok = flown.outcome.completed();
    result.message = std::string("equal holds to both sides bring the drone back: ") + hypothesis + holdText(over) + holdText(under) +
        whyNotCompleted(flown.outcome);
    return result;
}
