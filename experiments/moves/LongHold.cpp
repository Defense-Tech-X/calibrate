#include "experiments/moves/LongHold.hpp"

#include "experiments/FromStartPosition.hpp"
#include "experiments/moves/MovesReport.hpp"
#include "phases/MoveAndHold.hpp"
#include "phases/StartPosition.hpp"

#include <cmath>
#include <vector>

namespace {

inline constexpr double kHoldS = 300.0;
inline constexpr double kBandPx = 0.5;

const char* hypothesisName(const MoveAndHoldReport& report) {
    if (!report.finished) {
        return "not tested to the end";
    }
    const bool inside = std::fabs(report.sideways.held.worstPx) <= kBandPx &&
        std::fabs(report.forward.held.worstPx) <= kBandPx && std::fabs(report.heldHeight.worstPx) <= kBandPx;
    return inside ? "confirmed" : "refuted";
}

} // namespace

const char* LongHoldExperiment::name() const {
    return "long_hold";
}

ExperimentResult LongHoldExperiment::run(ExperimentContext& context) {
    const PlantModel& model = context.plant.model();
    ExperimentResult result;
    if (!model.along(HorizontalAxis::Sideways).known() || !model.along(HorizontalAxis::Forward).known()) {
        result.message = "the coefficients of both horizontal axes are required on the active model";
        return result;
    }

    const HorizontalPath still = HorizontalPath::standing(0.0);
    std::vector<MoveAndHold> moves;
    moves.emplace_back("hold_place", model, still, still, StartPosition::kHeightPx, kHoldS);
    const FlownFromStart flown = flyFromStartPosition(context, name(), { &moves.front() });
    const char* hypothesis = hypothesisName(moves.front().report());
    writeMovesJson(flown.sessionDir, name(), context.plant, flown.outcome, hypothesis, moves);

    result.ok = flown.outcome.completed();
    result.message = phaseText("within %.1f px of one point for %.0f s: ", kBandPx, kHoldS) + hypothesis + "\n  " +
        moveText(moves.front()) + whyNotCompleted(flown.outcome);
    return result;
}
