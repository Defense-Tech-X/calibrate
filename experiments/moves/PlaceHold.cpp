#include "experiments/moves/PlaceHold.hpp"

#include "experiments/FromStartPosition.hpp"
#include "experiments/moves/MovesReport.hpp"
#include "phases/MoveAndHold.hpp"
#include "phases/StartPosition.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace {

inline constexpr double kSidePx = 8.0;
inline constexpr double kAheadPx = 6.0;
inline constexpr double kPauseS = 4.0;
inline constexpr double kLongHoldS = 60.0;
inline constexpr double kBandPx = 1.0;

bool insideBand(const AxisErrors& errors) {
    return std::fabs(errors.onTheWay.worstPx) <= kBandPx && std::fabs(errors.held.worstPx) <= kBandPx;
}

const char* hypothesisName(const std::vector<MoveAndHold>& moves) {
    const auto finished = [](const MoveAndHold& move) { return move.report().finished; };
    const auto inside = [](const MoveAndHold& move) {
        return insideBand(move.report().sideways) && insideBand(move.report().forward);
    };
    if (!std::all_of(moves.begin(), moves.end(), finished)) {
        return "not tested to the end";
    }
    return std::all_of(moves.begin(), moves.end(), inside) ? "confirmed" : "refuted";
}

} // namespace

const char* PlaceHoldExperiment::name() const {
    return "place_hold";
}

ExperimentResult PlaceHoldExperiment::run(ExperimentContext& context) {
    const PlantModel& model = context.plant.model();
    ExperimentResult result;
    if (!model.along(HorizontalAxis::Sideways).known()) {
        result.message = "the sideways coefficients are required on the active model";
        return result;
    }

    const double height = StartPosition::kHeightPx;
    const auto still = HorizontalPath::standing;
    std::vector<MoveAndHold> moves;
    moves.emplace_back("go_right", model, HorizontalPath(0.0, kSidePx), still(0.0), height, kPauseS);
    moves.emplace_back("go_left", model, HorizontalPath(kSidePx, -kSidePx), still(0.0), height, kPauseS);
    moves.emplace_back("go_back", model, HorizontalPath(-kSidePx, 0.0), still(0.0), height, kPauseS);
    if (model.along(HorizontalAxis::Forward).known()) {
        moves.emplace_back("go_ahead", model, still(0.0), HorizontalPath(0.0, kAheadPx), height, kPauseS);
        moves.emplace_back("return", model, still(0.0), HorizontalPath(kAheadPx, 0.0), height, kPauseS);
    }
    moves.emplace_back("hold_place", model, still(0.0), still(0.0), height, kLongHoldS);
    std::vector<Phase*> phases;
    for (MoveAndHold& move : moves) {
        phases.push_back(&move);
    }

    const FlownFromStart flown = flyFromStartPosition(context, name(), phases);
    writeMovesJson(flown.sessionDir, name(), context.plant, flown.outcome, hypothesisName(moves), moves);

    result.ok = flown.outcome.completed();
    result.message = phaseText("within %.1f px of the path and of the place: ", kBandPx) + hypothesisName(moves);
    for (const MoveAndHold& move : moves) {
        result.message += "\n  " + moveText(move);
    }
    result.message += "\n  " + learntText(context.plant);
    result.message += whyNotCompleted(flown.outcome);
    return result;
}
