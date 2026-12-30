#include "experiments/moves/BlindMove.hpp"

#include "experiments/FromStartPosition.hpp"
#include "experiments/moves/MovesReport.hpp"
#include "phases/MoveAndHold.hpp"
#include "phases/StartPosition.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace {

inline constexpr double kWayPx = 8.0;
inline constexpr double kBlindPauseS = 2.0;
inline constexpr double kReturnPauseS = 4.0;
inline constexpr double kBandPx = 1.0;

bool isBlind(const MoveAndHold& move) {
    return std::string(move.name()).starts_with("blind");
}

const char* hypothesisName(const std::vector<MoveAndHold>& moves) {
    const auto finished = [](const MoveAndHold& move) { return move.report().finished; };
    const auto asForecast = [](const MoveAndHold& move) {
        const MoveAndHoldReport& report = move.report();
        return !isBlind(move) ||
            (std::fabs(report.sideways.held.worstPx) <= kBandPx && std::fabs(report.forward.held.worstPx) <= kBandPx);
    };
    if (!std::all_of(moves.begin(), moves.end(), finished)) {
        return "not tested to the end";
    }
    return std::all_of(moves.begin(), moves.end(), asForecast) ? "confirmed" : "refuted";
}

} // namespace

const char* BlindMoveExperiment::name() const {
    return "blind_move";
}

ExperimentResult BlindMoveExperiment::run(ExperimentContext& context) {
    const PlantModel& model = context.plant.model();
    ExperimentResult result;
    if (!model.along(HorizontalAxis::Sideways).known() || !model.along(HorizontalAxis::Forward).known()) {
        result.message = "the coefficients of both horizontal axes are required on the active model";
        return result;
    }

    const double height = StartPosition::kHeightPx;
    const HorizontalPath still = HorizontalPath::standing(0.0);
    const HorizontalPath out(0.0, kWayPx);
    const HorizontalPath back(kWayPx, 0.0);
    const HorizontalPath outLeft(0.0, -kWayPx);
    const HorizontalPath backRight(-kWayPx, 0.0);
    std::vector<MoveAndHold> moves;
    moves.emplace_back("go_right", model, out, still, height, kReturnPauseS);
    moves.emplace_back("return_1b", model, back, still, height, kReturnPauseS);
    moves.emplace_back("go_ahead", model, still, out, height, kReturnPauseS);
    moves.emplace_back("return_1a", model, still, back, height, kReturnPauseS);
    moves.emplace_back("blind_right", model, out, still, height, kBlindPauseS, Guidance::Forecast);
    moves.emplace_back("return_1", model, back, still, height, kReturnPauseS);
    moves.emplace_back("blind_left", model, outLeft, still, height, kBlindPauseS, Guidance::Forecast);
    moves.emplace_back("return_2", model, backRight, still, height, kReturnPauseS);
    moves.emplace_back("blind_ahead", model, still, out, height, kBlindPauseS, Guidance::Forecast);
    moves.emplace_back("return_3", model, still, back, height, kReturnPauseS);
    std::vector<Phase*> phases;
    for (MoveAndHold& move : moves) {
        phases.push_back(&move);
    }

    const FlownFromStart flown = flyFromStartPosition(context, name(), phases);
    writeMovesJson(flown.sessionDir, name(), context.plant, flown.outcome, hypothesisName(moves), moves);

    result.ok = flown.outcome.completed();
    result.message = phaseText("the model alone brings the drone to within %.1f px of the place: ", kBandPx) + hypothesisName(moves);
    for (const MoveAndHold& move : moves) {
        result.message += "\n  " + moveText(move);
    }
    result.message += "\n  " + learntText(context.plant);
    result.message += whyNotCompleted(flown.outcome);
    return result;
}
