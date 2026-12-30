#include "experiments/moves/MovesReport.hpp"

#include <fstream>

namespace {

std::string axisText(const char* axis, const AxisErrors& errors) {
    return phaseText(
        " | %s: way rms %.2f worst %+.2f, hold rms %.2f worst %+.2f",
        axis,
        errors.onTheWay.rmsPx(),
        errors.onTheWay.worstPx,
        errors.held.rmsPx(),
        errors.held.worstPx);
}

std::string axisJson(const HorizontalPath& path, const AxisErrors& errors) {
    return phaseText(
        "{ \"fromPx\": %.2f, \"toPx\": %.2f, \"wayRmsPx\": %.3f, \"wayWorstPx\": %.3f, \"holdRmsPx\": %.3f, \"holdWorstPx\": %.3f }",
        path.fromPx(),
        path.toPx(),
        errors.onTheWay.rmsPx(),
        errors.onTheWay.worstPx,
        errors.held.rmsPx(),
        errors.held.worstPx);
}

std::string moveJson(const MoveAndHold& move) {
    const MoveAndHoldReport& report = move.report();
    return std::string("{ \"finished\": ") + (report.finished ? "true" : "false") +
        ", \"sideways\": " + axisJson(move.pathAlong(HorizontalAxis::Sideways), report.sideways) +
        ", \"forward\": " + axisJson(move.pathAlong(HorizontalAxis::Forward), report.forward) +
        phaseText(", \"heightRmsPx\": %.3f }", report.heldHeight.rmsPx());
}

} // namespace

std::string moveText(const MoveAndHold& move) {
    const MoveAndHoldReport& report = move.report();
    return phaseText(
               "%-10s to (%+.1f, %+.1f) px",
               move.name(),
               move.pathAlong(HorizontalAxis::Sideways).toPx(),
               move.pathAlong(HorizontalAxis::Forward).toPx()) +
        axisText("sideways", report.sideways) + axisText("ahead", report.forward) +
        phaseText(" | height rms %.2f worst %+.2f", report.heldHeight.rmsPx(), report.heldHeight.worstPx);
}

std::string learntText(const Plant& plant) {
    return phaseText(
        "push learnt in the flight: %.3f px/s2 per degree sideways, %.3f ahead (the model: %.3f and %.3f)",
        plant.learnt(HorizontalAxis::Sideways).kA,
        plant.learnt(HorizontalAxis::Forward).kA,
        plant.model().along(HorizontalAxis::Sideways).kA,
        plant.model().along(HorizontalAxis::Forward).kA);
}

void writeMovesJson(
    const std::string& sessionDir,
    const char* experiment,
    const Plant& plant,
    const FlightOutcome& outcome,
    const char* hypothesis,
    const std::vector<MoveAndHold>& moves) {
    std::ofstream out(sessionDir + "/experiment.json", std::ios::binary);
    out << "{\n  \"experiment\": \"" << experiment << "\",\n  \"outcome\": \"" << outcome.kindName()
        << "\",\n  \"hypothesis\": \"" << hypothesis << "\",\n  \"learntSidewaysKA\": "
        << phaseText("%.4f", plant.learnt(HorizontalAxis::Sideways).kA) << ",\n  \"learntForwardKA\": "
        << phaseText("%.4f", plant.learnt(HorizontalAxis::Forward).kA);
    for (const MoveAndHold& move : moves) {
        out << ",\n  \"" << move.name() << "\": " << moveJson(move);
    }
    out << "\n}\n";
}
