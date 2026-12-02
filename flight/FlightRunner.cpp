#include "flight/FlightRunner.hpp"

#include <cstdio>

namespace {

void announce(const char* what, const Phase& phase) {
    std::printf("phase %s: %s\n", phase.name(), what);
    std::fflush(stdout);
}

void printStatus(const Phase& phase, const PlantState& state) {
    std::printf("%s: thr=%u ", phase.name(), state.stick.throttle);
    const VisualChannelReport* report = state.vertical;
    if (report == nullptr) {
        std::printf("waiting for points\n");
    } else {
        if (report->heightValid) {
            std::printf("height=%.2f ", report->visualHeightPx);
        } else {
            std::printf("height=%s ", visualInvalidReasonName(report->heightReason));
        }
        if (report->speedValid) {
            std::printf("speed=%.2f ", report->visualVerticalSpeedPxPerSecond);
        } else {
            std::printf("speed=%s ", visualInvalidReasonName(report->speedReason));
        }
        std::printf(
            "quality=%.2f points=%u frames=%u%s%s\n",
            report->quality,
            report->heightPointsUsed,
            report->speedFramesUsed,
            report->zeroMotion ? " zero" : "",
            report->rotationOrExtraneousMotion ? " rotation" : "");
    }
    std::fflush(stdout);
}

inline constexpr uint64_t kStatusEveryUs = 500000;

} // namespace

FlightOutcome runFlight(Plant& plant, const std::vector<Phase*>& phases, VerticalChannelLog& log) {
    FlightOutcome outcome;
    size_t current = 0;
    bool started = false;
    uint64_t lastStatusUs = 0;

    plant.run([&](const PlantState& state, PlantCommand& command) {
        log.record(state, plant.verticalChannel());
        while (current < phases.size()) {
            Phase& phase = *phases[current];
            if (!started) {
                plant.setPhaseTag(phase.name());
                phase.start(state.nowUs);
                started = true;
                announce("start", phase);
            }
            const PhaseStatus status = phase.tick(state, command);
            if (status == PhaseStatus::Running) {
                if (state.nowUs - lastStatusUs >= kStatusEveryUs) {
                    lastStatusUs = state.nowUs;
                    printStatus(phase, state);
                }
                return true;
            }
            if (status == PhaseStatus::Failed) {
                outcome.kind = FlightOutcome::Kind::Failed;
                outcome.phase = phase.name();
                outcome.message = phase.failure();
                announce(("failed: " + phase.failure()).c_str(), phase);
                return false;
            }
            announce("done", phase);
            ++current;
            started = false;
        }
        outcome.kind = FlightOutcome::Kind::Completed;
        return false;
    });

    if (outcome.kind == FlightOutcome::Kind::Aborted) {
        outcome.phase = current < phases.size() ? phases[current]->name() : "";
        outcome.message = plant.stopped() ? "interrupted" : "plant channel failed";
    }
    log.close(plant.verticalChannel());
    return outcome;
}
