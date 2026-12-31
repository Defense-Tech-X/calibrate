#include "flight/FlightRunner.hpp"

#include "flight/CrashGuard.hpp"
#include "flight/VisionGuard.hpp"

#include "io/Clock.hpp"
#include "io/FlightSignal.hpp"

#include <cstdio>

namespace {

void announce(const Phase& phase, const std::string& what) {
    std::printf("phase %s: %s\n", phase.name(), what.c_str());
    std::fflush(stdout);
}

void publishNotes(Phase& phase, uint64_t nowUs, JournalWriter& journal) {
    for (const std::string& text : phase.takeNotes()) {
        journal.event(nowUs, text);
        announce(phase, text);
    }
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

std::string nameOf(const Phase* phase) {
    return phase != nullptr ? phase->name() : "";
}

JournalOutcome journalOutcome(FlightOutcome::Kind kind) {
    switch (kind) {
    case FlightOutcome::Kind::Completed:
        return JournalOutcome::Completed;
    case FlightOutcome::Kind::Failed:
        return JournalOutcome::Failed;
    case FlightOutcome::Kind::Aborted:
        break;
    }
    return JournalOutcome::Aborted;
}

inline constexpr uint64_t kStatusEveryUs = 500000;

} // namespace

FlightOutcome runFlight(Plant& plant, const std::vector<Phase*>& phases, Phase* landing, JournalWriter& journal) {
    FlightOutcome outcome;
    size_t current = 0;
    bool started = false;
    bool finished = false;
    uint64_t lastStatusUs = 0;
    VisionGuard vision;
    CrashGuard crash;
    FlightSignal signal;

    const auto present = [&] { return current < phases.size() ? phases[current] : landing; };
    const auto inTheAir = [&] { return present() != nullptr && !present()->bringsToGround(); };

    signal.begin(plant.flightId());
    journal.flightStart(qpcNowUs(), plant.flightId());
    plant.run([&](const PlantState& state, PlantCommand& command) {
        const bool seeing = vision.healthy(state);
        if (!seeing || (inTheAir() && !crash.healthy(state))) {
            const std::string& problem = seeing ? crash.problem() : vision.problem();
            outcome.kind = FlightOutcome::Kind::Failed;
            outcome.phase = nameOf(present());
            outcome.message = problem;
            journal.event(state.nowUs, problem);
            std::printf("%s; throttle cut\n", problem.c_str());
            std::fflush(stdout);
            finished = true;
            return false;
        }
        while (true) {
            if (present() == nullptr) {
                finished = true;
                return false;
            }
            const bool landingNow = current >= phases.size();
            Phase& phase = *present();
            if (!started) {
                plant.setPhaseTag(phase.name());
                phase.start(state.nowUs);
                started = true;
                const std::string intent = phase.intent();
                journal.phaseStart(state.nowUs, phase.name(), intent);
                announce(phase, "start - " + intent);
            }
            const PhaseStatus status = phase.tick(state, command);
            publishNotes(phase, state.nowUs, journal);
            if (status == PhaseStatus::Running) {
                if (state.nowUs - lastStatusUs >= kStatusEveryUs) {
                    lastStatusUs = state.nowUs;
                    printStatus(phase, state);
                }
                return true;
            }
            if (landingNow) {
                outcome.landed = status == PhaseStatus::Done;
                if (outcome.landed) {
                    announce(phase, "done");
                } else {
                    announce(phase, "failed: " + phase.failure());
                    journal.event(state.nowUs, "landing failed: " + phase.failure());
                }
                finished = true;
                return false;
            }
            if (status == PhaseStatus::Failed) {
                outcome.kind = FlightOutcome::Kind::Failed;
                outcome.phase = phase.name();
                outcome.message = phase.failure();
                announce(phase, "failed: " + phase.failure());
                current = phases.size();
            } else {
                announce(phase, "done");
                ++current;
                if (current == phases.size()) {
                    outcome.kind = FlightOutcome::Kind::Completed;
                }
            }
            started = false;
        }
    });

    if (!finished) {
        outcome.kind = FlightOutcome::Kind::Aborted;
        outcome.phase = nameOf(present());
        outcome.message = plant.stopped() ? "interrupted" : "plant channel failed";
        outcome.landed = false;
    }
    journal.flightEnd(
        qpcNowUs(),
        journalOutcome(outcome.kind),
        outcome.phase,
        outcome.message,
        outcome.landed ? JournalEnding::Landed : JournalEnding::Cut);
    signal.end();
    return outcome;
}
