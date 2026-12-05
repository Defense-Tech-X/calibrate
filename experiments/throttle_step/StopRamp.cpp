#include "experiments/throttle_step/StopRamp.hpp"

std::string StopRamp::intent() const {
    return phaseText(
        "from the climb-out throttle lower at %.0f/s until a clean descent (v <= %.1f px/s); the throttle at the "
        "highest height is where the climb stopped",
        kCountsPerSecond,
        kDescentPxPerSecond);
}

void StopRamp::start(uint64_t nowUs) {
    Phase::start(nowUs);
    startThrottle_ = climb_.throttle();
    throttle_ = startThrottle_;
}

PhaseStatus StopRamp::tick(const PlantState& state, PlantCommand& command) {
    const double fallen = kCountsPerSecond * static_cast<double>(elapsedUs(state)) / 1.0e6;
    if (fallen >= startThrottle_) {
        return fail("throttle 0 without a clean descent");
    }
    throttle_ = static_cast<uint16_t>(startThrottle_ - fallen);
    command.vertical.mode = VerticalCommand::Mode::Throttle;
    command.vertical.throttle = throttle_;

    const VisualChannelReport* report = state.verticalUpdated ? state.vertical : nullptr;
    if (report == nullptr || !report->heightValid) {
        return PhaseStatus::Running;
    }
    if (!seen_.apexSeen || report->visualHeightPx > seen_.apexPx) {
        seen_.apexSeen = true;
        seen_.apexPx = report->visualHeightPx;
        seen_.apexThrottle = throttle_;
    }
    const bool cleanDescent = report->speedValid && !report->zeroMotion &&
        report->visualVerticalSpeedPxPerSecond <= kDescentPxPerSecond;
    if (!cleanDescent) {
        return PhaseStatus::Running;
    }
    seen_.descentSeen = true;
    seen_.descentThrottle = throttle_;
    note(phaseText(
        "clean descent at thr=%u (h=%.2f px, v=%.2f px/s); highest h=%.2f px at thr=%u",
        throttle_,
        report->visualHeightPx,
        report->visualVerticalSpeedPxPerSecond,
        seen_.apexPx,
        seen_.apexThrottle));
    return PhaseStatus::Done;
}
