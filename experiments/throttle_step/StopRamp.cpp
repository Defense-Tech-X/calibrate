#include "experiments/throttle_step/StopRamp.hpp"

#include "experiments/throttle_step/LiftSearch.hpp"

std::string StopRamp::intent() const {
    return phaseText(
        "drop to the start of the liftoff region, then lower at %.0f/s until h stays %.1f px under the highest h for "
        "%.1f s; the throttle at the highest h is where the climb stopped",
        kCountsPerSecond,
        kDropPx,
        kSustainUs / 1.0e6);
}

void StopRamp::start(uint64_t nowUs) {
    Phase::start(nowUs);
    startThrottle_ = regionStart(lift_.seen().throttle, lift_.seen().countsPerSecond);
    throttle_ = startThrottle_;
}

PhaseStatus StopRamp::tick(const PlantState& state, PlantCommand& command) {
    const double fallen = kCountsPerSecond * static_cast<double>(elapsedUs(state)) / 1.0e6;
    if (fallen >= startThrottle_) {
        return fail("throttle 0 without a descent");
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
    if (!descentSustained(report->visualHeightPx, state.nowUs)) {
        return PhaseStatus::Running;
    }
    seen_.descentSeen = true;
    seen_.descentThrottle = throttle_;
    note(phaseText(
        "going down at thr=%u (h=%.2f px); highest h=%.2f px at thr=%u",
        throttle_,
        report->visualHeightPx,
        seen_.apexPx,
        seen_.apexThrottle));
    return PhaseStatus::Done;
}

bool StopRamp::descentSustained(double heightPx, uint64_t nowUs) {
    if (heightPx > seen_.apexPx - kDropPx) {
        belowApex_ = false;
        return false;
    }
    if (!belowApex_) {
        belowApex_ = true;
        belowApexSinceUs_ = nowUs;
    }
    return nowUs - belowApexSinceUs_ >= kSustainUs;
}
