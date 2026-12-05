#include "experiments/throttle_step/ClimbOut.hpp"

std::string ClimbOut::intent() const {
    return phaseText(
        "from the liftoff throttle raise by %u every %.1f s while the climb is slower than %.1f px/s, until h >= "
        "%.1f px (limit %.1f s): out of the cushion",
        kStepCounts,
        kStepUs / 1.0e6,
        kClimbPxPerSecond,
        kTargetPx,
        kLimitUs / 1.0e6);
}

void ClimbOut::start(uint64_t nowUs) {
    Phase::start(nowUs);
    throttle_ = lift_.seen().throttle;
    lastStepUs_ = nowUs;
}

PhaseStatus ClimbOut::tick(const PlantState& state, PlantCommand& command) {
    command.vertical.mode = VerticalCommand::Mode::Throttle;
    command.vertical.throttle = throttle_;
    const VisualChannelReport* report = state.vertical;
    if (report != nullptr && report->heightValid && report->visualHeightPx >= kTargetPx) {
        note(phaseText("out of the cushion at thr=%u (h=%.2f px)", throttle_, report->visualHeightPx));
        return PhaseStatus::Done;
    }
    if (elapsedUs(state) >= kLimitUs) {
        return fail("target height not reached");
    }
    const bool climbingSlowly = report != nullptr && report->speedValid &&
        report->visualVerticalSpeedPxPerSecond < kClimbPxPerSecond;
    if (climbingSlowly && state.nowUs - lastStepUs_ >= kStepUs && throttle_ <= kAxisMax - kStepCounts) {
        lastStepUs_ = state.nowUs;
        throttle_ = static_cast<uint16_t>(throttle_ + kStepCounts);
        command.vertical.throttle = throttle_;
    }
    return PhaseStatus::Running;
}
