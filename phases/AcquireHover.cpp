#include "phases/AcquireHover.hpp"

namespace {

inline constexpr uint64_t kClimbHoldUs = 1000000;
inline constexpr uint64_t kClimbLimitUs = 30000000;
inline constexpr uint64_t kCoastUs = 4000000;

} // namespace

std::string AcquireHover::intent() const {
    return phaseText(
        "climb at u_climb=%u until the height is valid and %.1f s more, then coast at u_eq=%u for %.1f s; "
        "the height at the end becomes h_ref",
        uClimb_,
        kClimbHoldUs / 1.0e6,
        uEq_,
        kCoastUs / 1.0e6);
}

PhaseStatus AcquireHover::tick(const PlantState& state, PlantCommand& command) {
    const VisualChannelReport* report = state.verticalUpdated ? state.vertical : nullptr;
    const bool heightSample = report != nullptr && report->heightValid;
    if (heightSample) {
        hRefPx_ = report->visualHeightPx;
    }

    PhaseStatus status = PhaseStatus::Running;
    if (!coasting_) {
        status = climb(state, heightSample);
    }
    if (status == PhaseStatus::Running && coasting_) {
        status = coast(state);
    }
    command.vertical.mode = VerticalCommand::Mode::Throttle;
    command.vertical.throttle = coasting_ ? uEq_ : uClimb_;
    return status;
}

PhaseStatus AcquireHover::climb(const PlantState& state, bool heightSample) {
    if (heightValidUs_ == 0) {
        if (heightSample) {
            heightValidUs_ = state.nowUs;
            note(phaseText("height valid (h=%.2f px), climb %.1f s more", state.vertical->visualHeightPx, kClimbHoldUs / 1.0e6));
        } else if (elapsedUs(state) >= kClimbLimitUs) {
            return fail("climb did not start");
        }
        return PhaseStatus::Running;
    }
    if (state.nowUs - heightValidUs_ >= kClimbHoldUs) {
        coasting_ = true;
        coastStartUs_ = state.nowUs;
        note(phaseText("coast at u_eq=%u", uEq_));
    }
    return PhaseStatus::Running;
}

PhaseStatus AcquireHover::coast(const PlantState& state) {
    if (state.nowUs - coastStartUs_ < kCoastUs) {
        return PhaseStatus::Running;
    }
    const double speed = state.vertical != nullptr && state.vertical->speedValid
        ? state.vertical->visualVerticalSpeedPxPerSecond
        : 0.0;
    note(phaseText("h_ref=%.2f px (v=%.2f px/s)", hRefPx_, speed));
    return PhaseStatus::Done;
}
