#include "phases/AcquireHover.hpp"

namespace {

inline constexpr uint64_t kClimbHoldUs = 1000000;
inline constexpr uint64_t kClimbLimitUs = 30000000;
inline constexpr uint64_t kCoastLimitUs = 30000000;

} // namespace

std::string AcquireHover::intent() const {
    return phaseText(
        "climb at u_lift=%u until the height is valid and %.1f s more, then coast at u_eq=%u until v "
        "crosses 0 downward; that apex becomes h_ref",
        uLift_,
        kClimbHoldUs / 1.0e6,
        uEq_);
}

PhaseStatus AcquireHover::tick(const PlantState& state, PlantCommand& command) {
    const VisualChannelReport* report = state.verticalUpdated ? state.vertical : nullptr;
    const bool heightSample = report != nullptr && report->heightValid;
    const bool fullSample = heightSample && report->speedValid;

    PhaseStatus status = PhaseStatus::Running;
    if (!coasting_) {
        status = climb(state, heightSample);
    }
    if (status == PhaseStatus::Running && coasting_) {
        status = coast(state, fullSample);
    }
    if (report != nullptr && report->speedValid) {
        prevSpeed_ = report->visualVerticalSpeedPxPerSecond;
        havePrevSpeed_ = true;
    }

    command.vertical.mode = VerticalCommand::Mode::Throttle;
    command.vertical.throttle = coasting_ ? uEq_ : uLift_;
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

PhaseStatus AcquireHover::coast(const PlantState& state, bool fullSample) {
    const double speed = fullSample ? state.vertical->visualVerticalSpeedPxPerSecond : 0.0;
    if (fullSample && havePrevSpeed_ && prevSpeed_ > 0.0 && speed <= 0.0) {
        hRefPx_ = state.vertical->visualHeightPx;
        locked_ = true;
        note(phaseText("apex: h_ref=%.2f px (v=%.2f px/s)", hRefPx_, speed));
        return PhaseStatus::Done;
    }
    if (state.nowUs - coastStartUs_ >= kCoastLimitUs) {
        return fail("speed did not reach zero");
    }
    return PhaseStatus::Running;
}
