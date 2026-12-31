#include "phases/ClimbToHeight.hpp"

#include "phases/StayOver.hpp"

namespace {

inline constexpr uint64_t kClimbLimitUs = 30000000;
// The coast only nears its target; this close the next phase takes the rest.
inline constexpr double kArrivedPx = 0.25;

} // namespace

std::string ClimbToHeight::intent() const {
    return phaseText(
        "climb at u_climb=%u until the coast v/k_v reaches %.1f px, then hold on the path of that coast to within %.2f px of it",
        uClimb_,
        targetPx_,
        kArrivedPx);
}

PhaseStatus ClimbToHeight::tick(const PlantState& state, PlantCommand& command) {
    stayOverTakeoff(state, command);
    if (!hRefPx_) {
        if (!coastReachesTarget(state)) {
            command.vertical.mode = VerticalCommand::Mode::Throttle;
            command.vertical.throttle = uClimb_;
            return elapsedUs(state) >= kClimbLimitUs ? fail("climb did not start") : PhaseStatus::Running;
        }
        hRefPx_ = state.vertical->visualHeightPx;
        lastUs_ = state.nowUs;
        note(phaseText(
            "coast from h=%.2f px at v=%.2f px/s", *hRefPx_, state.vertical->visualVerticalSpeedPxPerSecond));
    }
    const double speed = kV_ * (targetPx_ - *hRefPx_);
    *hRefPx_ += speed * (state.nowUs - lastUs_) / 1.0e6;
    lastUs_ = state.nowUs;
    command.vertical.mode = VerticalCommand::Mode::HoldHeight;
    command.vertical.hRefPx = *hRefPx_;
    command.vertical.vRefPxPerSecond = speed;
    return targetPx_ - *hRefPx_ <= kArrivedPx ? PhaseStatus::Done : PhaseStatus::Running;
}

bool ClimbToHeight::coastReachesTarget(const PlantState& state) const {
    if (!state.verticalUpdated || !state.vertical->heightValid || !state.vertical->speedValid) {
        return false;
    }
    return state.vertical->visualHeightPx + state.vertical->visualVerticalSpeedPxPerSecond / kV_ >= targetPx_;
}
