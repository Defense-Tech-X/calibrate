#include "experiments/tilt_step/StickHold.hpp"

#include <cmath>
#include <utility>

namespace {

// Long enough for the drag to show: the speed stops growing under the hold and dies in the coast.
inline constexpr uint64_t kHoldUs = 4000000;
inline constexpr uint64_t kCoastUs = 4000000;
// The scene runs out beyond this way from the anchored picture.
inline constexpr double kPlaceLimitPx = 25.0;
inline constexpr uint64_t kBlindLimitUs = 500000;

MotionChannel placeOn(HorizontalAxis axis) {
    return axis == HorizontalAxis::Sideways ? MotionChannel::Sideways : MotionChannel::Forward;
}

MotionChannel tiltOn(HorizontalAxis axis) {
    return axis == HorizontalAxis::Sideways ? MotionChannel::Roll : MotionChannel::Pitch;
}

} // namespace

StickHold::StickHold(
    std::string name, const PlantModel& model, HorizontalAxis axis, StickSide side, uint16_t offset, double heightPx)
    : name_(std::move(name)),
      axis_(axis),
      other_(axis == HorizontalAxis::Sideways ? HorizontalAxis::Forward : HorizontalAxis::Sideways),
      otherKnown_(model.along(other_).known()),
      heldStick_(static_cast<uint16_t>(side == StickSide::Over ? kAxisCenter + offset : kAxisCenter - offset)),
      heightPx_(heightPx) {}

std::string StickHold::intent() const {
    return phaseText(
        "at %.1f px hold the %s stick at %u for %.0f s, then neutral %u for %.0f s; over %.0f px of way the flight lands",
        heightPx_,
        axis_ == HorizontalAxis::Sideways ? "roll" : "pitch",
        heldStick_,
        kHoldUs / 1.0e6,
        kAxisCenter,
        kCoastUs / 1.0e6,
        kPlaceLimitPx);
}

PhaseStatus StickHold::tick(const PlantState& state, PlantCommand& command) {
    command.vertical.mode = VerticalCommand::Mode::HoldHeight;
    command.vertical.hRefPx = heightPx_;
    if (otherKnown_) {
        command.along(other_).mode = HorizontalCommand::Mode::HoldPlace;
    }
    sample(state);
    if (std::fabs(placePx_) > kPlaceLimitPx) {
        return fail(phaseText("the drone went %.1f px along the axis", placePx_));
    }
    if (elapsedUs(state) < kHoldUs) {
        command.along(axis_).stick = heldStick_;
        return PhaseStatus::Running;
    }
    if (!released_) {
        released_ = true;
        report_.heldS = elapsedUs(state) / 1.0e6;
        report_.releasedPx = placePx_;
        report_.tiltDegrees = tiltCount_ > 0 ? tiltSum_ / tiltCount_ : 0.0;
        note(phaseText(
            "stick neutral after %.3f s: place %+.2f px, tilt %+.2f deg", report_.heldS, report_.releasedPx, report_.tiltDegrees));
    }
    if (elapsedUs(state) < kHoldUs + kCoastUs) {
        return PhaseStatus::Running;
    }
    if (state.nowUs - lastSeenUs_ > kBlindLimitUs) {
        return fail("the place was not seen at the end of the coast");
    }
    report_.endPx = placePx_;
    report_.measured = true;
    note(phaseText("place %+.2f px at the end of the coast", report_.endPx));
    return PhaseStatus::Done;
}

void StickHold::sample(const PlantState& state) {
    if (!state.verticalUpdated || state.motion == nullptr || !state.motion->valid) {
        return;
    }
    lastSeenUs_ = state.nowUs;
    placePx_ = state.motion->of(placeOn(axis_));
    if (elapsedUs(state) >= kHoldUs / 2 && elapsedUs(state) < kHoldUs) {
        tiltSum_ += state.motion->of(tiltOn(axis_));
        tiltCount_ += 1;
    }
}
