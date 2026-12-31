#include "experiments/tilt_swing/StickSwing.hpp"

#include "phases/StayOver.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace {

inline constexpr uint64_t kQuarterUs = 250000;
inline constexpr uint64_t kSwingUs = 4 * kQuarterUs;
// The tilt dies away after the sticks are centered; the model is compared to the end of it.
inline constexpr uint64_t kFadeUs = 500000;
inline constexpr uint64_t kReturnUs = 3000000;

MotionChannel placeOn(HorizontalAxis axis) {
    return axis == HorizontalAxis::Sideways ? MotionChannel::Sideways : MotionChannel::Forward;
}

MotionChannel tiltOn(HorizontalAxis axis) {
    return axis == HorizontalAxis::Sideways ? MotionChannel::Roll : MotionChannel::Pitch;
}

} // namespace

StickSwing::StickSwing(
    std::string name, const PlantModel& model, HorizontalAxis axis, int firstSide, uint16_t offset, double heightPx)
    : name_(std::move(name)),
      dynamics_(model.along(axis)),
      axis_(axis),
      firstSide_(firstSide),
      offset_(offset),
      heightPx_(heightPx) {}

std::string StickSwing::intent() const {
    return phaseText(
        "at %.1f px swing the %s stick %+d counts for %.2f s, back the other way for %.2f s and again for %.2f s, "
        "then hold the start place for %.0f s",
        heightPx_,
        axis_ == HorizontalAxis::Sideways ? "roll" : "pitch",
        firstSide_ * offset_,
        kQuarterUs / 1.0e6,
        2 * kQuarterUs / 1.0e6,
        kQuarterUs / 1.0e6,
        kReturnUs / 1.0e6);
}

PhaseStatus StickSwing::tick(const PlantState& state, PlantCommand& command) {
    command.vertical.mode = VerticalCommand::Mode::HoldHeight;
    command.vertical.hRefPx = heightPx_;
    stayOverTakeoff(state, command);
    const uint64_t sinceUs = elapsedUs(state);
    if (sinceUs < kSwingUs + kFadeUs) {
        compare(state);
        HorizontalCommand& along = command.along(axis_);
        along = {};
        along.stick = stickAt(sinceUs);
        return PhaseStatus::Running;
    }
    if (sinceUs < kSwingUs + kFadeUs + kReturnUs) {
        return PhaseStatus::Running;
    }
    if (pictures_ == 0) {
        return fail("the place was not seen during the swing");
    }
    report_.rmsPx = std::sqrt(sumSquares_ / pictures_);
    report_.measured = true;
    note(phaseText(
        "tilt %+.1f..%+.1f deg; seen from the model's place: rms %.2f, worst %+.2f px",
        report_.underDegrees,
        report_.overDegrees,
        report_.rmsPx,
        report_.worstPx));
    return PhaseStatus::Done;
}

uint16_t StickSwing::stickAt(uint64_t sinceUs) const {
    if (sinceUs >= kSwingUs) {
        return kAxisCenter;
    }
    const int side = sinceUs < kQuarterUs || sinceUs >= 3 * kQuarterUs ? firstSide_ : -firstSide_;
    return static_cast<uint16_t>(kAxisCenter + side * offset_);
}

// The model runs on the sticks sent from the place where the swing began.
void StickSwing::compare(const PlantState& state) {
    if (!state.verticalUpdated || state.motion == nullptr || !state.motion->valid) {
        return;
    }
    const double seen = state.motion->of(placeOn(axis_));
    const uint16_t stick = axis_ == HorizontalAxis::Sideways ? state.stick.roll : state.stick.pitch;
    const double before = tilt_.degrees();
    tilt_.advance(state.nowUs, stick, dynamics_);
    if (!started_) {
        started_ = true;
        modelPx_ = seen;
    } else {
        const double dt = static_cast<double>(state.nowUs - lastUs_) / 1.0e6;
        const double push = dynamics_.kA * ((before + tilt_.degrees()) / 2.0 + dynamics_.trim);
        modelPx_ += modelSpeed_ * dt;
        modelSpeed_ += (push - dynamics_.kX * modelSpeed_) * dt;
    }
    lastUs_ = state.nowUs;

    const double error = seen - modelPx_;
    report_.worstPx = std::fabs(error) > std::fabs(report_.worstPx) ? error : report_.worstPx;
    sumSquares_ += error * error;
    pictures_ += 1;
    const double tilt = state.motion->of(tiltOn(axis_));
    report_.overDegrees = std::max(report_.overDegrees, tilt);
    report_.underDegrees = std::min(report_.underDegrees, tilt);
}
