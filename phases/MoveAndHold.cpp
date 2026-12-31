#include "phases/MoveAndHold.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace {

// The scene runs out beyond this way from the takeoff.
inline constexpr double kPlaceLimitPx = 25.0;
inline constexpr uint64_t kBlindLimitUs = 500000;

} // namespace

void PlaceErrors::add(double errorPx) {
    worstPx = std::fabs(errorPx) > std::fabs(worstPx) ? errorPx : worstPx;
    sumSquares += errorPx * errorPx;
    pictures += 1;
}

double PlaceErrors::rmsPx() const {
    return pictures > 0 ? std::sqrt(sumSquares / pictures) : 0.0;
}

MoveAndHold::MoveAndHold(
    std::string name,
    const PlantModel& model,
    HorizontalPath sideways,
    HorizontalPath forward,
    double heightPx,
    double holdS,
    Guidance guidance)
    : name_(std::move(name)),
      model_(model),
      sideways_(sideways),
      forward_(forward),
      heightPx_(heightPx),
      holdS_(holdS),
      guidance_(guidance) {}

std::string MoveAndHold::intent() const {
    return phaseText(
        "at %.1f px of height go from %+.1f to %+.1f px sideways and from %+.1f to %+.1f px ahead in %.1f s, "
        "then keep the place %.0f s%s",
        heightPx_,
        sideways_.fromPx(),
        sideways_.toPx(),
        forward_.fromPx(),
        forward_.toPx(),
        durationS(),
        holdS_,
        guidance_ == Guidance::Forecast ? ", all on the model's forecast alone" : "");
}

void MoveAndHold::start(uint64_t nowUs) {
    Phase::start(nowUs);
    lastSeenUs_ = nowUs;
}

PhaseStatus MoveAndHold::tick(const PlantState& state, PlantCommand& command) {
    const double timeS = elapsedUs(state) / 1.0e6;
    command.vertical.mode = VerticalCommand::Mode::HoldHeight;
    command.vertical.hRefPx = heightPx_;
    follow(HorizontalAxis::Sideways, timeS, command);
    follow(HorizontalAxis::Forward, timeS, command);
    if (state.verticalUpdated && state.motion != nullptr && state.motion->valid) {
        lastSeenUs_ = state.nowUs;
        sample(*state.motion, timeS);
    }
    if (farthestPx_ > kPlaceLimitPx) {
        return fail(phaseText("the drone went %.1f px away", farthestPx_));
    }
    if (state.nowUs - lastSeenUs_ > kBlindLimitUs) {
        return fail(phaseText("the place was not seen for %.1f s", kBlindLimitUs / 1.0e6));
    }
    if (timeS < durationS() + holdS_) {
        return PhaseStatus::Running;
    }
    report_.finished = true;
    note(phaseText(
        "held: sideways rms %.2f, worst %+.2f px; ahead rms %.2f, worst %+.2f px; height rms %.2f, worst %+.2f px",
        report_.sideways.held.rmsPx(),
        report_.sideways.held.worstPx,
        report_.forward.held.rmsPx(),
        report_.forward.held.worstPx,
        report_.heldHeight.rmsPx(),
        report_.heldHeight.worstPx));
    return PhaseStatus::Done;
}

void MoveAndHold::follow(HorizontalAxis axis, double timeS, PlantCommand& command) const {
    const HorizontalDynamics& dynamics = model_.along(axis);
    if (!dynamics.known()) {
        return;
    }
    HorizontalCommand& along = command.along(axis);
    along.mode = guidance_ == Guidance::Forecast ? HorizontalCommand::Mode::Forecast : HorizontalCommand::Mode::HoldPlace;
    along.soon = pathAlong(axis).at(timeS + dynamics.delayS);
    along.ahead = pathAlong(axis).at(timeS + dynamics.responseS());
}

void MoveAndHold::sample(const PictureMotion& motion, double timeS) {
    const double sideways = motion.of(MotionChannel::Sideways);
    const double forward = motion.of(MotionChannel::Forward);
    farthestPx_ = std::hypot(sideways, forward);
    const bool holding = timeS >= durationS();
    (holding ? report_.sideways.held : report_.sideways.onTheWay).add(sideways - sideways_.at(timeS).placePx);
    (holding ? report_.forward.held : report_.forward.onTheWay).add(forward - forward_.at(timeS).placePx);
    if (holding) {
        report_.heldHeight.add(motion.of(MotionChannel::Height) - heightPx_);
    }
}
