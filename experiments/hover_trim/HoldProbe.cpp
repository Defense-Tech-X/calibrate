#include "experiments/hover_trim/HoldProbe.hpp"

#include <algorithm>
#include <cmath>

namespace {

inline constexpr double kTravelPxPerSecond = 1.5;
inline constexpr uint64_t kHoldUs = 10000000;
inline constexpr uint64_t kJudgeUs = 5000000;
inline constexpr uint64_t kThrottleWindowUs = 2000000;
inline constexpr double kBandPx = 0.5;

} // namespace

const char* verdictAdvice(KhVerdict verdict) {
    switch (verdict) {
    case KhVerdict::Accept:
        return "stayed inside +-0.5 px of the target, this k_h is good";
    case KhVerdict::Increase:
        return "stayed off the band on one side of the target, increase k_h and restart the test";
    case KhVerdict::Decrease:
        return "left the band and crossed the target (oscillation), decrease k_h and restart the test";
    case KhVerdict::None:
        break;
    }
    return "no verdict";
}

std::string HoldProbe::intent() const {
    return phaseText(
        "move h_ref from the acquired height to %.1f px at %.1f px/s, hold it %.0f s with the model's hold law; "
        "k_h passes if h stays within +-%.1f px over the last %.0f s",
        targetPx_,
        kTravelPxPerSecond,
        kHoldUs / 1.0e6,
        kBandPx,
        kJudgeUs / 1.0e6);
}

PhaseStatus HoldProbe::tick(const PlantState& state, PlantCommand& command) {
    follow(state, command);
    if (arrivalUs_ == 0) {
        return PhaseStatus::Running;
    }
    const uint64_t sinceArrivalUs = state.nowUs - arrivalUs_;
    sample(state, sinceArrivalUs);
    if (sinceArrivalUs < kHoldUs) {
        return PhaseStatus::Running;
    }
    if (!judged_) {
        return fail("no valid height during the judged part of the hold");
    }
    report_.verdict = judge();
    report_.holdThrottle = throttleCount_ > 0 ? throttleSum_ / throttleCount_ : 0.0;
    report_.settled = throttleCount_ > 0 && report_.maxPx - report_.minPx <= 2.0 * kBandPx;
    note(phaseText(
        "overshoot %.2f px, settled %.1f s after arrival; last %.0f s h %.2f..%.2f px, throttle %.0f: %s",
        report_.overshootPx,
        report_.settleS,
        kJudgeUs / 1.0e6,
        report_.minPx,
        report_.maxPx,
        report_.holdThrottle,
        verdictAdvice(report_.verdict)));
    return PhaseStatus::Done;
}

void HoldProbe::follow(const PlantState& state, PlantCommand& command) {
    if (!ramp_) {
        report_.startPx = hover_.hRefPx();
        report_.targetPx = targetPx_;
        ramp_.emplace(report_.startPx, targetPx_);
        lastUs_ = state.nowUs;
    }
    ramp_->advance(state.nowUs - lastUs_, kTravelPxPerSecond);
    lastUs_ = state.nowUs;
    if (arrivalUs_ == 0 && ramp_->arrived()) {
        arrivalUs_ = state.nowUs;
        note(phaseText("h_ref reached %.2f px after %.1f s", targetPx_, elapsedUs(state) / 1.0e6));
    }
    command.vertical.mode = VerticalCommand::Mode::HoldHeight;
    command.vertical.hRefPx = ramp_->heightPx();
    command.vertical.vRefPxPerSecond = ramp_->ratePxPerSecond();
}

void HoldProbe::sample(const PlantState& state, uint64_t sinceArrivalUs) {
    if (sinceArrivalUs >= kHoldUs - kThrottleWindowUs) {
        throttleSum_ += state.stick.throttle;
        throttleCount_ += 1;
    }
    if (!state.verticalUpdated || !state.vertical->heightValid) {
        return;
    }
    const double height = state.vertical->visualHeightPx;
    const double awayFromStart = report_.targetPx >= report_.startPx ? height - targetPx_ : targetPx_ - height;
    report_.overshootPx = std::max(report_.overshootPx, awayFromStart);
    if (std::fabs(height - targetPx_) > kBandPx) {
        report_.settleS = sinceArrivalUs / 1.0e6;
    }
    if (sinceArrivalUs < kHoldUs - kJudgeUs) {
        return;
    }
    aboveRef_ = aboveRef_ || height > targetPx_;
    belowRef_ = belowRef_ || height < targetPx_;
    inBandAll_ = inBandAll_ && std::fabs(height - targetPx_) <= kBandPx;
    report_.minPx = judged_ ? std::min(report_.minPx, height) : height;
    report_.maxPx = judged_ ? std::max(report_.maxPx, height) : height;
    judged_ = true;
}

KhVerdict HoldProbe::judge() const {
    if (inBandAll_) {
        return KhVerdict::Accept;
    }
    return aboveRef_ && belowRef_ ? KhVerdict::Decrease : KhVerdict::Increase;
}
