#include "experiments/hover_trim/HoldProbe.hpp"

#include "phases/StayOver.hpp"

#include <algorithm>
#include <cmath>

namespace {

inline constexpr uint64_t kHoldUs = 10000000;
inline constexpr uint64_t kJudgeUs = 5000000;
inline constexpr uint64_t kThrottleWindowUs = 2000000;
inline constexpr double kBandPx = 0.5;

} // namespace

const char* verdictText(HoldVerdict verdict) {
    switch (verdict) {
    case HoldVerdict::InBand:
        return "stayed inside +-0.5 px of the target";
    case HoldVerdict::OneSided:
        return "left +-0.5 px on one side of the target";
    case HoldVerdict::Oscillating:
        return "left +-0.5 px and crossed the target (oscillation)";
    case HoldVerdict::None:
        break;
    }
    return "no verdict";
}

std::string HoldProbe::intent() const {
    return phaseText(
        "hold %.1f px %.0f s with the model's hold law; the hypothesis: h stays within +-%.1f px over the last %.0f s",
        report_.targetPx,
        kHoldUs / 1.0e6,
        kBandPx,
        kJudgeUs / 1.0e6);
}

PhaseStatus HoldProbe::tick(const PlantState& state, PlantCommand& command) {
    command.vertical.mode = VerticalCommand::Mode::HoldHeight;
    command.vertical.hRefPx = report_.targetPx;
    stayOverTakeoff(state, command);
    sample(state);
    if (elapsedUs(state) < kHoldUs) {
        return PhaseStatus::Running;
    }
    if (!judged_) {
        return fail("no valid height during the judged part of the hold");
    }
    report_.verdict = judge();
    report_.holdThrottle = throttleCount_ > 0 ? throttleSum_ / throttleCount_ : 0.0;
    report_.settled = throttleCount_ > 0 && report_.maxPx - report_.minPx <= 2.0 * kBandPx;
    note(phaseText(
        "last %.0f s h %.2f..%.2f px, throttle %.0f: %s",
        kJudgeUs / 1.0e6,
        report_.minPx,
        report_.maxPx,
        report_.holdThrottle,
        verdictText(report_.verdict)));
    return PhaseStatus::Done;
}

void HoldProbe::sample(const PlantState& state) {
    if (elapsedUs(state) >= kHoldUs - kThrottleWindowUs) {
        throttleSum_ += state.stick.throttle;
        throttleCount_ += 1;
    }
    if (!state.verticalUpdated || !state.vertical->heightValid || elapsedUs(state) < kHoldUs - kJudgeUs) {
        return;
    }
    const double height = state.vertical->visualHeightPx;
    aboveRef_ = aboveRef_ || height > report_.targetPx;
    belowRef_ = belowRef_ || height < report_.targetPx;
    inBandAll_ = inBandAll_ && std::fabs(height - report_.targetPx) <= kBandPx;
    report_.minPx = judged_ ? std::min(report_.minPx, height) : height;
    report_.maxPx = judged_ ? std::max(report_.maxPx, height) : height;
    judged_ = true;
}

HoldVerdict HoldProbe::judge() const {
    if (inBandAll_) {
        return HoldVerdict::InBand;
    }
    return aboveRef_ && belowRef_ ? HoldVerdict::Oscillating : HoldVerdict::OneSided;
}
