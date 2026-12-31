#include "phases/SettleAtHeight.hpp"

#include "phases/StayOver.hpp"

#include <algorithm>
#include <cmath>

namespace {

inline constexpr double kTravelPxPerSecond = 1.5;
inline constexpr double kBandPx = 0.5;
inline constexpr uint64_t kSteadyForUs = 2000000;
inline constexpr uint64_t kLimitUs = 20000000;
// Single clouds scatter by about 0.2 px and leave the band while the drone stands still.
inline constexpr double kSmoothingS = 0.1;

} // namespace

std::string SettleAtHeight::intent() const {
    return phaseText(
        "move h_ref from the takeoff's height to %.1f px at %.1f px/s and hold it on the hold law until the height, "
        "smoothed over %.1f s, has stayed within +-%.1f px for %.0f s",
        targetPx_,
        kTravelPxPerSecond,
        kSmoothingS,
        kBandPx,
        kSteadyForUs / 1.0e6);
}

PhaseStatus SettleAtHeight::tick(const PlantState& state, PlantCommand& command) {
    stayOverTakeoff(state, command);
    follow(state, command);
    if (state.verticalUpdated && state.vertical->heightValid) {
        smoothHeight(*state.vertical);
        if (arrivalUs_ != 0) {
            watchBand(state.nowUs);
        }
    }
    if (inBandSinceUs_ && state.nowUs - *inBandSinceUs_ >= kSteadyForUs) {
        report_.settleS = (*inBandSinceUs_ - arrivalUs_) / 1.0e6;
        note(phaseText(
            "steady at %.2f px: settled %.1f s after arrival, overshoot %.2f px, thr=%u",
            *smoothPx_,
            report_.settleS,
            report_.overshootPx,
            state.stick.throttle));
        return PhaseStatus::Done;
    }
    if (arrivalUs_ != 0 && state.nowUs - arrivalUs_ >= kLimitUs) {
        return fail(phaseText("the height did not settle within %.0f s after h_ref had reached %.1f px", kLimitUs / 1.0e6, targetPx_));
    }
    return PhaseStatus::Running;
}

void SettleAtHeight::follow(const PlantState& state, PlantCommand& command) {
    if (!ramp_) {
        report_.startPx = takeoff_.hRefPx();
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

void SettleAtHeight::smoothHeight(const VisualChannelReport& vertical) {
    if (!smoothPx_) {
        smoothPx_ = vertical.visualHeightPx;
    } else {
        const double dtS = (vertical.measurementTimestampUs - lastHeightUs_) / 1.0e6;
        *smoothPx_ += (1.0 - std::exp(-dtS / kSmoothingS)) * (vertical.visualHeightPx - *smoothPx_);
    }
    lastHeightUs_ = vertical.measurementTimestampUs;
}

void SettleAtHeight::watchBand(uint64_t nowUs) {
    const double pastTarget = report_.targetPx >= report_.startPx ? *smoothPx_ - targetPx_ : targetPx_ - *smoothPx_;
    report_.overshootPx = std::max(report_.overshootPx, pastTarget);
    if (std::fabs(*smoothPx_ - targetPx_) > kBandPx) {
        inBandSinceUs_.reset();
    } else if (!inBandSinceUs_) {
        inBandSinceUs_ = nowUs;
    }
}
