#include "phases/Land.hpp"

#include "phases/StayOver.hpp"

#include <algorithm>
#include <limits>

namespace {

// The reference goes down at h_ref / kReferenceTimeS, within the speed limits below.
inline constexpr double kReferenceTimeS = 2.0;
inline constexpr double kReferenceFastPxPerSecond = 2.0;
inline constexpr double kReferenceSlowPxPerSecond = 0.5;

// Touchdown: the height down to this over the ground reference. Waiting there for a still drone
// keeps it skating on the ground cushion, so the throttle winds down to 0 over kWindDownUs, as a
// pilot lowers the stick; cut at once it dropped the drone from this height (S4, 728413678469).
inline constexpr double kTouchdownPx = 0.5;
inline constexpr uint64_t kWindDownUs = 2000000;

// Far from the start position the height is off by up to about 1 px and may never get down to
// kTouchdownPx on the ground (1680267673960). Below kNearGroundPx a reference that keeps going
// down moves a flying drone, so a height that found no new low for kStillUs is the ground.
inline constexpr double kNearGroundPx = 2.0;
inline constexpr double kNewLowPx = 0.1;
inline constexpr uint64_t kStillUs = 1000000;

// Without a valid speed this long in the air the landing cannot be controlled.
inline constexpr uint64_t kBlindLimitUs = 1000000;
inline constexpr uint64_t kLimitUs = 40000000;

double referenceSpeed(double referencePx) {
    return std::clamp(referencePx / kReferenceTimeS, kReferenceSlowPxPerSecond, kReferenceFastPxPerSecond);
}

bool scaleNeverLocked(const PlantState& state) {
    return state.vertical == nullptr || state.vertical->heightReason == VisualInvalidReason::ScaleUnlocked;
}

} // namespace

std::string Land::intent() const {
    return phaseText(
               "thr=%u until the height is valid, then the hold law follows h_ref going down at h_ref/%.0f s "
               "within %.1f..%.1f px/s; ",
               startThrottle_,
               kReferenceTimeS,
               kReferenceSlowPxPerSecond,
               kReferenceFastPxPerSecond) +
        phaseText(
            "touchdown at h <= %.1f px, or below %.1f px with no new low for %.0f s: throttle to 0 over %.1f s",
            kTouchdownPx,
            kNearGroundPx,
            kStillUs / 1.0e6,
            kWindDownUs / 1.0e6);
}

PhaseStatus Land::tick(const PlantState& state, PlantCommand& command) {
    if (!started_) {
        started_ = true;
        throttle_ = startThrottle_;
        lastSpeedUs_ = state.nowUs;
        note(phaseText("landing from thr=%u", throttle_));
    }
    const PhaseStatus status = windDownStartUs_ ? windDown(state) : descend(state);
    writeCommand(command);
    if (!windDownStartUs_) {
        stayWhereStarted(state, command);
    }
    return status;
}

PhaseStatus Land::descend(const PlantState& state) {
    if (scaleNeverLocked(state)) {
        note("the vertical scale never locked: the drone did not leave the ground");
        return cutThrottle();
    }
    const VisualChannelReport* report = state.verticalUpdated ? state.vertical : nullptr;
    if (report != nullptr && report->speedValid) {
        lastSpeedUs_ = state.nowUs;
    }
    followReference(state, report);
    const bool heightSeen = ramp_ && report != nullptr && report->heightValid;
    if (heightSeen && (report->visualHeightPx <= kTouchdownPx || standsStill(state.nowUs, report->visualHeightPx))) {
        note(phaseText(
            "touchdown at thr=%u (h=%.2f px, v=%.2f px/s, h_ref %.2f px)",
            throttle_,
            report->visualHeightPx,
            report->speedValid ? report->visualVerticalSpeedPxPerSecond : 0.0,
            ramp_->heightPx()));
        windDownStartUs_ = state.nowUs;
        windDownStartThrottle_ = throttle_;
        return PhaseStatus::Running;
    }
    if (state.nowUs - lastSpeedUs_ >= kBlindLimitUs) {
        return fail(phaseText("no valid vertical speed for %.1f s in the air", kBlindLimitUs / 1.0e6));
    }
    if (elapsedUs(state) >= kLimitUs) {
        return fail(phaseText("no touchdown within %.0f s", kLimitUs / 1.0e6));
    }
    return PhaseStatus::Running;
}

bool Land::standsStill(uint64_t nowUs, double heightPx) {
    if (heightPx > kNearGroundPx || lowestSinceUs_ == 0 || heightPx < lowestPx_ - kNewLowPx) {
        lowestSinceUs_ = nowUs;
        lowestPx_ = heightPx;
        return false;
    }
    return nowUs - lowestSinceUs_ >= kStillUs;
}

void Land::followReference(const PlantState& state, const VisualChannelReport* report) {
    if (!ramp_) {
        if (report == nullptr || !report->heightValid) {
            return;
        }
        ramp_.emplace(report->visualHeightPx, std::numeric_limits<double>::lowest());
        lastRampUs_ = state.nowUs;
        note(phaseText("h_ref from %.2f px down", report->visualHeightPx));
        return;
    }
    throttle_ = state.stick.throttle;
    ramp_->advance(state.nowUs - lastRampUs_, referenceSpeed(ramp_->heightPx()));
    lastRampUs_ = state.nowUs;
}

PhaseStatus Land::windDown(const PlantState& state) {
    const uint64_t sinceUs = state.nowUs - *windDownStartUs_;
    if (sinceUs >= kWindDownUs) {
        return cutThrottle();
    }
    const double left = 1.0 - static_cast<double>(sinceUs) / kWindDownUs;
    throttle_ = static_cast<uint16_t>(windDownStartThrottle_ * left);
    return PhaseStatus::Running;
}

void Land::writeCommand(PlantCommand& command) const {
    if (ramp_ && !windDownStartUs_) {
        command.vertical.mode = VerticalCommand::Mode::HoldHeight;
        command.vertical.hRefPx = ramp_->heightPx();
        command.vertical.vRefPxPerSecond = ramp_->ratePxPerSecond();
        return;
    }
    command.vertical.mode = VerticalCommand::Mode::Throttle;
    command.vertical.throttle = throttle_;
}

// On the ground a tilt would turn the drone over, so once it touches down its sticks are neutral.
void Land::stayWhereStarted(const PlantState& state, PlantCommand& command) {
    if (!place_ && state.motion != nullptr && state.motion->valid) {
        place_ = GroundPlace{ state.motion->of(MotionChannel::Sideways), state.motion->of(MotionChannel::Forward) };
    }
    if (place_) {
        stayOver(state, place_->sidewaysPx, place_->forwardPx, command);
    }
}

PhaseStatus Land::cutThrottle() {
    ramp_.reset();
    throttle_ = 0;
    return PhaseStatus::Done;
}
