#include "experiments/throttle_step/Descend.hpp"

std::string Descend::intent() const {
    return phaseText(
        "hold %u under the descent throttle until h <= %.1f px (limit %.1f s), then the stick down to 0 over %.1f s",
        kBelowCounts,
        kTouchdownPx,
        kLimitUs / 1.0e6,
        kStickDownUs / 1.0e6);
}

void Descend::start(uint64_t nowUs) {
    Phase::start(nowUs);
    const uint16_t descent = stop_.seen().descentThrottle;
    holdThrottle_ = descent > kBelowCounts ? static_cast<uint16_t>(descent - kBelowCounts) : 0;
    throttle_ = holdThrottle_;
}

PhaseStatus Descend::tick(const PlantState& state, PlantCommand& command) {
    command.vertical.mode = VerticalCommand::Mode::Throttle;
    PhaseStatus status = PhaseStatus::Running;
    if (stickGoingDown_) {
        status = stickDown(state);
    } else {
        const VisualChannelReport* report = state.vertical;
        touchdownSeen_ = report != nullptr && report->heightValid && report->visualHeightPx <= kTouchdownPx;
        if (touchdownSeen_ || elapsedUs(state) >= kLimitUs) {
            note(touchdownSeen_ ? phaseText("touchdown at thr=%u", holdThrottle_)
                                : phaseText("no touchdown in %.1f s", kLimitUs / 1.0e6));
            stickGoingDown_ = true;
            stickDownStartUs_ = state.nowUs;
        }
    }
    command.vertical.throttle = static_cast<uint16_t>(throttle_);
    return status;
}

PhaseStatus Descend::stickDown(const PlantState& state) {
    const uint64_t sinceUs = state.nowUs - stickDownStartUs_;
    if (sinceUs >= kStickDownUs) {
        throttle_ = 0.0;
        return PhaseStatus::Done;
    }
    throttle_ = holdThrottle_ * (1.0 - static_cast<double>(sinceUs) / kStickDownUs);
    return PhaseStatus::Running;
}
