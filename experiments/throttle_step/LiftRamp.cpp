#include "experiments/throttle_step/LiftRamp.hpp"

#include <algorithm>

std::string LiftRamp::intent() const {
    std::string text = "from 0";
    for (const RampLeg& leg : legs_) {
        text += phaseText(" up at %.0f/s to %u,", leg.countsPerSecond, leg.until);
    }
    return text + " stopping once the drone is seen lifting (valid height)";
}

void LiftRamp::start(uint64_t nowUs) {
    Phase::start(nowUs);
    lastUs_ = nowUs;
}

PhaseStatus LiftRamp::tick(const PlantState& state, PlantCommand& command) {
    const PhaseStatus status = rise(state);
    command.vertical.mode = VerticalCommand::Mode::Throttle;
    command.vertical.throttle = static_cast<uint16_t>(throttle_);
    return status;
}

PhaseStatus LiftRamp::rise(const PlantState& state) {
    if (state.vertical != nullptr && state.vertical->heightValid) {
        seen_ = { true, static_cast<uint16_t>(throttle_), legs_[leg_].countsPerSecond };
        note(phaseText("seen lifting at thr=%u on %.0f/s", seen_.throttle, seen_.countsPerSecond));
        return PhaseStatus::Done;
    }
    if (throttle_ >= legs_.back().until) {
        return fail(phaseText("thr=%u without seeing the drone lift", legs_.back().until));
    }
    const double seconds = static_cast<double>(state.nowUs - lastUs_) / 1.0e6;
    lastUs_ = state.nowUs;
    const RampLeg& leg = legs_[leg_];
    throttle_ = std::min<double>(throttle_ + leg.countsPerSecond * seconds, leg.until);
    if (throttle_ >= leg.until && leg_ + 1 < legs_.size()) {
        leg_ += 1;
    }
    return PhaseStatus::Running;
}
