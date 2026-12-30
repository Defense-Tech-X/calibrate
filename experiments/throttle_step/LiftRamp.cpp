#include "experiments/throttle_step/LiftRamp.hpp"

#include <algorithm>

std::string LiftRamp::intent() const {
    return phaseText("from 0 up at %.0f/s, stopping once the drone is seen lifting (valid height)", kCountsPerSecond);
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
        seen_ = { true, static_cast<uint16_t>(throttle_) };
        note(phaseText("seen lifting at thr=%u", seen_.throttle));
        return PhaseStatus::Done;
    }
    if (throttle_ >= kAxisMax) {
        return fail("full throttle without seeing the drone lift");
    }
    const double seconds = static_cast<double>(state.nowUs - lastUs_) / 1.0e6;
    lastUs_ = state.nowUs;
    throttle_ = std::min<double>(throttle_ + kCountsPerSecond * seconds, kAxisMax);
    return PhaseStatus::Running;
}

uint16_t LiftRamp::regionStart() const {
    return static_cast<uint16_t>(std::max(seen_.throttle - kRegionCounts, static_cast<int>(kAxisMin)));
}
