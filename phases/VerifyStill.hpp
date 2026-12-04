#pragma once

#include "flight/Phase.hpp"

#include <cstdint>

// The point cloud must stand still for a while: the drone rests on the ground and the
// camera sees a stable scene. Shifts that matched too few points are skipped.
class VerifyStill : public Phase {
public:
    const char* name() const override { return "verify_still"; }

    std::string intent() const override {
        return phaseText(
            "throttle 0: the point cloud must stay still for %.1f s (limit %.1f s), the drone rests on the ground",
            kStillForUs / 1.0e6,
            kLimitUs / 1.0e6);
    }

    PhaseStatus tick(const PlantState& state, PlantCommand& command) override {
        command.vertical.mode = VerticalCommand::Mode::Throttle;
        command.vertical.throttle = kAxisMin;
        if (state.sincePrevious != nullptr && state.sincePrevious->valid) {
            if (!state.sincePrevious->still) {
                stillSinceUs_ = 0;
            } else if (stillSinceUs_ == 0) {
                stillSinceUs_ = state.nowUs;
            }
        }
        if (stillSinceUs_ != 0 && state.nowUs - stillSinceUs_ >= kStillForUs) {
            return PhaseStatus::Done;
        }
        if (elapsedUs(state) >= kLimitUs) {
            return fail("drone is not still on the ground");
        }
        return PhaseStatus::Running;
    }

private:
    static constexpr uint64_t kStillForUs = 1000000;
    static constexpr uint64_t kLimitUs = 5000000;

    uint64_t stillSinceUs_ = 0;
};
