#pragma once

#include "flight/Phase.hpp"

#include <cstdint>

// Throttle 0, sticks centered, so the operator can arm the craft and settle the sim UI.
class NeutralHold : public Phase {
public:
    explicit NeutralHold(uint64_t holdUs = 3000000) : holdUs_(holdUs) {}

    const char* name() const override { return "neutral"; }

    std::string intent() const override {
        return phaseText("throttle 0, sticks centered for %.1f s: the operator arms the craft", holdUs_ / 1.0e6);
    }

    PhaseStatus tick(const PlantState& state, PlantCommand& command) override {
        command.vertical.mode = VerticalCommand::Mode::Throttle;
        command.vertical.throttle = kAxisMin;
        return elapsedUs(state) >= holdUs_ ? PhaseStatus::Done : PhaseStatus::Running;
    }

private:
    uint64_t holdUs_;
};
