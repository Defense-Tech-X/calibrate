#pragma once

#include "Experiment.hpp"
#include "model/HorizontalDynamics.hpp"

#include <cstdint>

// From the start position the roll or pitch stick is held over the center for 4 s and centered for
// 4 s, then the same under the center; land.
// Hypothesis: equal holds bring the drone back, to within a quarter of the way.
class TiltStepExperiment : public Experiment {
public:
    // Counts from the center: a tilt of about 1.2 degrees.
    static constexpr uint16_t kDefaultStickOffset = 512;

    TiltStepExperiment(HorizontalAxis axis, uint16_t stickOffset) : axis_(axis), stickOffset_(stickOffset) {}

    const char* name() const override { return axis_ == HorizontalAxis::Sideways ? "roll_step" : "pitch_step"; }
    ExperimentResult run(ExperimentContext& context) override;

private:
    HorizontalAxis axis_;
    uint16_t stickOffset_;
};
