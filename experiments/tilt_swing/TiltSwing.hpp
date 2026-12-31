#pragma once

#include "Experiment.hpp"

#include <cstdint>

// From the start position hard swings of the roll and then of the pitch stick, to both sides first.
// Hypothesis: on large tilts too the drone is seen where the model takes it on the sticks sent, to
// within kBandPx.
class TiltSwingExperiment : public Experiment {
public:
    // Counts from the center: a tilt of about 10 degrees.
    static constexpr uint16_t kDefaultStickOffset = 4096;
    static constexpr double kBandPx = 0.5;

    explicit TiltSwingExperiment(uint16_t stickOffset) : stickOffset_(stickOffset) {}

    const char* name() const override { return "tilt_swing"; }
    ExperimentResult run(ExperimentContext& context) override;

private:
    uint16_t stickOffset_;
};
