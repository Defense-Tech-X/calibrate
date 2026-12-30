#pragma once

#include "Experiment.hpp"

// From the start position keep the drone at one point of the air for 5 minutes.
// Hypothesis: on the model as it is the drone stays within 0.5 px of the point on all three axes.
class LongHoldExperiment : public Experiment {
public:
    const char* name() const override;
    ExperimentResult run(ExperimentContext& context) override;
};
