#pragma once

#include "Experiment.hpp"

// From the start position go right and ahead on the hold law, which teaches the plant the px of the
// flight. Then go to a place on each side and ahead with the sticks the model alone computes for the
// way, without looking where the drone is, and return on the hold law each time.
// Hypothesis: the drone comes where the model puts it, to within 1 px.
class BlindMoveExperiment : public Experiment {
public:
    const char* name() const override;
    ExperimentResult run(ExperimentContext& context) override;
};
