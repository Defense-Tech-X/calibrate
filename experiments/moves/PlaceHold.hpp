#pragma once

#include "Experiment.hpp"

// From the start position go by planned paths to a place on each side and back, to a place ahead
// and back, keeping every place for a while, then keep the start place for a minute.
// Hypothesis: on the model as it is the drone stays within 1 px of the path and of the place.
class PlaceHoldExperiment : public Experiment {
public:
    const char* name() const override;
    ExperimentResult run(ExperimentContext& context) override;
};
