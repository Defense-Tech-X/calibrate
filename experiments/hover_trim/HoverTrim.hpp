#pragma once

#include "Experiment.hpp"

// From "grounded", climb and coast at u_eq for 4 s, move the height reference to 8 px and hold it
// for 10 s with the hold law of the active model; land on the same law.
// Hypothesis: on the model as it is the height stays inside +/- 0.5 px over the last 5 s.
class HoverTrimExperiment : public Experiment {
public:
    const char* name() const override;
    ExperimentResult run(ExperimentContext& context) override;
};
