#pragma once

#include "Experiment.hpp"

// Step 2. From "grounded", acquire a hover reference (apex after climb and coast), then hold
// it for 5 s with the active model's kH and the hold law of the plant.
// Staying inside +/- 0.5 px of hRef accepts that value. Samples both above and below hRef
// mean decrease kH and restart. Never rising above hRef means increase kH and restart.
// The run does not try another value.
class HoverTrimExperiment : public Experiment {
public:
    const char* name() const override;
    ExperimentResult run(ExperimentContext& context) override;
};
