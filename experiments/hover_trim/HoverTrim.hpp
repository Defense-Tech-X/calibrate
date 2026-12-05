#pragma once

#include "Experiment.hpp"

// Step 2. From "grounded", climb and coast at u_eq for 4 s, move the height reference to 8 px
// and hold it for 10 s with the active model's kH and the hold law of the plant; land on the
// same law.
// Staying inside +/- 0.5 px over the last 5 s accepts kH. Crossing the target outside the band
// means decrease kH, staying off the band on one side means increase it. The run does not try
// another value.
class HoverTrimExperiment : public Experiment {
public:
    const char* name() const override;
    ExperimentResult run(ExperimentContext& context) override;
};
