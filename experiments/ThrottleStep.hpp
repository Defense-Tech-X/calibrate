#pragma once

#include "Experiment.hpp"

// Step 1. From "grounded", sweep the throttle while the visual vertical channel reports
// height (px) and vertical speed (px/s) in this flight's scale. A clean climb records
// liftoffThrottle; a clean descent after the dump records stopClimbThrottle.
class ThrottleStepExperiment : public Experiment {
public:
    const char* name() const override;
    ExperimentResult run(ExperimentContext& context) override;
};
