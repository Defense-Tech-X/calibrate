#pragma once

#include "Experiment.hpp"

// One flight through every regime the model check needs, on the stick alone: the throttle rises
// until the drone is seen lifting, takes it out of its cushion, goes down until the climb stops and
// a clean descent shows, and brings the drone down to the ground. The hold law is not used, so the
// flight records the drone and not the model's control of it.
// Hypothesis: the model's u_lift lies in the region where the drone was seen lifting.
class ThrottleStepExperiment : public Experiment {
public:
    const char* name() const override;
    ExperimentResult run(ExperimentContext& context) override;
};
