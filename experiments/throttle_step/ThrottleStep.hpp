#pragma once

#include "Experiment.hpp"

// Step 1, without a model: one run is one experiment of a pilot's search for u_lift (LiftSearch),
// and one flight through every regime the model check needs: the stick rises until the drone is seen
// lifting, takes it out of its cushion, goes down until the climb stops and a clean descent shows,
// and brings the drone down to the ground. Two experiments, at 1000 and then 100 counts per second
// from where the first showed the drone does not lift yet; the second puts its answer into the
// active model as u_lift. A run after that flies nothing. u_eq comes from the model fitted over the
// recorded flights (analysis/model_check.py).
class ThrottleStepExperiment : public Experiment {
public:
    // restartSearch archives the search state and history and starts a fresh search.
    explicit ThrottleStepExperiment(bool restartSearch) : restartSearch_(restartSearch) {}

    const char* name() const override;
    ExperimentResult run(ExperimentContext& context) override;

private:
    bool restartSearch_;
};
