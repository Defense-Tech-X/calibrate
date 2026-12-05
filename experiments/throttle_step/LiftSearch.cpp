#include "experiments/throttle_step/LiftSearch.hpp"

#include <algorithm>

namespace {

// Of the slowest experiment that is not slower than countsPerSecond.
double regionBelowAt(double countsPerSecond) {
    double below = kExperiments[0].regionBelow;
    for (const ExperimentSpeed& experiment : kExperiments) {
        if (experiment.countsPerSecond >= countsPerSecond) {
            below = experiment.regionBelow;
        }
    }
    return below;
}

} // namespace

bool searchFinished(const LiftSearch& search) {
    return search.answers.size() >= kExperimentCount;
}

uint16_t regionStart(double answer, double countsPerSecond) {
    return static_cast<uint16_t>(std::clamp<double>(answer - regionBelowAt(countsPerSecond), kAxisMin, kAxisMax));
}

std::vector<RampLeg> planNextExperiment(const LiftSearch& search) {
    std::vector<RampLeg> legs;
    for (size_t index = 0; index < search.answers.size(); ++index) {
        const double speed = kExperiments[index].countsPerSecond;
        legs.push_back({ speed, regionStart(search.answers[index], speed) });
    }
    const size_t next = search.answers.size();
    const double limit = next == 0 ? kAxisMax : search.answers.back() + kExperiments[next - 1].regionBelow;
    legs.push_back({ kExperiments[next].countsPerSecond, static_cast<uint16_t>(std::min<double>(limit, kAxisMax)) });
    return legs;
}

double liftoffThrottle(const LiftSearch& search) {
    return search.answers[kExperimentCount - 1];
}
