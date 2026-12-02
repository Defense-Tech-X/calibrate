#pragma once

#include "phases/NeutralHold.hpp"
#include "phases/TrackReset.hpp"
#include "phases/VerifyStill.hpp"

#include <vector>

// Precondition "grounded": the drone rests on the ground with a fresh vision track and a
// still point cloud. Every experiment that starts from the ground begins with these phases.
struct Grounded {
    explicit Grounded(Plant& plant) : reset(plant) {}

    std::vector<Phase*> phases() { return { &neutral, &reset, &still }; }

    NeutralHold neutral;
    TrackReset reset;
    VerifyStill still;
};
