#pragma once

#include "flight/Phase.hpp"

// A phase that takes the drone off the ground and leaves it flying at a height reference.
class Takeoff : public Phase {
public:
    // The reference at the end of the phase, where the next one takes over.
    virtual double hRefPx() const = 0;
};
