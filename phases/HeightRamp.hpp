#pragma once

#include <algorithm>
#include <cstdint>

// A height reference for the hold law that travels toward a target and stops there.
// rate is the reference's own speed, the v_ref of the hold law.
class HeightRamp {
public:
    HeightRamp(double fromPx, double targetPx) : heightPx_(fromPx), targetPx_(targetPx) {}

    // Moves the reference toward the target by at most speedPxPerSecond * dt.
    void advance(uint64_t dtUs, double speedPxPerSecond) {
        if (dtUs == 0) {
            return;
        }
        const double dtS = static_cast<double>(dtUs) / 1.0e6;
        const double step = speedPxPerSecond * dtS;
        const double move = std::clamp(targetPx_ - heightPx_, -step, step);
        heightPx_ += move;
        ratePxPerSecond_ = move / dtS;
    }

    double heightPx() const { return heightPx_; }
    double ratePxPerSecond() const { return ratePxPerSecond_; }
    bool arrived() const { return heightPx_ == targetPx_; }

private:
    double heightPx_;
    double targetPx_;
    double ratePxPerSecond_ = 0.0;
};
