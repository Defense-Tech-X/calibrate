#pragma once

#include "control/PlaceHold.hpp"

#include <algorithm>
#include <cmath>

// A smooth way from one place on an axis to another: it starts and ends at rest without a jump of
// the push (the minimum jerk curve). Before the start it stands at `from`, after the end at `to`.
class HorizontalPath {
public:
    HorizontalPath(double fromPx, double toPx) : fromPx_(fromPx), wayPx_(toPx - fromPx) {
        const double way = std::fabs(wayPx_);
        durationS_ = std::max(
            way * kPeakSpeedShare / kTopSpeedPxPerSecond,
            std::sqrt(way * kPeakAccelerationShare / kTopAccelerationPxPerSecond2));
    }

    static HorizontalPath standing(double placePx) { return HorizontalPath(placePx, placePx); }

    double durationS() const { return durationS_; }
    double fromPx() const { return fromPx_; }
    double toPx() const { return fromPx_ + wayPx_; }

    HorizontalReference at(double timeS) const {
        if (timeS >= durationS_) {
            return { toPx(), 0.0, 0.0 };
        }
        const double s = std::max(timeS / durationS_, 0.0);
        return {
            fromPx_ + wayPx_ * s * s * s * (10.0 + s * (-15.0 + 6.0 * s)),
            wayPx_ / durationS_ * 30.0 * s * s * (1.0 - s) * (1.0 - s),
            wayPx_ / (durationS_ * durationS_) * 60.0 * s * (1.0 - s) * (1.0 - 2.0 * s),
        };
    }

    // The model is measured up to this speed; the push it takes stays under 3 degrees of tilt.
    static constexpr double kTopSpeedPxPerSecond = 2.0;
    static constexpr double kTopAccelerationPxPerSecond2 = 1.0;

private:
    // Peak speed and acceleration of the curve for a unit way in a unit of time.
    static constexpr double kPeakSpeedShare = 1.875;
    static constexpr double kPeakAccelerationShare = 5.774;

    double fromPx_;
    double wayPx_;
    double durationS_ = 0.0;
};
