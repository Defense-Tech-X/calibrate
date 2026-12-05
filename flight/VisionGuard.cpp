#include "flight/VisionGuard.hpp"

#include "flight/Phase.hpp"

bool VisionGuard::healthy(const PlantState& state) {
    if (lastCloudUs_ == 0) {
        lastCloudUs_ = state.nowUs;
    }
    if (state.cloud != nullptr) {
        lastCloudUs_ = state.nowUs;
        const size_t points = state.cloud->points.size();
        if (points >= kMinPoints) {
            armed_ = true;
        } else if (armed_) {
            problem_ = phaseText("vision lost: %zu tracked points (< %zu)", points, kMinPoints);
            return false;
        }
    }
    if (state.nowUs - lastCloudUs_ > kMaxCloudGapUs) {
        problem_ = phaseText(
            "vision lost: no point cloud for %.1f s (is vision-client running?)",
            (state.nowUs - lastCloudUs_) / 1.0e6);
        return false;
    }
    return true;
}
