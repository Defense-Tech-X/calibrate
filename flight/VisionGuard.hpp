#pragma once

#include "Plant.hpp"

#include <cstddef>
#include <cstdint>
#include <string>

// Watches the point clouds of a flight: a flight flown without them measures nothing. Vision is
// lost when no cloud came for kMaxCloudGapUs (vision-client down) or when, once a cloud held
// kMinPoints, a cloud holds fewer (the tracked points left the image and are not replenished).
class VisionGuard {
public:
    // False from the tick vision is found lost; problem() says why.
    bool healthy(const PlantState& state);
    const std::string& problem() const { return problem_; }

    static constexpr uint64_t kMaxCloudGapUs = 1000000;
    static constexpr size_t kMinPoints = 20;

private:
    uint64_t lastCloudUs_ = 0;
    bool armed_ = false;
    std::string problem_;
};
