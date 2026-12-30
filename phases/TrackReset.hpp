#pragma once

#include "flight/Phase.hpp"
#include "io/TrackingRequest.hpp"

#include <cstdint>
#include <exception>

// Vision redetects its points on the resting drone; the plant then starts a new vertical scale.
class TrackReset : public Phase {
public:
    explicit TrackReset(Plant& plant) : plant_(plant) {}

    const char* name() const override { return "track_reset"; }

    std::string intent() const override {
        return "throttle 0: vision redetects its points on the resting drone, the vertical scale restarts";
    }

    PhaseStatus tick(const PlantState& state, PlantCommand& command) override {
        command.vertical.mode = VerticalCommand::Mode::Throttle;
        command.vertical.throttle = kAxisMin;
        if (!sent_) {
            try {
                request_.send();
            } catch (const std::exception& ex) {
                return fail(ex.what());
            }
            sent_ = true;
        }
        if (request_.applied()) {
            plant_.restartVertical();
            return PhaseStatus::Done;
        }
        if (elapsedUs(state) >= kApplyLimitUs) {
            return fail("vision track reset was not applied within 2s");
        }
        return PhaseStatus::Running;
    }

private:
    static constexpr uint64_t kApplyLimitUs = 2000000;

    Plant& plant_;
    TrackingRequest request_{ TrackingRequest::Kind::Reset };
    bool sent_ = false;
};
