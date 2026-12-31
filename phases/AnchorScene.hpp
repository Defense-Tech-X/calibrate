#pragma once

#include "flight/Phase.hpp"
#include "io/TrackingRequest.hpp"
#include "phases/StayOver.hpp"

#include <cstdint>
#include <exception>

// The picture the drone hovers at becomes the reference: vision places its points against it, and
// the plant keeps the depths it has learnt by then. The drone holds its place and height meanwhile.
class AnchorScene : public Phase {
public:
    AnchorScene(Plant& plant, double heightPx) : plant_(plant), heightPx_(heightPx) {}

    const char* name() const override { return "anchor_scene"; }

    std::string intent() const override {
        return "the current picture becomes the reference of vision's points, the depths learnt on the takeoff stay";
    }

    PhaseStatus tick(const PlantState& state, PlantCommand& command) override {
        command.vertical.mode = VerticalCommand::Mode::HoldHeight;
        command.vertical.hRefPx = heightPx_;
        stayOverTakeoff(state, command);
        if (!sent_) {
            try {
                request_.send();
            } catch (const std::exception& ex) {
                return fail(ex.what());
            }
            sent_ = true;
        }
        if (request_.applied()) {
            return plant_.anchorScene() ? PhaseStatus::Done : fail("the scene cannot be measured on the current picture");
        }
        if (elapsedUs(state) >= kApplyLimitUs) {
            return fail("vision did not take the reference picture within 1 s");
        }
        return PhaseStatus::Running;
    }

private:
    static constexpr uint64_t kApplyLimitUs = 1000000;

    Plant& plant_;
    double heightPx_;
    TrackingRequest request_{ TrackingRequest::Kind::Anchor };
    bool sent_ = false;
};
