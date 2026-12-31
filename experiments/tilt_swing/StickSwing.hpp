#pragma once

#include "estimate/StickTilt.hpp"
#include "flight/Phase.hpp"

#include <cstdint>
#include <string>

struct StickSwingReport {
    // Largest tilts seen to both sides, degrees.
    double overDegrees = 0.0;
    double underDegrees = 0.0;
    // Farthest the drone was seen from where the model takes it on the same sticks, px.
    double worstPx = 0.0;
    double rmsPx = 0.0;
    bool measured = false;
};

// Tilts the drone hard one way, twice as long the other way and back again, all in a second: it
// comes to rest near where it started, so the camera sees the same scene under large tilts. Then the
// hold law brings it back to the start. The other axis and the height are held all the time.
class StickSwing : public Phase {
public:
    StickSwing(std::string name, const PlantModel& model, HorizontalAxis axis, int firstSide, uint16_t offset, double heightPx);

    const char* name() const override { return name_.c_str(); }
    std::string intent() const override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const StickSwingReport& report() const { return report_; }

private:
    uint16_t stickAt(uint64_t sinceUs) const;
    void compare(const PlantState& state);

    std::string name_;
    const HorizontalDynamics& dynamics_;
    HorizontalAxis axis_;
    int firstSide_;
    uint16_t offset_;
    double heightPx_;

    StickTilt tilt_;
    bool started_ = false;
    uint64_t lastUs_ = 0;
    double modelPx_ = 0.0;
    double modelSpeed_ = 0.0;
    double sumSquares_ = 0.0;
    int pictures_ = 0;
    StickSwingReport report_;
};
