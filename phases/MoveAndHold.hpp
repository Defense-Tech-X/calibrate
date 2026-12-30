#pragma once

#include "flight/Phase.hpp"
#include "phases/HorizontalPath.hpp"

#include <cstdint>
#include <string>

// How far the drone was from where the reference put it.
struct PlaceErrors {
    double worstPx = 0.0;
    double sumSquares = 0.0;
    int pictures = 0;

    void add(double errorPx);
    double rmsPx() const;
};

struct AxisErrors {
    PlaceErrors onTheWay;
    PlaceErrors held;
};

struct MoveAndHoldReport {
    AxisErrors sideways;
    AxisErrors forward;
    PlaceErrors heldHeight;
    bool finished = false;
};

// What keeps the drone on its path: the hold law, which sees where the drone is, or the model alone.
enum class Guidance { Corrected, Forecast };

// The drone goes over the ground along a planned path and then keeps the place. An axis the model
// does not know yet is left alone, its stick neutral, and only watched.
class MoveAndHold : public Phase {
public:
    MoveAndHold(
        std::string name,
        const PlantModel& model,
        HorizontalPath sideways,
        HorizontalPath forward,
        double heightPx,
        double holdS,
        Guidance guidance = Guidance::Corrected);

    const char* name() const override { return name_.c_str(); }
    std::string intent() const override;
    void start(uint64_t nowUs) override;
    PhaseStatus tick(const PlantState& state, PlantCommand& command) override;

    const HorizontalPath& pathAlong(HorizontalAxis axis) const { return axis == HorizontalAxis::Sideways ? sideways_ : forward_; }
    const MoveAndHoldReport& report() const { return report_; }

private:
    double durationS() const { return std::max(sideways_.durationS(), forward_.durationS()); }
    void follow(HorizontalAxis axis, double timeS, PlantCommand& command) const;
    void sample(const PictureMotion& motion, double timeS);

    std::string name_;
    const PlantModel& model_;
    HorizontalPath sideways_;
    HorizontalPath forward_;
    double heightPx_;
    double holdS_;
    Guidance guidance_;
    double farthestPx_ = 0.0;
    uint64_t lastSeenUs_ = 0;
    MoveAndHoldReport report_;
};
