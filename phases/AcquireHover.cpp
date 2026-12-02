#include "phases/AcquireHover.hpp"

#include <cstdio>

namespace {

inline constexpr uint64_t kClimbHoldUs = 1000000;
inline constexpr uint64_t kClimbLimitUs = 30000000;
inline constexpr uint64_t kCoastLimitUs = 30000000;

} // namespace

PhaseStatus AcquireHover::tick(const PlantState& state, PlantCommand& command) {
    const VisualChannelReport* report = state.verticalUpdated ? state.vertical : nullptr;
    const bool heightSample = report != nullptr && report->heightValid;
    const bool fullSample = heightSample && report->speedValid;

    PhaseStatus status = PhaseStatus::Running;
    if (!coasting_) {
        status = climb(state, heightSample);
    }
    if (status == PhaseStatus::Running && coasting_) {
        status = coast(state, fullSample);
    }
    if (report != nullptr && report->speedValid) {
        prevSpeed_ = report->visualVerticalSpeedPxPerSecond;
        havePrevSpeed_ = true;
    }

    command.vertical.mode = VerticalCommand::Mode::Throttle;
    command.vertical.throttle = coasting_ ? uEq_ : uLift_;
    return status;
}

PhaseStatus AcquireHover::climb(const PlantState& state, bool heightSample) {
    if (heightValidUs_ == 0) {
        if (heightSample) {
            heightValidUs_ = state.nowUs;
            std::printf("acquire_hover: height valid, hold uLift=%u for %.1fs\n", uLift_, kClimbHoldUs / 1.0e6);
            std::fflush(stdout);
        } else if (elapsedUs(state) >= kClimbLimitUs) {
            return fail("climb did not start");
        }
        return PhaseStatus::Running;
    }
    if (state.nowUs - heightValidUs_ >= kClimbHoldUs) {
        coasting_ = true;
        coastStartUs_ = state.nowUs;
        std::printf("acquire_hover: coast at uEq=%u until speed crosses 0\n", uEq_);
        std::fflush(stdout);
    }
    return PhaseStatus::Running;
}

PhaseStatus AcquireHover::coast(const PlantState& state, bool fullSample) {
    const double speed = fullSample ? state.vertical->visualVerticalSpeedPxPerSecond : 0.0;
    if (fullSample && havePrevSpeed_ && prevSpeed_ > 0.0 && speed <= 0.0) {
        hRefPx_ = state.vertical->visualHeightPx;
        locked_ = true;
        std::printf("acquire_hover: HEIGHT LOCK hRef=%.6g speed=%.6g thr=%u\n", hRefPx_, speed, uEq_);
        std::fflush(stdout);
        return PhaseStatus::Done;
    }
    if (state.nowUs - coastStartUs_ >= kCoastLimitUs) {
        return fail("speed did not reach zero");
    }
    return PhaseStatus::Running;
}
