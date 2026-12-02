#include "experiments/ThrottleStep.hpp"

#include "flight/FlightRunner.hpp"
#include "phases/Grounded.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <string>

namespace {

inline constexpr uint16_t kThrottleStep = 80;
// Each throttle value is held this long before the next step (the sweep, not the speed window).
inline constexpr uint64_t kSettleUs = 200000;
// After a valid climb the throttle drops this far below the liftoff stick before the cut sweep.
inline constexpr int kDumpBelowLiftoff = 150;

// Raise from 0 until a clean climb (liftoff), dump below it, cut until a clean descent (stop climb).
class ThrottleSweep : public Phase {
public:
    const char* name() const override { return "sweep"; }

    PhaseStatus tick(const PlantState& state, PlantCommand& command) override {
        if (lastStepUs_ == 0) {
            lastStepUs_ = state.nowUs;
        }
        command.vertical.mode = VerticalCommand::Mode::Throttle;
        const PhaseStatus status = sweep(state);
        command.vertical.throttle = throttle_;
        return status;
    }

    uint16_t liftoffThrottle() const { return liftoff_; }
    uint16_t stopClimbThrottle() const { return stopClimb_; }

private:
    PhaseStatus sweep(const PlantState& state) {
        const VisualChannelReport* report = state.verticalUpdated ? state.vertical : nullptr;
        const bool cleanSpeed = report != nullptr && report->speedValid && !report->zeroMotion;
        const double speed = cleanSpeed ? report->visualVerticalSpeedPxPerSecond : 0.0;

        if (!cutting_ && cleanSpeed && speed > 0.0) {
            liftoff_ = throttle_;
            throttle_ = static_cast<uint16_t>(std::max(0, static_cast<int>(liftoff_) - kDumpBelowLiftoff));
            cutting_ = true;
            lastStepUs_ = state.nowUs;
            std::printf(
                "sweep: LIFTOFF thr=%u -> dump %u; height=%.2f speed=%.2f px/s\n",
                liftoff_,
                throttle_,
                report->visualHeightPx,
                speed);
            std::fflush(stdout);
            return PhaseStatus::Running;
        }
        if (cutting_ && cleanSpeed && speed < 0.0) {
            stopClimb_ = throttle_;
            std::printf(
                "sweep: STOP_CLIMB thr=%u (liftoff was %u) height=%.2f speed=%.2f px/s\n",
                stopClimb_,
                liftoff_,
                report->visualHeightPx,
                speed);
            std::fflush(stdout);
            return PhaseStatus::Done;
        }
        if (state.nowUs - lastStepUs_ < kSettleUs) {
            return PhaseStatus::Running;
        }
        lastStepUs_ = state.nowUs;
        if (!cutting_) {
            const uint32_t next = static_cast<uint32_t>(throttle_) + kThrottleStep;
            if (next > kAxisMax) {
                return fail("max throttle without liftoff");
            }
            throttle_ = static_cast<uint16_t>(next);
        } else {
            if (throttle_ <= kThrottleStep) {
                return fail("thr=0 without descent");
            }
            throttle_ = static_cast<uint16_t>(throttle_ - kThrottleStep);
        }
        return PhaseStatus::Running;
    }

    bool cutting_ = false;
    uint16_t throttle_ = 0;
    uint16_t liftoff_ = 0;
    uint16_t stopClimb_ = 0;
    uint64_t lastStepUs_ = 0;
};

void writeExperimentJson(
    const std::string& path,
    double liftoff,
    double stopClimb,
    int normalizationVersion,
    const char* status) {
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        return;
    }
    out << "{\n  \"experiment\": \"throttle_step\",\n  \"status\": \"" << status << "\",\n"
        << "  \"liftoffThrottle\": " << liftoff << ",\n"
        << "  \"stopClimbThrottle\": " << stopClimb << ",\n"
        << "  \"normalizationVersion\": " << normalizationVersion << "\n}\n";
}

} // namespace

const char* ThrottleStepExperiment::name() const {
    return "throttle_step";
}

ExperimentResult ThrottleStepExperiment::run(ExperimentContext& context) {
    Plant& plant = context.plant;
    openSession(context, name());
    std::printf(
        "throttle_step: step %u / %.1fs; clean climb -> liftoff; dump %d; clean descent -> stopClimb\n",
        kThrottleStep,
        kSettleUs / 1.0e6,
        kDumpBelowLiftoff);
    std::fflush(stdout);

    Grounded grounded(plant);
    ThrottleSweep sweep;
    std::vector<Phase*> phases = grounded.phases();
    phases.push_back(&sweep);

    const std::string sessionDir = context.session.directory();
    VerticalChannelLog channelLog(sessionDir);
    const FlightOutcome outcome = runFlight(plant, phases, channelLog);
    context.session.close();

    ExperimentResult result;
    result.ok = outcome.completed();
    const int scaleVersion = plant.verticalChannel().passport().normalizationVersion;
    writeExperimentJson(
        sessionDir + "/experiment.json",
        sweep.liftoffThrottle(),
        sweep.stopClimbThrottle(),
        scaleVersion,
        result.ok ? "OK" : "INCOMPLETE");

    result.model.setVertical(plant.model().vertical());
    if (result.ok) {
        StickCalibration sticks;
        sticks.liftoffThrottle = sweep.liftoffThrottle();
        sticks.stopClimbThrottle = sweep.stopClimbThrottle();
        result.model.setSticks(sticks);
    }
    saveDraftModel(result.model, sessionDir, context.activeModelPath, result.ok);
    result.message = result.ok
        ? ("liftoff=" + std::to_string(sweep.liftoffThrottle()) +
           " stopClimb=" + std::to_string(sweep.stopClimbThrottle()))
        : (outcome.phase + ": " + outcome.message);
    return result;
}
