#include "Experiment.hpp"
#include "Runtime.hpp"
#include "experiments/HoverTrim.hpp"
#include "experiments/ThrottleStep.hpp"
#include "identify/PlantModel.hpp"

#include <cstdio>
#include <exception>
#include <memory>
#include <string>

namespace {

// Sessions are written to the shared archive at the repository root (run from D:\projects\bpla).
constexpr const char* kSessionsRoot = "sessions";

void printUsage() {
    std::printf(
        "Usage: calibrate <experiment>\n"
        "Vertical channel (run in order):\n"
        "  throttle_step  1) visual height/speed channel -> liftoff + stopClimb\n"
        "  hover_trim     2) test active-model k_h for 5s at the locked apex\n");
}

std::unique_ptr<Experiment> makeExperiment(const std::string& name) {
    if (name == "throttle_step") {
        return std::make_unique<ThrottleStepExperiment>();
    }
    if (name == "hover_trim") {
        return std::make_unique<HoverTrimExperiment>();
    }
    return nullptr;
}

} // namespace

// calibrate grows the plant model one coefficient at a time from the vision point cloud
// and the stick commands actually sent. See ROADMAP.md for the plan.
int main(int argc, char** argv) {
    if (argc < 2) {
        printUsage();
        return 1;
    }
    const std::string name = argv[1];
    const std::string activePath = PlantModel::defaultActivePath();

    auto experiment = makeExperiment(name);
    if (!experiment) {
        printUsage();
        return 1;
    }

    SafeRuntime runtime;
    SessionLog session;
    try {
        std::printf("calibrate: opening vision points, observation, HID feeder...\n");
        std::fflush(stdout);
        runtime.setupVisionAndController();
        std::printf("calibrate: channels ready, starting %s (Ctrl+C parks throttle and stops)\n", name.c_str());
        std::fflush(stdout);
        ExperimentContext context{
            runtime,
            session,
            qpcNowUs(),
            kSessionsRoot,
            activePath };
        const ExperimentResult result = experiment->run(context);
        if (runtime.stopped()) {
            std::printf("%s: interrupted (%s)\n", experiment->name(), result.message.c_str());
        } else {
            std::printf("%s: %s\n", experiment->name(), result.message.c_str());
        }
        std::fflush(stdout);
        runtime.shutdown();
        return result.ok ? 0 : 2;
    } catch (const std::exception& ex) {
        std::fprintf(stderr, "%s\n", ex.what());
        std::fflush(stderr);
        runtime.shutdown();
        return 1;
    }
}
