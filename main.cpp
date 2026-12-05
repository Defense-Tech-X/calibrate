#include "Experiment.hpp"
#include "Plant.hpp"
#include "experiments/hover_trim/HoverTrim.hpp"
#include "experiments/throttle_step/ThrottleStep.hpp"
#include "io/Clock.hpp"
#include "model/PlantModel.hpp"

#include <cstdio>
#include <exception>
#include <memory>
#include <string>

namespace {

// Sessions are written to the shared archive at the repository root (run from D:\projects\bpla).
constexpr const char* kSessionsRoot = "sessions";

void printUsage() {
    std::printf(
        "Usage: calibrate <experiment> [--restart]\n"
        "Vertical channel (run in order):\n"
        "  throttle_step  1) one experiment of the liftoff throttle u_lift search (1000, then 100/s);\n"
        "                    --restart archives the search next to the model and starts a fresh one\n"
        "  hover_trim     2) test active-model k_h: move to 8 px, hold 10 s\n");
}

std::unique_ptr<Experiment> makeExperiment(const std::string& name, bool restart) {
    if (name == "throttle_step") {
        return std::make_unique<ThrottleStepExperiment>(restart);
    }
    if (name == "hover_trim" && !restart) {
        return std::make_unique<HoverTrimExperiment>();
    }
    return nullptr;
}

} // namespace

// calibrate grows the plant model one coefficient at a time from the vision point cloud
// and the stick commands actually sent. See ROADMAP.md for the plan.
int main(int argc, char** argv) {
    const bool restart = argc == 3 && std::string(argv[2]) == "--restart";
    if (argc < 2 || (argc == 3 && !restart) || argc > 3) {
        printUsage();
        return 1;
    }
    const std::string name = argv[1];
    auto experiment = makeExperiment(name, restart);
    if (!experiment) {
        printUsage();
        return 1;
    }

    const std::string activePath = PlantModel::defaultActivePath();
    PlantModel model;
    model.load(activePath);

    JournalWriter journal;
    Plant plant(model);
    SessionLog session;
    try {
        std::printf("calibrate: opening vision points, observation, HID feeder...\n");
        std::fflush(stdout);
        plant.open();
        std::printf("calibrate: channels ready, starting %s (Ctrl+C parks throttle and stops)\n", name.c_str());
        std::fflush(stdout);
        ExperimentContext context{ plant, session, journal, qpcNowUs(), kSessionsRoot, activePath };
        const ExperimentResult result = experiment->run(context);
        std::printf("%s: %s\n", experiment->name(), result.message.c_str());
        std::fflush(stdout);
        plant.close();
        return result.ok ? 0 : 2;
    } catch (const std::exception& ex) {
        std::fprintf(stderr, "%s\n", ex.what());
        std::fflush(stderr);
        session.close();
        plant.close();
        return 1;
    }
}
