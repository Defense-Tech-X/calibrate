#include "Experiment.hpp"
#include "Plant.hpp"
#include "experiments/hover_trim/HoverTrim.hpp"
#include "experiments/moves/BlindMove.hpp"
#include "experiments/moves/LongHold.hpp"
#include "experiments/moves/PlaceHold.hpp"
#include "experiments/throttle_step/ThrottleStep.hpp"
#include "experiments/tilt_step/TiltStep.hpp"
#include "experiments/tilt_swing/TiltSwing.hpp"
#include "io/Clock.hpp"
#include "model/PlantModel.hpp"

#include <charconv>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace {

// Sessions are written to the shared archive at the repository root (run from D:\projects\bpla).
constexpr const char* kSessionsRoot = "sessions";

void printUsage() {
    std::printf(
        "Usage: calibrate <experiment> [stick]\n"
        "Each run is one flight that checks the active model and records it; the model is never changed.\n"
        "  throttle_step  liftoff, climb, stop and descent on the stick alone; checks u_lift\n"
        "  hover_trim     take the start position and hold it 10 s on the hold law; checks the hold\n"
        "  roll_step      from the start position hold the roll stick right, then as long left; records the way sideways;\n"
        "                 [stick] is how far from the center in counts, %u by default\n"
        "  pitch_step     the same with the pitch stick; records the way ahead\n"
        "  tilt_swing     hard swings of both sticks, %u counts by default; checks the model on large tilts\n"
        "  place_hold     go to places on each side and ahead, then keep the start place a minute; checks the hold\n"
        "  long_hold      keep one point of the air for 5 minutes; checks the hold\n"
        "  blind_move     go to places on each side and ahead on the model's forecast alone; checks the forecast\n",
        TiltStepExperiment::kDefaultStickOffset,
        TiltSwingExperiment::kDefaultStickOffset);
}

bool takesStick(std::string_view name) {
    return name == "roll_step" || name == "pitch_step" || name == "tilt_swing";
}

std::optional<uint16_t> parseStickOffset(std::string_view text) {
    uint16_t offset = 0;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), offset);
    const bool whole = error == std::errc{} && end == text.data() + text.size();
    return whole && offset > 0 && offset < kAxisCenter ? std::optional(offset) : std::nullopt;
}

std::unique_ptr<Experiment> makeExperiment(const std::string& name, uint16_t stickOffset) {
    if (name == "throttle_step") {
        return std::make_unique<ThrottleStepExperiment>();
    }
    if (name == "hover_trim") {
        return std::make_unique<HoverTrimExperiment>();
    }
    if (name == "roll_step") {
        return std::make_unique<TiltStepExperiment>(HorizontalAxis::Sideways, stickOffset);
    }
    if (name == "pitch_step") {
        return std::make_unique<TiltStepExperiment>(HorizontalAxis::Forward, stickOffset);
    }
    if (name == "tilt_swing") {
        return std::make_unique<TiltSwingExperiment>(stickOffset);
    }
    if (name == "place_hold") {
        return std::make_unique<PlaceHoldExperiment>();
    }
    if (name == "long_hold") {
        return std::make_unique<LongHoldExperiment>();
    }
    if (name == "blind_move") {
        return std::make_unique<BlindMoveExperiment>();
    }
    return nullptr;
}

} // namespace

// calibrate flies experiments that check the plant model against the drone and record the flights
// for the offline analysis. It only reads the model. See ROADMAP.md for the plan.
int main(int argc, char** argv) {
    const std::string name = argc > 1 ? argv[1] : "";
    const bool stickGiven = argc == 3 && takesStick(name);
    const uint16_t usualOffset =
        name == "tilt_swing" ? TiltSwingExperiment::kDefaultStickOffset : TiltStepExperiment::kDefaultStickOffset;
    const std::optional<uint16_t> stickOffset = stickGiven ? parseStickOffset(argv[2]) : usualOffset;
    auto experiment = stickOffset && (argc == 2 || stickGiven) ? makeExperiment(name, *stickOffset) : nullptr;
    if (!experiment) {
        printUsage();
        return 1;
    }

    PlantModel model;
    model.load(PlantModel::defaultActivePath());

    JournalWriter journal;
    Plant plant(model);
    SessionLog session;
    try {
        std::printf("calibrate: opening vision points, observation, HID feeder...\n");
        std::fflush(stdout);
        plant.open();
        std::printf("calibrate: channels ready, starting %s (Ctrl+C parks throttle and stops)\n", name.c_str());
        std::fflush(stdout);
        ExperimentContext context{ plant, session, journal, qpcNowUs(), kSessionsRoot };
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
