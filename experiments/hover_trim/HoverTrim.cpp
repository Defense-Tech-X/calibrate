#include "experiments/hover_trim/HoverTrim.hpp"

#include "experiments/hover_trim/HoldProbe.hpp"
#include "flight/FlightRunner.hpp"
#include "phases/AcquireHover.hpp"
#include "phases/Grounded.hpp"
#include "phases/Land.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace {

// Above the ground cushion (~3 px) with room for an overshoot, below the usual coast height (~15 px).
inline constexpr double kTargetPx = 8.0;

std::string formatNum(double value) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6g", value);
    return buf;
}

struct HoverTrimRecord {
    FlightOutcome outcome;
    double uEq = 0.0;
    double uClimb = 0.0;
    VerticalDynamics vertical;
    HoldReport hold;
};

const char* hypothesisName(const HoldReport& hold) {
    if (hold.verdict == HoldVerdict::None) {
        return "not tested";
    }
    return hold.verdict == HoldVerdict::InBand ? "confirmed" : "refuted";
}

void writeExperimentJson(const std::string& path, const HoverTrimRecord& record) {
    std::ofstream out(path, std::ios::binary);
    const HoldReport& hold = record.hold;
    out << "{\n  \"experiment\": \"hover_trim\",\n  \"outcome\": \"" << record.outcome.kindName()
        << "\",\n  \"hypothesis\": \"" << hypothesisName(hold) << "\",\n  \"uEq\": " << formatNum(record.uEq)
        << ",\n  \"uClimb\": " << formatNum(record.uClimb)
        << ",\n  \"kU\": " << formatNum(record.vertical.kU) << ",\n  \"kV\": " << formatNum(record.vertical.kV)
        << ",\n  \"kH\": " << formatNum(record.vertical.kH) << ",\n  \"verdict\": \""
        << verdictText(hold.verdict) << "\",\n  \"startPx\": " << formatNum(hold.startPx)
        << ",\n  \"targetPx\": " << formatNum(hold.targetPx) << ",\n  \"overshootPx\": " << formatNum(hold.overshootPx)
        << ",\n  \"settleS\": " << formatNum(hold.settleS) << ",\n  \"hBelowPx\": " << formatNum(hold.minPx)
        << ",\n  \"hAbovePx\": " << formatNum(hold.maxPx) << ",\n  \"spanPx\": " << formatNum(hold.maxPx - hold.minPx)
        << ",\n  \"holdThrottle\": " << formatNum(hold.holdThrottle)
        << ",\n  \"settled\": " << (hold.settled ? "true" : "false") << "\n}\n";
}

// Empty when the active model can drive this experiment.
std::string missingCoefficients(const PlantModel& model) {
    if (!(model.sticks().climbOutThrottle > 0.0) || !(model.sticks().stopClimbThrottle > 0.0)) {
        return "climbOutThrottle and stopClimbThrottle required on the active model";
    }
    if (!(model.vertical().kU > 0.0) || !(model.vertical().kV > 0.0)) {
        return "kU and kV required; vertical block missing on the active model";
    }
    if (!(model.vertical().kH > 0.0)) {
        return "vertical.kH required on the active model";
    }
    return {};
}

std::string holdText(const HoldReport& hold, double uEq) {
    return phaseText(
        "from %.2f px to %.1f px: overshoot %.2f px, settled %.1f s after arrival, last 5 s h %.2f..%.2f px, "
        "throttle %.0f (model u_eq %.0f)",
        hold.startPx,
        hold.targetPx,
        hold.overshootPx,
        hold.settleS,
        hold.minPx,
        hold.maxPx,
        hold.holdThrottle,
        uEq);
}

} // namespace

const char* HoverTrimExperiment::name() const {
    return "hover_trim";
}

ExperimentResult HoverTrimExperiment::run(ExperimentContext& context) {
    Plant& plant = context.plant;
    const PlantModel& prior = plant.model();
    ExperimentResult result;
    result.message = missingCoefficients(prior);
    if (!result.message.empty()) {
        return result;
    }

    HoverTrimRecord record;
    record.uClimb = prior.sticks().climbOutThrottle;
    record.uEq = prior.sticks().stopClimbThrottle;
    record.vertical = prior.vertical();

    openSession(context, name());
    std::printf(
        "hover_trim: u = uEq - d/kU - (kH/kU)*(h-hRef) - (kV/kU)*(v-vRef); uEq=%s kU=%s kV=%s kH=%s, hold at %.0f px\n",
        formatNum(record.uEq).c_str(),
        formatNum(record.vertical.kU).c_str(),
        formatNum(record.vertical.kV).c_str(),
        formatNum(record.vertical.kH).c_str(),
        kTargetPx);
    std::fflush(stdout);

    const uint16_t uEq = static_cast<uint16_t>(std::lround(record.uEq));
    Grounded grounded(plant);
    AcquireHover hover(static_cast<uint16_t>(std::lround(record.uClimb)), uEq);
    HoldProbe probe(hover, kTargetPx);
    std::vector<Phase*> phases = grounded.phases();
    phases.push_back(&hover);
    phases.push_back(&probe);
    Land land(uEq);

    const std::string sessionDir = context.session.directory();
    record.outcome = runFlight(plant, phases, &land, context.journal);
    closeSession(context);

    record.hold = probe.report();
    writeExperimentJson(sessionDir + "/experiment.json", record);

    result.ok = record.outcome.completed();
    result.message = std::string("hold on the model: ") + hypothesisName(record.hold);
    if (record.hold.verdict != HoldVerdict::None) {
        result.message += std::string(", ") + verdictText(record.hold.verdict) + "\n  " + holdText(record.hold, record.uEq);
    }
    if (!record.outcome.completed()) {
        result.message += "\n  " + record.outcome.phase + ": " + record.outcome.message;
    }
    return result;
}
