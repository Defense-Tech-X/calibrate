#include "experiments/HoverTrim.hpp"

#include "flight/FlightRunner.hpp"
#include "phases/AcquireHover.hpp"
#include "phases/Grounded.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

namespace {

inline constexpr uint64_t kProbeUs = 5000000;
inline constexpr double kBandPx = 0.5;

std::string formatNum(double value) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6g", value);
    return buf;
}

enum class KhVerdict { None, Accept, Increase, Decrease };

const char* verdictAdvice(KhVerdict verdict) {
    switch (verdict) {
    case KhVerdict::Accept:
        return "stayed inside +-0.5 px of h_ref, this value is good";
    case KhVerdict::Increase:
        return "did not climb to h_ref, increase k_h and restart the test";
    case KhVerdict::Decrease:
        return "left the h_ref band upward or oscillated, decrease k_h and restart the test";
    case KhVerdict::None:
        break;
    }
    return "no verdict";
}

// Holds the acquired hRef with the plant's hold law for kProbeUs and judges the model's kH.
class KhProbe : public Phase {
public:
    explicit KhProbe(const AcquireHover& hover) : hover_(hover) {}

    const char* name() const override { return "kh_probe"; }

    std::string intent() const override {
        return phaseText(
            "hold h_ref=%.2f px for %.1f s with the model's hold law; k_h passes if h stays within +-%.1f px",
            hover_.hRefPx(),
            kProbeUs / 1.0e6,
            kBandPx);
    }

    PhaseStatus tick(const PlantState& state, PlantCommand& command) override {
        command.vertical.mode = VerticalCommand::Mode::HoldHeight;
        command.vertical.hRefPx = hover_.hRefPx();
        if (state.verticalUpdated && state.vertical->heightValid) {
            sample(state.vertical->visualHeightPx);
        }
        if (!haveSample_ || elapsedUs(state) < kProbeUs) {
            return PhaseStatus::Running;
        }
        verdict_ = judge();
        note(phaseText("h %.2f..%.2f px: %s", minH_, maxH_, verdictAdvice(verdict_)));
        return PhaseStatus::Done;
    }

    KhVerdict verdict() const { return verdict_; }
    double minHeightPx() const { return minH_; }
    double maxHeightPx() const { return maxH_; }
    double spanPx() const { return maxH_ - minH_; }

private:
    void sample(double height) {
        const double hRef = hover_.hRefPx();
        aboveRef_ = aboveRef_ || height > hRef;
        belowRef_ = belowRef_ || height < hRef;
        inBandAll_ = inBandAll_ && std::fabs(height - hRef) <= kBandPx;
        minH_ = haveSample_ ? std::min(minH_, height) : height;
        maxH_ = haveSample_ ? std::max(maxH_, height) : height;
        haveSample_ = true;
    }

    KhVerdict judge() const {
        if (inBandAll_) {
            return KhVerdict::Accept;
        }
        if (aboveRef_ && belowRef_) {
            return KhVerdict::Decrease;
        }
        return aboveRef_ ? KhVerdict::Decrease : KhVerdict::Increase;
    }

    const AcquireHover& hover_;
    bool haveSample_ = false;
    bool aboveRef_ = false;
    bool belowRef_ = false;
    bool inBandAll_ = true;
    double minH_ = 0.0;
    double maxH_ = 0.0;
    KhVerdict verdict_ = KhVerdict::None;
};

const char* verdictMessage(KhVerdict verdict) {
    switch (verdict) {
    case KhVerdict::Increase:
        return "increase kH and restart";
    case KhVerdict::Decrease:
        return "decrease kH and restart";
    case KhVerdict::Accept:
    case KhVerdict::None:
        break;
    }
    return "";
}

struct HoverTrimRecord {
    bool ok = false;
    double uEq = 0.0;
    double uLift = 0.0;
    VerticalDynamics vertical;
    double hRefPx = 0.0;
    bool heightLocked = false;
    double spanPx = 0.0;
    double hBelowPx = 0.0;
    double hAbovePx = 0.0;
};

void writeExperimentJson(const std::string& path, const HoverTrimRecord& record) {
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        return;
    }
    out << "{\n  \"experiment\": \"hover_trim\",\n  \"status\": \""
        << (record.ok ? "OK" : "INCOMPLETE") << "\",\n  \"uEq\": " << formatNum(record.uEq)
        << ",\n  \"uLift\": " << formatNum(record.uLift)
        << ",\n  \"kU\": " << formatNum(record.vertical.kU)
        << ",\n  \"kV\": " << formatNum(record.vertical.kV)
        << ",\n  \"kH\": " << (record.ok ? formatNum(record.vertical.kH) : "0")
        << ",\n  \"kHMeasured\": " << (record.ok ? "true" : "false")
        << ",\n  \"hRefPx\": " << formatNum(record.hRefPx)
        << ",\n  \"heightLocked\": " << (record.heightLocked ? "true" : "false")
        << ",\n  \"spanPx\": " << formatNum(record.spanPx)
        << ",\n  \"hBelowPx\": " << formatNum(record.hBelowPx)
        << ",\n  \"hAbovePx\": " << formatNum(record.hAbovePx)
        << "\n}\n";
}

// Empty when the active model can drive this experiment.
std::string missingCoefficients(const PlantModel& model) {
    if (!(model.sticks().liftoffThrottle > 0.0) || !(model.sticks().stopClimbThrottle > 0.0)) {
        return "liftoffThrottle + stopClimbThrottle required; run throttle_step first";
    }
    if (!(model.vertical().kU > 0.0) || !(model.vertical().kV > 0.0)) {
        return "kU and kV required; vertical block missing on the active model";
    }
    if (!(model.vertical().kH > 0.0)) {
        return "vertical.kH required on the active model";
    }
    return {};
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
    record.uLift = prior.sticks().liftoffThrottle;
    record.uEq = prior.sticks().stopClimbThrottle;
    record.vertical = prior.vertical();

    openSession(context, name());
    std::printf(
        "hover_trim: u = uEq - (kH/kU)*(h-hRef) - (kV/kU)*v; uEq=%s kU=%s kV=%s one kH=%s for %.0fs\n",
        formatNum(record.uEq).c_str(),
        formatNum(record.vertical.kU).c_str(),
        formatNum(record.vertical.kV).c_str(),
        formatNum(record.vertical.kH).c_str(),
        kProbeUs / 1.0e6);
    std::fflush(stdout);

    Grounded grounded(plant);
    AcquireHover hover(
        static_cast<uint16_t>(std::lround(record.uLift)),
        static_cast<uint16_t>(std::lround(record.uEq)));
    KhProbe probe(hover);
    std::vector<Phase*> phases = grounded.phases();
    phases.push_back(&hover);
    phases.push_back(&probe);

    const std::string sessionDir = context.session.directory();
    const FlightOutcome outcome = runFlight(plant, phases, context.journal);
    closeSession(context);

    record.ok = outcome.completed() && probe.verdict() == KhVerdict::Accept;
    record.hRefPx = hover.hRefPx();
    record.heightLocked = hover.locked();
    if (record.ok) {
        record.spanPx = probe.spanPx();
        record.hBelowPx = probe.minHeightPx();
        record.hAbovePx = probe.maxHeightPx();
    }
    writeExperimentJson(sessionDir + "/experiment.json", record);

    result.ok = record.ok;
    result.model = prior;
    saveDraftModel(result.model, sessionDir, context.activeModelPath, result.ok);
    if (result.ok) {
        result.message = "kH=" + formatNum(record.vertical.kH) + " span=" + formatNum(record.spanPx) +
            " hRef=" + formatNum(record.hRefPx);
    } else if (outcome.completed()) {
        result.message = verdictMessage(probe.verdict());
    } else {
        result.message = outcome.phase + ": " + outcome.message;
    }
    return result;
}
