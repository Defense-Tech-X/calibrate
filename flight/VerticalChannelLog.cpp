#include "flight/VerticalChannelLog.hpp"

VerticalChannelLog::VerticalChannelLog(const std::string& sessionDir)
    : reports_(sessionDir + "/visual_channel.jsonl", std::ios::binary),
      passportPath_(sessionDir + "/visual_scale.json") {}

void VerticalChannelLog::record(const PlantState& state, const VisualVerticalChannel& channel) {
    if (!state.verticalUpdated) {
        return;
    }
    if (reports_) {
        reports_ << channel.reportJson() << "\n";
        reports_.flush();
    }
    const VisualScalePassport& passport = channel.passport();
    if (passport.normalizationVersion != passportVersion_ || passport.pointIds.size() != passportPoints_) {
        passportVersion_ = passport.normalizationVersion;
        passportPoints_ = passport.pointIds.size();
        writePassport(channel);
    }
}

void VerticalChannelLog::close(const VisualVerticalChannel& channel) {
    writePassport(channel);
    reports_.close();
}

void VerticalChannelLog::writePassport(const VisualVerticalChannel& channel) {
    std::ofstream passport(passportPath_, std::ios::binary);
    if (passport) {
        passport << channel.passportJson();
    }
}
