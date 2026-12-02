#pragma once

#include "Plant.hpp"

#include <cstddef>
#include <fstream>
#include <string>

// visual_channel.jsonl (one report per vertical update) and visual_scale.json (the scale
// passport, rewritten whenever the scale changes) in the session directory.
class VerticalChannelLog {
public:
    explicit VerticalChannelLog(const std::string& sessionDir);

    void record(const PlantState& state, const VisualVerticalChannel& channel);
    void close(const VisualVerticalChannel& channel);

private:
    void writePassport(const VisualVerticalChannel& channel);

    std::ofstream reports_;
    std::string passportPath_;
    int passportVersion_ = -1;
    size_t passportPoints_ = 0;
};
