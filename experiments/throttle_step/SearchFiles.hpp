#pragma once

#include "experiments/throttle_step/LiftSearch.hpp"
#include "experiments/throttle_step/StopRamp.hpp"

#include <cstdint>
#include <string>

// The u_lift search lives next to the active model: its state (the answers so far) and the history
// of experiments, one JSON object per line.
struct SearchFiles {
    std::string state;
    std::string history;
};

SearchFiles searchFilesNextTo(const std::string& activeModelPath);

// A missing file is a fresh search. A file without "speeds" is from an older search and throws:
// --restart archives it.
LiftSearch loadSearch(const std::string& path);
void saveSearch(const std::string& path, const LiftSearch& search);

// Renames both files with the session id so the next run starts a fresh search (new scene, new drone).
void archiveSearch(const SearchFiles& files, uint64_t sessionId);

struct ExperimentRecord {
    uint64_t sessionId = 0;
    int experiment = 0;
    std::string outcome;
    std::vector<RampLeg> legs;
    LiftSeen seen;
    uint16_t climbOutThrottle = 0;
    ClimbStop stop;
    bool touchdown = false;
};

// One line of JSON; the same object goes to the session's experiment.json and the history.
std::string recordJson(const ExperimentRecord& record);
void writeText(const std::string& path, const std::string& text, bool append);
