#pragma once

#include "Plant.hpp"
#include "io/SessionLog.hpp"
#include "journal/JournalWriter.hpp"
#include "model/PlantModel.hpp"

#include <cstdint>
#include <string>

struct ExperimentContext {
    Plant& plant;
    SessionLog& session;
    JournalWriter& journal;
    uint64_t sessionId = 0;
    std::string sessionsRoot;
    std::string activeModelPath;
};

struct ExperimentResult {
    bool ok = false;
    std::string message;
    PlantModel model;
};

class Experiment {
public:
    virtual ~Experiment() = default;
    virtual const char* name() const = 0;
    virtual ExperimentResult run(ExperimentContext& context) = 0;
};

// Opens sessions/<id> tagged with the experiment and routes the plant telemetry and the
// flight journal (journal.bin) into it.
void openSession(ExperimentContext& context, const char* experiment);
void closeSession(ExperimentContext& context);

// Always writes the session's model.json; promote also replaces the active model.
void saveDraftModel(const PlantModel& model, const std::string& sessionDir, const std::string& activePath, bool promote);
