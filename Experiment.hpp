#pragma once

#include "Plant.hpp"
#include "io/SessionLog.hpp"
#include "journal/JournalWriter.hpp"

#include <cstdint>
#include <string>

struct ExperimentContext {
    Plant& plant;
    SessionLog& session;
    JournalWriter& journal;
    uint64_t sessionId = 0;
    std::string sessionsRoot;
};

struct ExperimentResult {
    // The flight went through all its phases. Whether the model's hypothesis held is in the message.
    bool ok = false;
    std::string message;
};

// An experiment flies on the model, checks one hypothesis of it and records what the drone did.
// It never changes the model: coefficients come from the offline analysis of recorded flights.
class Experiment {
public:
    virtual ~Experiment() = default;
    virtual const char* name() const = 0;
    virtual ExperimentResult run(ExperimentContext& context) = 0;
};

// Opens sessions/<id> tagged with the experiment and routes the plant telemetry and the
// flight journal (journal.bin, with the model the flight starts on) into it.
void openSession(ExperimentContext& context, const char* experiment);
void closeSession(ExperimentContext& context);
