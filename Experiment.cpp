#include "Experiment.hpp"

#include <cstdio>

#include <windows.h>

void openSession(ExperimentContext& context, const char* experiment) {
    context.session.open(context.sessionId, context.sessionsRoot, experiment);
    context.plant.attachSession(&context.session, context.sessionId);
    context.journal.open(context.session.directory(), context.sessionId, experiment, context.plant.model().toJson());
    context.plant.attachJournal(&context.journal);
    std::printf("%s: session=%s\n", experiment, context.session.directory().c_str());
    std::fflush(stdout);
}

void closeSession(ExperimentContext& context) {
    context.plant.attachJournal(nullptr);
    context.journal.close();
    context.session.close();
}

void saveDraftModel(
    const PlantModel& model,
    const std::string& sessionDir,
    const std::string& activePath,
    bool promote) {
    model.save(sessionDir + "/model.json");
    if (promote) {
        CreateDirectoryA("plant", nullptr);
        CreateDirectoryA("plant/models", nullptr);
        model.save(activePath);
        std::printf("wrote active model: %s\n", activePath.c_str());
    }
}
