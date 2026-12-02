#pragma once

#include "Plant.hpp"

#include <cstdint>
#include <string>
#include <utility>

enum class PhaseStatus { Running, Done, Failed };

// One step of a flight: reads the plant state, writes the next command, says when it is over.
class Phase {
public:
    virtual ~Phase() = default;
    virtual const char* name() const = 0;
    virtual void start(uint64_t nowUs) { startUs_ = nowUs; }
    virtual PhaseStatus tick(const PlantState& state, PlantCommand& command) = 0;
    const std::string& failure() const { return failure_; }

protected:
    uint64_t elapsedUs(const PlantState& state) const { return state.nowUs - startUs_; }
    PhaseStatus fail(std::string why) {
        failure_ = std::move(why);
        return PhaseStatus::Failed;
    }

private:
    uint64_t startUs_ = 0;
    std::string failure_;
};
