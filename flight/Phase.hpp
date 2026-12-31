#pragma once

#include "Plant.hpp"

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

enum class PhaseStatus { Running, Done, Failed };

// printf-style text for phase intents and notes.
inline std::string phaseText(const char* format, ...) {
    char buffer[256];
    va_list args;
    va_start(args, format);
    std::vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    return buffer;
}

// One step of a flight: reads the plant state, writes the next command, says when it is over.
// intent() and notes say in words what the phase means to do and what it saw; the flight
// journal keeps them for the digest.
class Phase {
public:
    virtual ~Phase() = default;
    virtual const char* name() const = 0;
    virtual std::string intent() const = 0;
    virtual void start(uint64_t nowUs) { startUs_ = nowUs; }
    virtual PhaseStatus tick(const PlantState& state, PlantCommand& command) = 0;
    // The drone meets the ground in this phase, sometimes hard enough to nod: that is not a crash.
    virtual bool bringsToGround() const { return false; }
    const std::string& failure() const { return failure_; }
    std::vector<std::string> takeNotes() { return std::exchange(notes_, {}); }

protected:
    uint64_t elapsedUs(const PlantState& state) const { return state.nowUs - startUs_; }
    PhaseStatus fail(std::string why) {
        failure_ = std::move(why);
        return PhaseStatus::Failed;
    }
    void note(std::string text) { notes_.push_back(std::move(text)); }

private:
    uint64_t startUs_ = 0;
    std::string failure_;
    std::vector<std::string> notes_;
};
