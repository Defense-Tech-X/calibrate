#include "experiments/throttle_step/SearchFiles.hpp"

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>

namespace {

inline constexpr const char* kStateName = "throttle_step.json";
inline constexpr const char* kHistoryName = "throttle_step.passes.jsonl";

std::string readFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

// Text right after `"key":`, or empty when the key is absent.
std::string afterKey(const std::string& text, const std::string& key) {
    const std::string needle = "\"" + key + "\":";
    const size_t at = text.find(needle);
    return at == std::string::npos ? std::string{} : text.substr(at + needle.size());
}

std::vector<double> numbersAt(const std::string& text, const std::string& key) {
    const std::string rest = afterKey(text, key);
    const size_t open = rest.find('[');
    const size_t close = rest.find(']');
    std::vector<double> values;
    if (open == std::string::npos || close == std::string::npos || close < open) {
        return values;
    }
    const char* cursor = rest.c_str() + open + 1;
    const char* stop = rest.c_str() + close;
    while (cursor < stop) {
        char* end = nullptr;
        const double value = std::strtod(cursor, &end);
        if (end == cursor) {
            ++cursor;
            continue;
        }
        values.push_back(value);
        cursor = end;
    }
    return values;
}

template <typename Item, typename WriteItem>
void writeList(std::ostream& out, const std::vector<Item>& items, WriteItem writeItem) {
    out << "[";
    for (size_t index = 0; index < items.size(); ++index) {
        out << (index == 0 ? "" : ", ");
        writeItem(items[index]);
    }
    out << "]";
}

void renameIfPresent(const std::filesystem::path& from, const std::filesystem::path& to) {
    if (std::filesystem::exists(from)) {
        std::filesystem::rename(from, to);
        std::printf("archived %s -> %s\n", from.string().c_str(), to.string().c_str());
    }
}

} // namespace

SearchFiles searchFilesNextTo(const std::string& activeModelPath) {
    const std::filesystem::path directory = std::filesystem::path(activeModelPath).parent_path();
    return { (directory / kStateName).string(), (directory / kHistoryName).string() };
}

LiftSearch loadSearch(const std::string& path) {
    LiftSearch search;
    if (!std::filesystem::exists(path)) {
        return search;
    }
    const std::string text = readFile(path);
    if (afterKey(text, "speeds").empty()) {
        throw std::runtime_error(path + " is from an older search: run throttle_step --restart to archive it");
    }
    search.answers = numbersAt(text, "answers");
    return search;
}

void saveSearch(const std::string& path, const LiftSearch& search) {
    std::ostringstream out;
    out << "{\n  \"experiment\": \"throttle_step\",\n  \"speeds\": ";
    writeList(out, std::vector<ExperimentSpeed>(std::begin(kExperiments), std::end(kExperiments)), [&](const ExperimentSpeed& e) {
        out << e.countsPerSecond;
    });
    out << ",\n  \"answers\": ";
    writeList(out, search.answers, [&](double v) { out << v; });
    out << "\n}\n";
    writeText(path, out.str(), false);
}

void archiveSearch(const SearchFiles& files, uint64_t sessionId) {
    const std::string tag = "." + std::to_string(sessionId);
    const std::filesystem::path state(files.state);
    const std::filesystem::path history(files.history);
    renameIfPresent(state, state.parent_path() / ("throttle_step" + tag + ".json"));
    renameIfPresent(history, history.parent_path() / ("throttle_step" + tag + ".passes.jsonl"));
}

std::string recordJson(const ExperimentRecord& record) {
    std::ostringstream out;
    out << "{ \"session\": " << record.sessionId << ", \"experiment\": " << record.experiment << ", \"outcome\": \""
        << record.outcome << "\", \"legs\": ";
    writeList(out, record.legs, [&](const RampLeg& leg) {
        out << "{ \"countsPerSecond\": " << leg.countsPerSecond << ", \"until\": " << leg.until << " }";
    });
    const ClimbStop& stop = record.stop;
    out << ", \"seen\": { \"found\": " << (record.seen.seen ? "true" : "false") << ", \"throttle\": " << record.seen.throttle
        << ", \"countsPerSecond\": " << record.seen.countsPerSecond << " }, \"climbOutThrottle\": " << record.climbOutThrottle
        << ", \"stop\": { \"apexSeen\": " << (stop.apexSeen ? "true" : "false") << ", \"apexThrottle\": " << stop.apexThrottle
        << ", \"apexPx\": " << stop.apexPx << ", \"descentSeen\": " << (stop.descentSeen ? "true" : "false")
        << ", \"descentThrottle\": " << stop.descentThrottle << " }, \"touchdown\": " << (record.touchdown ? "true" : "false")
        << " }";
    return out.str();
}

void writeText(const std::string& path, const std::string& text, bool append) {
    std::ofstream out(path, std::ios::binary | (append ? std::ios::app : std::ios::trunc));
    if (!out) {
        throw std::runtime_error("cannot write " + path);
    }
    out << text;
}
