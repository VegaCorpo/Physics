#include "Report.hpp"
#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace legacy {

    namespace {

        constexpr std::string_view RUNNER_NAME = "physics_legacy_runner";

        nlohmann::json repeatToJson(const RepeatTimings& timings)
        {
            return {{"init_ms", timings.initMs},
                    {"update_ms", timings.updateMs},
                    {"frame_ms", timings.frameMs},
                    {"non_finite", timings.nonFinite}};
        }

        nlohmann::json repeatsToJson(const std::vector<RepeatTimings>& repeats)
        {
            nlohmann::json array = nlohmann::json::array();

            std::ranges::transform(repeats, std::back_inserter(array), repeatToJson);
            return array;
        }

    } // namespace

    void writeReport(const Report& report)
    {
        const nlohmann::json document{{"runner", RUNNER_NAME},           {"engine", report.engine},
                                      {"scene", report.options.scene},   {"bodies", report.bodies},
                                      {"dt", report.options.timeStep},   {"frames", report.options.frames},
                                      {"warmup", report.options.warmup}, {"repeats", repeatsToJson(report.repeats)}};
        std::ofstream output(report.options.output);

        if (!output)
            throw std::runtime_error("cannot write " + report.options.output);
        output << document.dump();
    }

} // namespace legacy
