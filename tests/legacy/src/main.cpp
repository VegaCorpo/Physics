#include <exception>
#include <iostream>
#include <span>
#include "Benchmark.hpp"
#include "LegacyPlugin.hpp"
#include "Options.hpp"
#include "Report.hpp"

namespace {

    constexpr int USAGE_ERROR = 2;
    constexpr int RUN_ERROR = 1;
    constexpr std::string_view USAGE =
        "usage: physics_legacy_runner bench --lib PATH --scene PATH --out PATH --dt SECONDS --frames N "
        "[--warmup N] [--repeats N]";

    int bench(const legacy::Options& options)
    {
        const auto plugin = legacy::LegacyPlugin::open(options.library);

        if (!plugin) {
            std::cerr << "physics_legacy_runner: " << plugin.error() << "\n";
            return RUN_ERROR;
        }
        const legacy::BenchmarkPlan plan{.bodies = legacy::loadBodies(options.scene),
                                         .timeStep = options.timeStep,
                                         .frames = options.frames,
                                         .warmup = options.warmup,
                                         .repeats = options.repeats};
        legacy::writeReport({.engine = plugin->name(),
                             .options = options,
                             .bodies = plan.bodies.size(),
                             .repeats = legacy::runBenchmark(*plugin, plan)});
        return 0;
    }

} // namespace

int main(int argc, char** argv)
{
    const auto options = legacy::parseOptions(std::span<char* const>(argv, static_cast<std::size_t>(argc)));

    if (!options) {
        std::cerr << "error: " << options.error() << "\n" << USAGE << "\n";
        return USAGE_ERROR;
    }
    try {
        return bench(*options);
    }
    catch (const std::exception& error) {
        std::cerr << "physics_legacy_runner: " << error.what() << "\n";
        return RUN_ERROR;
    }
}
