#include "Benchmark.hpp"
#include <algorithm>
#include <chrono>
#include <memory>
#include <ranges>

namespace legacy {

    namespace {

        using Clock = std::chrono::steady_clock;

        struct FrameTiming {
                double updateMs = 0.0;
                double frameMs = 0.0;
        };

        double millisecondsBetween(Clock::time_point start, Clock::time_point end)
        {
            return std::chrono::duration<double, std::milli>(end - start).count();
        }

        FrameTiming timeFrame(const LegacyPlugin& plugin, LegacyWorld& world, double timeStep)
        {
            const auto start = Clock::now();
            plugin.syncIn(world);
            const auto synced = Clock::now();
            plugin.update(world, timeStep);
            const auto finished = Clock::now();
            return {.updateMs = millisecondsBetween(synced, finished), .frameMs = millisecondsBetween(start, finished)};
        }

        double timeInit(const LegacyPlugin& plugin, LegacyWorld& world)
        {
            const auto start = Clock::now();
            plugin.init(world);
            return millisecondsBetween(start, Clock::now());
        }

        void recordFrame(RepeatTimings& timings, const FrameTiming& frame)
        {
            timings.updateMs.push_back(frame.updateMs);
            timings.frameMs.push_back(frame.frameMs);
        }

        RepeatTimings runRepeat(const LegacyPlugin& plugin, const BenchmarkPlan& plan)
        {
            const auto world = std::make_unique<LegacyWorld>();
            populate(world->registry, plan.bodies);
            RepeatTimings timings;
            timings.initMs = timeInit(plugin, *world);

            std::ranges::for_each(std::views::iota(std::size_t{0}, plan.warmup),
                                  [&](std::size_t) { std::ignore = timeFrame(plugin, *world, plan.timeStep); });
            std::ranges::for_each(std::views::iota(std::size_t{0}, plan.frames),
                                  [&](std::size_t) { recordFrame(timings, timeFrame(plugin, *world, plan.timeStep)); });
            timings.nonFinite = countNonFinitePositions(world->registry);
            return timings;
        }

    } // namespace

    std::vector<RepeatTimings> runBenchmark(const LegacyPlugin& plugin, const BenchmarkPlan& plan)
    {
        std::vector<RepeatTimings> repeats;

        repeats.reserve(plan.repeats);
        std::ranges::generate_n(std::back_inserter(repeats), static_cast<std::ptrdiff_t>(plan.repeats),
                                [&] { return runRepeat(plugin, plan); });
        return repeats;
    }

} // namespace legacy
