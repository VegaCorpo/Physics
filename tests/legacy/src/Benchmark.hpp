#pragma once

#include <cstddef>
#include <vector>
#include "LegacyPlugin.hpp"
#include "Scene.hpp"

namespace legacy {

    struct BenchmarkPlan {
            std::vector<Body> bodies;
            double timeStep = 0.0;
            std::size_t frames = 1;
            std::size_t warmup = 0;
            std::size_t repeats = 1;
    };

    struct RepeatTimings {
            double initMs = 0.0;
            std::vector<double> updateMs;
            std::vector<double> frameMs;
            std::size_t nonFinite = 0;
    };

    [[nodiscard]] std::vector<RepeatTimings> runBenchmark(const LegacyPlugin& plugin, const BenchmarkPlan& plan);

} // namespace legacy
