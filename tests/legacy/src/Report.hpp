#pragma once

#include <string>
#include <vector>
#include "Benchmark.hpp"
#include "Options.hpp"

namespace legacy {

    struct Report {
            std::string engine;
            Options options;
            std::size_t bodies = 0;
            std::vector<RepeatTimings> repeats;
    };

    void writeReport(const Report& report);

} // namespace legacy
