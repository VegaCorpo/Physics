#pragma once

#include <cstddef>
#include <expected>
#include <span>
#include <string>

namespace legacy {

    struct Options {
            std::string library;
            std::string scene;
            std::string output;
            double timeStep = 0.0;
            std::size_t frames = 1;
            std::size_t warmup = 0;
            std::size_t repeats = 1;
    };

    [[nodiscard]] std::expected<Options, std::string> parseOptions(std::span<char* const> arguments);

} // namespace legacy
