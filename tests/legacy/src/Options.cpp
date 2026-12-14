#include "Options.hpp"
#include <algorithm>
#include <functional>
#include <map>
#include <ranges>

namespace legacy {

    namespace {

        constexpr std::string_view BENCH_MODE = "bench";
        constexpr std::size_t FIRST_OPTION_INDEX = 2;
        constexpr std::size_t FLAG_AND_VALUE = 2;

        using Setter = std::function<void(Options&, const std::string&)>;

        const std::map<std::string, Setter, std::less<>>& setters()
        {
            static const std::map<std::string, Setter, std::less<>> table{
                {"--lib", [](Options& options, const std::string& value) { options.library = value; }},
                {"--scene", [](Options& options, const std::string& value) { options.scene = value; }},
                {"--out", [](Options& options, const std::string& value) { options.output = value; }},
                {"--dt", [](Options& options, const std::string& value) { options.timeStep = std::stod(value); }},
                {"--frames", [](Options& options, const std::string& value) { options.frames = std::stoul(value); }},
                {"--warmup", [](Options& options, const std::string& value) { options.warmup = std::stoul(value); }},
                {"--repeats", [](Options& options, const std::string& value) { options.repeats = std::stoul(value); }},
            };
            return table;
        }

        bool applyOption(Options& options, std::span<char* const> flagAndValue)
        {
            const auto found = setters().find(std::string_view(flagAndValue.front()));

            if (found == setters().end())
                return false;
            found->second(options, flagAndValue.back());
            return true;
        }

        bool isComplete(const Options& options)
        {
            return !options.library.empty() && !options.scene.empty() && !options.output.empty() &&
                options.timeStep > 0.0 && options.frames > 0 && options.repeats > 0;
        }

    } // namespace

    std::expected<Options, std::string> parseOptions(std::span<char* const> arguments)
    {
        if (arguments.size() < FIRST_OPTION_INDEX || std::string_view(arguments[1]) != BENCH_MODE)
            return std::unexpected("the only mode is 'bench'");
        const auto flags = arguments.subspan(FIRST_OPTION_INDEX);
        if (flags.size() % FLAG_AND_VALUE != 0)
            return std::unexpected("every option needs a value");

        Options options;
        const auto pairs = flags | std::views::chunk(FLAG_AND_VALUE);
        const auto unknown =
            std::ranges::find_if(pairs, [&options](auto pair) { return !applyOption(options, std::span(pair)); });
        if (unknown != pairs.end())
            return std::unexpected("unknown option " + std::string((*unknown).front()));
        if (!isComplete(options))
            return std::unexpected("--lib, --scene, --out, --dt, --frames and --repeats are required and positive");
        return options;
    }

} // namespace legacy
