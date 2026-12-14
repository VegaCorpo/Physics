#include "Scene.hpp"
#include <algorithm>
#include <cmath>
#include <components/acceleration.hpp>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace legacy {

    namespace {

        template <typename Vector>
        Vector readVector(const nlohmann::json& node)
        {
            return Vector{node.at("x").get<double>(), node.at("y").get<double>(), node.at("z").get<double>()};
        }

        common::components::Mass readMass(const nlohmann::json& node)
        {
            return {node.at("mantissa").get<float>(), node.at("exponent").get<int>()};
        }

        Body readBody(const nlohmann::json& entity)
        {
            const nlohmann::json& components = entity.at("components");

            return {.position = readVector<common::components::Position>(components.at("Position")),
                    .velocity = readVector<common::components::Velocity>(components.at("Velocity")),
                    .mass = readMass(components.at("Mass"))};
        }

        void addBody(entt::registry& registry, const Body& body)
        {
            const entt::entity entity = registry.create();

            registry.emplace<common::components::Position>(entity, body.position);
            registry.emplace<common::components::Velocity>(entity, body.velocity);
            registry.emplace<common::components::Acceleration>(entity);
            registry.emplace<common::components::Mass>(entity, body.mass);
        }

        bool isFinite(const common::components::Position& position)
        {
            return std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z);
        }

    } // namespace

    std::vector<Body> loadBodies(const std::string& path)
    {
        std::ifstream input(path);

        if (!input)
            throw std::runtime_error("cannot open scene " + path);
        const nlohmann::json entities = nlohmann::json::parse(input).at("entities");
        std::vector<Body> bodies;
        bodies.reserve(entities.size());
        std::ranges::transform(entities, std::back_inserter(bodies), readBody);
        return bodies;
    }

    void populate(entt::registry& registry, const std::vector<Body>& bodies)
    {
        std::ranges::for_each(bodies, [&registry](const Body& body) { addBody(registry, body); });
    }

    std::size_t countNonFinitePositions(const entt::registry& registry)
    {
        const auto positions = registry.view<const common::components::Position>();

        return static_cast<std::size_t>(
            std::ranges::count_if(positions, [&positions](const entt::entity entity)
                                  { return !isFinite(positions.get<const common::components::Position>(entity)); }));
    }

} // namespace legacy
