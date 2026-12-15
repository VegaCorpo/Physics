#pragma once

#include <components/mass.hpp>
#include <components/position.hpp>
#include <components/velocity.hpp>
#include <entt/entity/registry.hpp>
#include <string>
#include <vector>

namespace legacy {

    struct Body {
            common::components::Position position{};
            common::components::Velocity velocity{};
            common::components::Mass mass{};
    };

    [[nodiscard]] std::vector<Body> loadBodies(const std::string& path);

    void populate(entt::registry& registry, const std::vector<Body>& bodies);

    [[nodiscard]] std::size_t countNonFinitePositions(const entt::registry& registry);

} // namespace legacy
