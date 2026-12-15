#pragma once

#include <entt/entity/registry.hpp>
#include <entt/signal/dispatcher.hpp>
#include <expected>
#include <string>

namespace legacy {

    struct LegacyWorld {
            entt::registry registry;
            entt::dispatcher dispatcher;
    };

    class LegacyPlugin {
        public:
            [[nodiscard]] static std::expected<LegacyPlugin, std::string> open(const std::string& path);

            void init(LegacyWorld& world) const;
            void syncIn(LegacyWorld& world) const;
            void update(LegacyWorld& world, double timeStep) const;
            [[nodiscard]] std::string name() const;

        private:
            using InitFunction = void (*)(void*, void*);
            using SyncInFunction = void (*)(void*);
            using UpdateFunction = void (*)(void*, void*, double);
            using NameFunction = std::string (*)();

            InitFunction _init = nullptr;
            SyncInFunction _syncIn = nullptr;
            UpdateFunction _update = nullptr;
            NameFunction _name = nullptr;
    };

} // namespace legacy
