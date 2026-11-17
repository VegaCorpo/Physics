#pragma once

#include <expected>
#include <integration/TimeStep.hpp>
#include <interfaces/IPhysicsEngine.hpp>
#include "collisions/collider.hpp"
#include "components/NewtonianState.hpp"
#include "forces/Gravity.hpp"
#include "forces/GravityField.hpp"
#include "integration/Bodies.hpp"
#include "integration/IntegratorCatalog.hpp"
#include "types/types.hpp"
#include "types/World.hpp"

namespace physics {
    class NewtonianPhysics : public common::IPhysicsEngine {
        public:
            /**
             * @brief Initialize the physics engine and synchronize existing entities.
             *
             * @param registry The entity registry containing the entities to initialize.
             * @param dispatcher to delay function executions.
             */
            NewtonianPhysics() = default;
            ~NewtonianPhysics() override = default;

            void init(common::SpecificDataPhysics world) override;
            /**
             * @brief Advance the physics simulation by one time step.
             *
             * @param registry The entity registry containing the physics components.
             * @param dispatcher to delay function executions.
             * @param dt The time step in seconds.
             */
            void update(double dt) override;

            [[nodiscard]] double stepDuration() const override;

            void physicsPause() override { this->_state = common::ModuleState::PAUSE; };

            void physicsResume() override { this->_state = common::ModuleState::RUNNING; };

            /**
             * @brief Shutdown the physics engine and remove all private physics components from the registry.
             *
             * @param registry The entity registry to clean up.
             */
            void shutdown() override;

            /**
             * @brief Copy Core components into private Physics components before the simulation step.
             *
             * @param registry The entity registry to read from.
             */
            void syncIn(common::SpecificDataPhysics world) override;

            /**
             * @brief Copy computed Physics components back into Core components after the simulation step.
             *
             * @param registry The entity registry to write to.
             */
            common::WorldState publish() override;

            /**
             * @brief Get the name of the physics engine.
             *
             * @return The name of the physics engine.
             */
            [[nodiscard]] std::string getName() const override { return "NewtonianPhysics"; }
            [[nodiscard]] forces::GravityMode getGravityMode() const { return _gravity.mode(); }
            void setGravityMode(forces::GravityMode mode) { _gravity.setMode(mode); }

        private:
            [[nodiscard]] bool _canAdvance(
                const std::expected<common::integration::SubSteps, common::integration::TimeStepError>& subSteps) const;
            [[nodiscard]] static common::integration::TimeStep _timeStepOf(const integration::IIntegrator& integrator);
            void _advance(const integration::IIntegrator& integrator, const common::integration::SubSteps& subSteps);
            void _publishOrientations(common::WorldState& world, std::size_t count) const;
            common::SpecificDataPhysics _worldState;
            NewtonianState _newtonianState;
            forces::GravityField _gravity;
            integration::IntegratorCatalog _integrators;

            Collider _collider;
            common::ModuleState _state = common::ModuleState::RUNNING;
    };
} // namespace physics
