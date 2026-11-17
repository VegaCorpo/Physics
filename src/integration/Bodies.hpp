#pragma once

#include <integration/IIntegrator.hpp>
#include <types/World.hpp>
#include "components/NewtonianState.hpp"

namespace physics::integration {
    struct Bodies {
            common::SpecificDataPhysics& world;
            NewtonianState& state;
    };

    using IAccelerationField = common::integration::IAccelerationField<NewtonianState>;
    using IIntegrator = common::integration::IIntegrator<Bodies, NewtonianState>;
} // namespace physics::integration
