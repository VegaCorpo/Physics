# Extending the module

New behaviour is added by writing a new class behind an existing interface, never by adding conditions to the
existing classes. The interfaces come from `Common/integration` and are specialised for this module in
`src/integration/Bodies.hpp`.

## Adding an integrator

1. Implement `physics::integration::IIntegrator`:
   - `step(bodies, field, duration)` advances the bodies by `duration`. Call `field.compute(bodies.state)` whenever
     fresh accelerations are needed, and reuse `motion::kick` and `motion::drift` (`src/integration/Motion.hpp`)
     to move velocities and positions.
   - `forceEvaluationsPerStep()` returns how many times `step` computes gravity. The module uses it to size the
     steps, so that every integrator costs the same per simulated second.
2. Register it in the `IntegratorCatalog` constructor, under its `common::IntegratorType`.
3. If the integrator is new to the whole engine, add its value to `common::IntegratorType` in Common first, so that
   scenes can ask for it.

```cpp
class MyIntegrator : public physics::integration::IIntegrator {
    public:
        void step(const Bodies& bodies, IAccelerationField& field, double duration) const override;

        [[nodiscard]] std::size_t forceEvaluationsPerStep() const noexcept override;
};
```

Velocities live in `bodies.world`, positions and accelerations in `bodies.state`.

## Adding a force

Accelerations come from `physics::integration::IAccelerationField`, whose only method,
`compute(NewtonianState&)`, fills the acceleration arrays of the state. `GravityField` is the module's
implementation.

To add an effect on top of gravity, write a field that receives the gravity field, lets it compute first, then adds
its own contribution. PhysicsRelativity uses this pattern to add relativistic corrections to Newtonian gravity.
Keep the octree of `GravityField` reachable: the contact detection reuses it.

## Adding a source file

Add every new `.cpp` to `add_library` in `CMakeLists.txt`, and to `tests/unit/CMakeLists.txt` if a unit test uses
it.

## Code style

Contributions follow the
[OrbitalEngine contribution guide](https://github.com/VegaCorpo/OrbitalEngine/blob/main/HOWTOCONTRIBUTE.md) for
branches, commits and pull requests. In the code itself:

- one responsibility per class and per function, and short functions with flat logic;
- explicit names and named constants instead of literal values;
- no comments: names carry the meaning;
- errors returned with `std::expected` rather than ignored;
- formatting and static analysis with the `.clang-format` and `.clang-tidy` files at the root of OrbitalEngine.
