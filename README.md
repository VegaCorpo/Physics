# Physics

N-body gravity module of [OrbitalEngine](https://github.com/VegaCorpo/OrbitalEngine), built as a plugin
(`liborbital_physics.so`) that the Core loads at runtime.

It receives the bodies of a scene, moves them under Newtonian gravity, and returns their new state. Its only contact
with the engine is the `common::IPhysicsEngine` interface from [Common](https://github.com/VegaCorpo/Common), so it
can be swapped with the [PhysicsRelativity](https://github.com/VegaCorpo/PhysicsRelativity) module.

## Features

- **Newtonian gravity** for scenes from a handful of bodies to tens of thousands, using the Barnes–Hut tree
  approximation to stay fast on large scenes.
- **Two integrators**, chosen by the scene: velocity Verlet, cheap and robust, and PEFRL, much more accurate for
  the same cost per simulated second. Both keep the energy of an orbit stable over long runs.
- **Any time scale**: a frame can advance an hour or a year; the module splits it into steps short enough to keep
  orbits accurate.
- **Rotation** of each body around its own axis, and **contact detection** between overlapping bodies.
- **Fast**: multithreaded and vectorized, with no state shared with the other modules.

## Physics or PhysicsRelativity?

| | Physics | PhysicsRelativity |
|---|---|---|
| Gravity | Newton | Newton + first relativistic corrections |
| Best for | Large scenes, from a few bodies to tens of thousands | Small scenes where relativistic effects matter |
| Speed | Multithreaded, vectorized, tree-based approximation | Single thread, exact sum over every pair of bodies |
| Integrator | Chosen by the scene | Always the same one, whatever the scene asks |
| Contact detection | Yes | No |
| Body clocks | No | Yes |

## Quick start

Requires Linux x86-64 with AVX2, CMake ≥ 3.14 and a C++23 compiler with libstdc++. Dependencies (Common, Eigen,
EnTT, Boost, oneTBB) are fetched by CPM.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

From the OrbitalEngine repository, `just release` builds every module and copies this plugin to
`plugins/Physics/`, where the Core loads it.

## Documentation

| Page | What you will find |
|---|---|
| [Using the module](docs/usage.md) | Loading it, scene settings, what an update does, units and limits |
| [Architecture](docs/architecture.md) | The classes, who owns what, and how data flows to and from the Core |
| [Extending the module](docs/extending.md) | Adding an integrator or a force without touching the existing code |
| [Testing](docs/testing.md) | Unit tests and the physics-qa validation tool |
| [Performance](docs/performance.md) | Measured speed, version after version |
| [Accuracy](docs/accuracy.md) | Measured errors against exact orbits, and the known gaps |
| [History](docs/history.md) | How the module evolved, step by step |
| [Changelog](CHANGELOG.md) | Changes of every version |
