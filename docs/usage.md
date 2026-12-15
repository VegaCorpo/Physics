# Using the module

## Loading it

From the OrbitalEngine repository, `just release` builds every module and copies `liborbital_physics.so` to
`plugins/Physics/`, where the Core loads it at startup.

## Scene settings

The module reads these settings from the `common::SpecificDataPhysics` the Core sends it:

| Setting | Effect |
|---|---|
| `integrator` | `PEFRL` (default) or `VERLET`. PEFRL is much more accurate for the same cost per simulated second (see [Accuracy](accuracy.md)); Verlet has the cheapest single step. |
| `epsilon` | Smallest distance the gravity computation allows between two bodies, so that bodies passing very close do not receive huge kicks. When it is `0`, the module derives one from the size of the smallest body. |
| `radius` of each body | Used for contact detection only. |

## What an update does

- The Core asks the module for its step length with `stepDuration()`, then calls `update(dt)` with a whole number of
  steps. `dt` can cover anything from an hour to years: the module runs as many steps as needed.
- Gravity uses the Barnes–Hut approximation, which keeps scenes of tens of thousands of bodies fast. See
  [Performance](performance.md) for measured timings.
- After moving the bodies, the module rotates each of them around its own axis, then looks for overlapping bodies.
- `physicsPause()` and `physicsResume()` stop and restart the simulation. While paused, or when `dt` is negative or
  not a number, an update leaves the bodies untouched.

## Units

| Quantity | Unit |
|---|---|
| Distance | kilometre |
| Time | second |
| Mass | kilogram, decoded from the scene by `common::mass::toKilograms` |

## Limits

- **Newtonian gravity only.** For relativistic effects, use PhysicsRelativity.
- **Contacts are only detected.** Overlapping bodies are found, but their motion does not change and the contacts are
  not reported to the engine: bodies pass through each other.
- **Some contacts are missed.** Two bodies that overlap across the border of two cells of the octree are not
  detected.
- **Bodies are points for gravity.** Their size only matters for contact detection.
