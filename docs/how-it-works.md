# How it works

## Gravity

Every body pulls every other body, with a strength that grows with its mass and falls with the square of the
distance. Adding up every pull exactly costs one computation per pair of bodies, which becomes too slow for large
scenes.

The module therefore uses the [Barnes–Hut algorithm](https://en.wikipedia.org/wiki/Barnes%E2%80%93Hut_simulation):

1. Space is cut into a tree of nested cubes (an *octree*), until each small cube holds only a few bodies.
2. Each cube remembers the total mass and the center of mass of the bodies it contains.
3. To compute the pull on a body, a cube that is small and far away is treated as a single body at its center of
   mass. Only nearby cubes are opened and looked at in detail.

The result is very close to the exact sum, for a cost that grows much more slowly with the number of bodies. Each
body walks the tree on its own, so all bodies are processed in parallel.

An exact mode, which adds up every pair of bodies with vectorized code, is also available in the code for testing
and comparison.

When two bodies get very close, the distance between them is slightly softened so that forces stay finite. The
softening length comes from the scene (`epsilon`). When the scene leaves it at zero, the module derives it from the
size of the smallest body.

## Moving the bodies

An integrator turns accelerations into motion. Both integrators of the module alternate two simple moves:

- a **kick** changes the velocities using the current gravity;
- a **drift** moves the positions using the current velocities.

| Integrator | How it works | When to use it |
|---|---|---|
| **Velocity Verlet** | Half a kick, a drift, then half a kick. One gravity computation per step. | The simplest option; each step is as cheap as possible |
| **PEFRL** (Omelyan, Mryglod & Folk, 2002) | A longer sequence of drifts and kicks with carefully chosen lengths. Several gravity computations per step. | Recommended: much more accurate for the same cost per simulated second |

Both are *symplectic*: their energy error stays bounded instead of slowly growing, so orbits remain stable even
after thousands of revolutions. The scene chooses the integrator; PEFRL is the default.

## Time steps

The Core calls `update(dt)` with the simulated time to advance, which can be anything from an hour to years. The
module cuts `dt` into equal steps, short enough to keep orbits accurate.

The maximum step length comes from `common::integration::TimeStep`. It grows with the number of gravity
computations per step of the integrator: PEFRL takes longer steps than Verlet, so both cost the same per simulated
second. The module announces this length to the Core through `stepDuration()`, and the Core always asks for whole
steps.

A paused module, or a `dt` that is negative or not a number, leaves the bodies untouched.

## Rotation and contacts

After moving the bodies, the module turns each of them around its own axis according to its angular velocity.

It then looks for bodies that overlap, reusing the octree built for gravity so that only bodies in the same small
cube are compared.

## Units

| Quantity | Unit |
|---|---|
| Distance | kilometre |
| Time | second |
| Mass | kilogram, decoded from the scene by `common::mass::toKilograms` |

## Limits of the model

- **Newtonian gravity only.** Relativistic effects, such as the slow turning of Mercury's orbit, are not modelled.
  Use PhysicsRelativity for them.
- **Contacts are only detected.** Overlapping bodies are found, but their motion does not change and the contacts are
  not reported to the engine: bodies pass through each other.
- **Contacts across cubes are missed.** Only bodies in the same small cube of the octree are compared, so two bodies
  that overlap across the border of two cubes are not detected.
- **Point masses.** Bodies attract each other as points; their shape and size only matter for contact detection.
