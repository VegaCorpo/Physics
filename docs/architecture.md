# Architecture

## Reading the diagrams

The flowcharts use the standard flowchart symbols (ISO 5807). They read from top to bottom, have a single start and a
single end, and every decision is a yes/no question with one labelled exit per answer.

| Symbol | Meaning |
|---|---|
| Rounded box | Start or end |
| Rectangle | An action |
| Rectangle with double sides | An action detailed in its own flowchart |
| Diamond | A yes/no question |
| Parallelogram | Data exchanged with the Core |
| Small black dot | Junction: paths joining before going back up a loop |

The class diagram follows UML: a dotted arrow with a hollow head means *implements*, a line starting with a filled
diamond means *owns*, and a dotted arrow means *uses*.

## The module in the engine

The Core never links against the module. It loads `liborbital_physics.so` at startup, asks it for an engine through
the `get_engine()` entry point, and from then on only talks to the `common::IPhysicsEngine` interface.

The flowchart shows what the Core's physics thread does with the module, from start to stop:

```mermaid
flowchart TD
    start(["Core starts"])
    load["Load the plugin<br/>get_engine() creates NewtonianPhysics"]
    init[/"init(world)<br/>bodies of the scene"/]
    running{"Simulation<br/>still running?"}
    tick["Wait for the next physics tick"]
    edited{"Bodies added<br/>or removed?"}
    resync[/"syncIn(world)<br/>edited bodies"/]
    due{"Physics step<br/>due this tick?"}
    update[["update(dt)"]]
    publish[/"publish()<br/>WorldState for the renderer"/]
    next@{ shape: f-circ }
    shutdown["shutdown()"]
    stop(["Core stops"])

    start --> load --> init --> running
    running -- Yes --> tick --> edited
    edited -- Yes --> resync --> due
    edited -- No --> due
    due -- Yes --> update --> publish --> next
    due -- No --> next
    next --> running
    running -- No --> shutdown --> stop
```

The Core stores each published `WorldState` in a triple buffer. The renderer reads the latest one from its own
thread: it never talks to the module.

## Classes and interfaces

`NewtonianPhysics` is the only class the Core sees. It owns every collaborator and only orchestrates them. The two
extension points are interfaces from `Common/integration`, specialised for this module in
`src/integration/Bodies.hpp`: an **integrator** decides how time advances, an **acceleration field** decides where
accelerations come from.

```mermaid
classDiagram
    direction TB

    class IPhysicsEngine {
        <<interface>>
        init(world)
        update(dt)
        syncIn(world)
        publish() WorldState
    }
    class IIntegrator {
        <<interface>>
        step(bodies, field, duration)
    }
    class IAccelerationField {
        <<interface>>
        compute(state)
    }
    class NewtonianPhysics
    class NewtonianState
    class IntegratorCatalog {
        find(integratorType)
    }
    class Verlet
    class Pefrl
    class GravityField
    class Octree
    class Collider {
        checkCollisions(state, octree)
    }

    IPhysicsEngine <|.. NewtonianPhysics : implements
    NewtonianPhysics *-- NewtonianState : owns
    NewtonianPhysics *-- IntegratorCatalog : owns
    NewtonianPhysics *-- GravityField : owns
    NewtonianPhysics *-- Collider : owns
    IntegratorCatalog *-- IIntegrator : owns one per type
    IIntegrator <|.. Verlet : implements
    IIntegrator <|.. Pefrl : implements
    IIntegrator ..> IAccelerationField : uses
    IAccelerationField <|.. GravityField : implements
    GravityField *-- Octree : owns
    Collider ..> Octree : reuses
```

The three interfaces come from Common. `TimeStep`, also from Common, cuts each update into steps.

## One update, step by step

`update(dt)` advances the simulation by `dt` seconds of simulated time, with the integrator the scene asks for.
`TimeStep` cuts this duration into equal steps, short enough for that integrator to stay accurate.

```mermaid
flowchart TD
    start(["update(dt)"])
    find["Look up the scene's integrator<br/>(IntegratorCatalog)"]
    known{"Integrator<br/>known?"}
    split["Cut dt into equal steps<br/>(TimeStep)"]
    valid{"Module running<br/>and dt valid?"}
    load["Load the bodies<br/>into NewtonianState"]
    left{"Step left?"}
    step[["Advance one step<br/>(Verlet or Pefrl)"]]
    rotate["Rotate the bodies"]
    collide["Detect overlapping bodies<br/>(Collider)"]
    save["Write the bodies back"]
    stop(["End"])

    start --> find --> known
    known -- No --> stop
    known -- Yes --> split --> valid
    valid -- No --> stop
    valid -- Yes --> load --> left
    left -- Yes --> step --> left
    left -- No --> rotate --> collide --> save --> stop
```

`dt` is valid when it is a finite, strictly positive number that needs at most ten million steps. The module is not
running between `physicsPause()` and `physicsResume()`.

### One Verlet step

Each time an integrator needs accelerations, it calls `GravityField::compute`, which rebuilds the octree and then
computes gravity with Barnes-Hut. Verlet does it once per step; PEFRL follows the same idea with four kicks and five
drifts, so it computes accelerations four times per step. The collider then reuses the last octree.

```mermaid
flowchart TD
    start(["Verlet::step"])
    stale{"Accelerations<br/>out of date?"}
    refresh["Compute accelerations<br/>(GravityField)"]
    firstKick["Half kick:<br/>update the velocities"]
    drift["Drift:<br/>move the bodies"]
    compute["Compute accelerations<br/>(GravityField)"]
    secondKick["Half kick:<br/>update the velocities"]
    stop(["Return"])

    start --> stale
    stale -- Yes --> refresh --> firstKick
    stale -- No --> firstKick
    firstKick --> drift --> compute --> secondKick --> stop
```

Accelerations are out of date on the first step, after bodies were added or removed, and after a PEFRL step, which
does not leave them matching the final positions.

## Data exchanged with the Core

The module works on its own copy of the world, so it runs on the Core's physics thread without locking anything
shared with other modules.

| When | Type | What the module uses |
|---|---|---|
| `init(world)`, `syncIn(world)` | `common::SpecificDataPhysics` | Entity ids, masses, positions, velocities, radii, orientations, angular velocities, `epsilon`, `integrator` |
| `publish()` | `common::WorldState` | Entity ids, positions, velocities, accelerations, orientations |

The Core calls `syncIn(world)` only when bodies are added or removed, after reading the latest state with
`publish()`.

Inside, `NewtonianState` keeps positions, masses, radii and accelerations as one aligned array per axis, padded to a
whole number of SIMD blocks, so that the hot loops can be vectorized.

## Source layout

| Path | Responsibility |
|---|---|
| `PhysicsAPI.cpp` | Plugin entry points: creates the engine, reports the module name and version |
| `NewtonianPhysics` | Lifecycle, time steps and orchestration of one update |
| `components/NewtonianState` | The SIMD-friendly copy of the bodies, and the copy to and from the Core's data |
| `forces/GravityField` | The acceleration field: builds the octree, then computes gravity |
| `forces/Gravity` | Gravity kernels |
| `spatial/Octree` | The octree shared by gravity and contact detection |
| `integration/Bodies` | Module aliases of the Common interfaces |
| `integration/IntegratorCatalog` | The available integrators, looked up by `common::IntegratorType` |
| `integration/Verlet`, `integration/Pefrl` | The two integrators |
| `integration/Motion` | Velocity and position updates shared by the integrators |
| `collisions/Collider` | Detection of overlapping bodies |
