# Architecture

## The module in the engine

The Core never links against the module. It loads `liborbital_physics.so` at startup, asks it for an engine through
the `get_engine()` entry point, and from then on only talks to the `common::IPhysicsEngine` interface. The renderer
never talks to the module either: it reads the states the Core publishes.

```mermaid
flowchart LR
    subgraph core["Core · orbital-engine"]
        direction TB
        loader["Module loader"]
        thread["Physics thread"]
        buffer["Triple buffer of world states"]
    end

    subgraph common["Common"]
        api["IPhysicsEngine"]
    end

    subgraph plugin["Plugin · liborbital_physics.so"]
        direction TB
        factory["get_engine()"]
        engine["NewtonianPhysics"]
    end

    renderer["Renderer"]

    loader -- "loads the library" --> factory
    factory -- "creates" --> engine
    engine -. "implements" .-> api
    thread -- "init · update · publish" --> api
    thread -- "published state" --> buffer
    buffer -- "latest state" --> renderer

    style core fill:#eef4ff,stroke:#3b6fd8
    style common fill:#f3ecfb,stroke:#8250c8
    style plugin fill:#eafaf3,stroke:#1a9a7c
```

## Classes and interfaces

`NewtonianPhysics` is the only class the Core sees. It owns every collaborator and only orchestrates them. The two
extension points are interfaces from `Common/integration`, specialised for this module in
`src/integration/Bodies.hpp`: an **integrator** decides how time advances, an **acceleration field** decides where
accelerations come from.

```mermaid
classDiagram
    direction LR

    class IPhysicsEngine {
        <<interface>>
        init(world)
        update(dt)
        stepDuration()
        syncIn(world)
        publish() WorldState
    }
    class IIntegrator {
        <<interface>>
        step(bodies, field, duration)
        forceEvaluationsPerStep()
    }
    class IAccelerationField {
        <<interface>>
        compute(state)
    }

    class NewtonianPhysics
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
    class NewtonianState

    IPhysicsEngine <|.. NewtonianPhysics
    NewtonianPhysics *-- IntegratorCatalog
    NewtonianPhysics *-- GravityField
    NewtonianPhysics *-- Collider
    NewtonianPhysics *-- NewtonianState
    IntegratorCatalog o-- IIntegrator
    IIntegrator <|.. Verlet
    IIntegrator <|.. Pefrl
    IAccelerationField <|.. GravityField
    GravityField *-- Octree
    Collider ..> Octree : reuses
```

The three interfaces come from Common. `TimeStep`, also from Common, cuts each update into steps.

## One update, step by step

```mermaid
sequenceDiagram
    autonumber
    participant Core
    participant Engine as NewtonianPhysics
    participant Catalog as IntegratorCatalog
    participant Integrator as Verlet or Pefrl
    participant Field as GravityField
    participant Collider

    Core->>Engine: update(dt)
    Engine->>Catalog: find(scene integrator)
    Catalog-->>Engine: integrator
    Engine->>Engine: cut dt into steps
    Engine->>Engine: load the bodies into NewtonianState
    loop every step
        Engine->>Integrator: step(bodies, field, duration)
        Integrator->>Field: compute(state)
        Field-->>Integrator: accelerations
    end
    Engine->>Engine: rotate the bodies
    Engine->>Collider: checkCollisions(state, octree)
    Engine->>Engine: save positions in its copy of the world
    Core->>Engine: publish()
    Engine-->>Core: WorldState
```

The update stops before step 5 when the module is paused, when `dt` is negative or not a number, or when the
scene asks for an unknown integrator.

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
