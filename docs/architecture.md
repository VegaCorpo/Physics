# Architecture

## Overview

`NewtonianPhysics` implements `common::IPhysicsEngine` and only orchestrates its collaborators:

| Collaborator | Role |
|---|---|
| `IntegratorCatalog` | Finds the integrator the scene asks for (`Verlet` or `Pefrl`) |
| `GravityField` | Builds the octree and computes gravity |
| `Collider` | Finds overlapping bodies with the octree of the last gravity computation |
| `common::integration::TimeStep` | Cuts each update into equal steps |

The two extension points are the generic interfaces of `Common/integration`, specialised for this module in
`src/integration/Bodies.hpp`:

- `IIntegrator`: how time advances, implemented by `Verlet` and `Pefrl`;
- `IAccelerationField`: where accelerations come from, implemented by `GravityField`.

The time step, the gravitational constant, the mass decoding and `Vector3` also come from Common.

## Module lifecycle

The Core loads the library and drives the module from its own physics thread. The module works on a private copy of
the world, so it runs alongside the other modules without locks.

```mermaid
flowchart TD
    Start(["Core loads the plugin"]) --> Create["Create the engine<br>get_engine()"]
    Create --> Init[/"Receive the initial world<br>init(world)"/]
    Init --> Copy["Store a private copy of the world"]
    Copy --> Running{"Simulation running?"}
    Running -->|Yes| Update[["Update one frame<br>update(dt)"]]
    Update --> Publish[/"Return the new world state<br>publish()"/]
    Publish --> Running
    Running -->|No| Shutdown["Shut down<br>shutdown()"]
    Shutdown --> End(["End of simulation"])

    classDef startNode fill:#d4edda,stroke:#2e8b57,stroke-width:2px,color:#000
    classDef endNode fill:#f8d7da,stroke:#c0392b,stroke-width:2px,color:#000
    classDef process fill:#dbe9ff,stroke:#3b6fd8,stroke-width:1.5px,color:#000
    classDef io fill:#e8dcf5,stroke:#8250c8,stroke-width:1.5px,color:#000
    classDef decision fill:#fff2b3,stroke:#d9a400,stroke-width:1.5px,color:#000
    classDef sub fill:#d5f5ee,stroke:#1a9a7c,stroke-width:1.5px,color:#000
    class Start startNode
    class End endNode
    class Create,Copy,Shutdown process
    class Init,Publish io
    class Running decision
    class Update sub
```

When bodies are added to or removed from the scene, the Core reads the latest state with `publish()`, applies the
change, and sends the new world with `syncIn(world)`.

## Frame update

```mermaid
flowchart TD
    Start(["update(dt)"]) --> Find["Look up the scene's integrator"]
    Find --> Split["Cut dt into equal steps"]
    Split --> Ready{"Running, dt valid<br>and integrator found?"}
    Ready -->|No| End(["Return"])
    Ready -->|Yes| Load["Copy the bodies into the SIMD-friendly state"]
    Load --> Loop{{"For each step"}}
    Loop -->|next| Step[["Integrate one step<br>Verlet or PEFRL"]]
    Step --> Loop
    Loop -->|done| Rotate["Rotate the bodies around their axis"]
    Rotate --> Contacts["Find overlapping bodies<br>in each octree leaf"]
    Contacts --> Save["Copy positions back"]
    Save --> End

    classDef startNode fill:#d4edda,stroke:#2e8b57,stroke-width:2px,color:#000
    classDef endNode fill:#f8d7da,stroke:#c0392b,stroke-width:2px,color:#000
    classDef process fill:#dbe9ff,stroke:#3b6fd8,stroke-width:1.5px,color:#000
    classDef decision fill:#fff2b3,stroke:#d9a400,stroke-width:1.5px,color:#000
    classDef loop fill:#ffe3c7,stroke:#e07b00,stroke-width:1.5px,color:#000
    classDef sub fill:#d5f5ee,stroke:#1a9a7c,stroke-width:1.5px,color:#000
    class Start startNode
    class End endNode
    class Find,Split,Load,Rotate,Contacts,Save process
    class Ready decision
    class Loop loop
    class Step sub
```

## Gravity with Barnes–Hut

The octree is rebuilt at every gravity computation and reused by the contact detection.

```mermaid
flowchart TD
    Start(["Barnes–Hut gravity"]) --> Mass["Compute the mass and center<br>of mass of every node"]
    Mass --> Bodies{{"For each body, in parallel"}}
    Bodies -->|done| End(["Return"])
    Bodies -->|next| Reset["Set acceleration to zero, push the root"]
    Reset --> Empty{"Stack empty?"}
    Empty -->|Yes| Store["Store the acceleration of the body"]
    Store --> Bodies
    Empty -->|No| Pop["Pop a node"]
    Pop --> Leaf{"Leaf?"}
    Leaf -->|Yes| Direct["Add every other body of the leaf"]
    Direct --> Join((" "))
    Leaf -->|No| Far{"Body outside the node,<br>node small and far enough?"}
    Far -->|Yes| Approx["Add the node's center of mass"]
    Approx --> Join
    Far -->|No| Push["Push the non-empty children"]
    Push --> Join
    Join --> Empty

    classDef startNode fill:#d4edda,stroke:#2e8b57,stroke-width:2px,color:#000
    classDef endNode fill:#f8d7da,stroke:#c0392b,stroke-width:2px,color:#000
    classDef process fill:#dbe9ff,stroke:#3b6fd8,stroke-width:1.5px,color:#000
    classDef decision fill:#fff2b3,stroke:#d9a400,stroke-width:1.5px,color:#000
    classDef loop fill:#ffe3c7,stroke:#e07b00,stroke-width:1.5px,color:#000
    classDef connector fill:#e0e0e0,stroke:#666666,stroke-width:1.5px,color:#000
    class Start startNode
    class End endNode
    class Mass,Reset,Store,Pop,Direct,Approx,Push process
    class Empty,Leaf,Far decision
    class Bodies loop
    class Join connector
```

## Data layout

Common's types are used at the module boundary only. Inside, `NewtonianState` stores positions, masses, radii and
accelerations as one aligned array per axis, padded with zero-mass bodies to a whole number of SIMD blocks. The
force code can then process several bodies per instruction without a special case for the last ones.

## Source layout

| Path | Responsibility |
|---|---|
| `PhysicsAPI.cpp` | Plugin entry points: creates the engine, reports the module name and version |
| `NewtonianPhysics` | Lifecycle, time steps and orchestration of one frame |
| `components/NewtonianState` | The SIMD-friendly copy of the bodies, and the copy to and from the Core's data |
| `forces/GravityField` | The acceleration field: builds the octree, then computes gravity |
| `forces/Gravity` | Barnes–Hut and exact gravity kernels |
| `spatial/Octree` | The octree shared by gravity and contact detection |
| `integration/Bodies` | Module aliases of the Common interfaces |
| `integration/IntegratorCatalog` | The available integrators, looked up by `common::IntegratorType` |
| `integration/Verlet`, `integration/Pefrl` | The two integrators |
| `integration/Motion` | The kick and drift moves shared by the integrators |
| `collisions/Collider` | Overlap detection between bodies of the same octree leaf |
