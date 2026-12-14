# Performance

How fast the module runs today, and which changes made it fast. Every number on this page was measured again on
2026-12-15, on one machine, with the same scenes for every version, from the first complete version of March 2026
to today.

## At a glance

| | March 2026 | Today | |
|---|---:|---:|---|
| One step with 1,000 bodies | 9.02 ms | 0.547 ms | **16 times faster** |
| One step with 10,000 bodies | 885 ms | 10.6 ms | **83 times faster** |
| One step with 100,000 bodies | impossible: out of memory | 196 ms | |
| Largest scene whose step fits in the Core's 12 ms per tick | about 1,200 bodies | about 11,000 bodies | **9 times larger** |

A step moves every body forward by 2 hours of simulated time. The Core gives the module 12 ms out of every 16 ms
tick: a step that fits in that budget keeps the simulation smooth.

![Time to compute one step for each milestone version, with 1,000, 10,000 and 100,000 bodies](images/speed-history.svg)

Each bar is the time of one step; the scale is logarithmic, so each grid line is 10 times the previous one. Under
each time, the gain compared with the previous version that could run that scene.

## The changes that mattered

### 1. First complete version, 2026-03-17

Bodies are entities of the EnTT library. To compute gravity, the module puts one event per pair of bodies in a
queue, then processes the queue on a single thread.

- 1,000 bodies: **9.02 ms** per step. 10,000 bodies: **885 ms**.
- The cost is multiplied by about 4 each time the number of bodies doubles, since every pair is computed.
- The queue holds one entry per pair: about 3 GB of memory with 10,000 bodies. 100,000 bodies would need about
  300 GB, so larger scenes cannot run at all.

### 2. Parallel and vectorized gravity, 2026-03-19: about 30 times faster

Positions and masses are copied into plain arrays. Every CPU core computes the forces of its own share of the bodies,
in loops simple enough for the compiler to process several bodies per instruction (SIMD). The event queue is gone.

- 1,000 bodies: 9.02 ms → **0.315 ms** (29 times faster). 10,000 bodies: 885 ms → **27.9 ms** (32 times faster).
- 100,000 bodies become possible: **2.95 s** per step.

This is the largest single gain in the history of the module.

### 3. No more copies, tuned compiler flags, 2026-03-26: twice as fast, but only for small scenes

Gravity reads the positions where EnTT stores them instead of copying them, and the module is compiled with `-O3`
for processors with AVX2.

- 1,000 bodies: 0.315 ms → **0.155 ms** (2 times faster).
- Beyond 1,024 bodies, this version crashes. It reads each EnTT column as one block of memory, but EnTT stores
  components in pages of 1,024. Every version up to the removal of EnTT in August has this limit.

### 4. EnTT removed, 2026-08-16: 2.4 times faster at every size

The module keeps its own arrays of positions, velocities and masses, and no longer depends on EnTT. The gravity loop
writes its SIMD instructions explicitly (`std::experimental::simd`) instead of relying on the compiler to find them.

- Compared with version 2, the last one that ran every size: 2.4 times faster with 1,000, 10,000 and 100,000
  bodies (**0.131 ms**, **11.3 ms**, **1.22 s**).
- Large scenes work again, and 1,000 bodies run even faster than in version 3.

### 5. Collisions and rotation, 2026-10-05: the price of new features

Every step now also builds an octree to detect overlapping bodies, and turns every body around its own axis.

- 1,000 bodies: 0.131 ms → **0.210 ms** (1.6 times slower). 10,000 and 100,000 bodies: less than 10 % slower.
- The extra work grows with the number of bodies, not with the number of pairs, so it matters only on small scenes,
  where gravity itself is cheap.

### 6. Barnes–Hut gravity, 2026-10-07: 6.7 times faster with 100,000 bodies

Instead of computing every pair, a body feels a distant group of bodies as a single mass. The groups come from the
octree that collision detection already builds.

| Bodies | Every pair (version 5) | Barnes–Hut (version 6) | |
|---:|---:|---:|---|
| 1,000 | 0.210 ms | 0.556 ms | 2.6 times slower |
| 5,000 | 3.44 ms | 5.23 ms | 1.5 times slower |
| 10,000 | 12.3 ms | 11.5 ms | about the same |
| 20,000 | 49.1 ms | 36.2 ms | 1.4 times faster |
| 50,000 | 314 ms | 82.7 ms | 3.8 times faster |
| 100,000 | 1.32 s | 198 ms | **6.7 times faster** |

The cost of Barnes–Hut grows much more slowly with the number of bodies, but each body costs more than in the
exact computation. The two methods cost the same around 10,000 bodies; below that, computing every pair is faster.
The module always uses Barnes–Hut.

### 7. Today, version 1.0.1

Since October, the module gained a second integrator (PEFRL), long updates split into fixed steps, pause, and
integrators shared with PhysicsRelativity through Common. None of these changed how gravity or a Verlet step is
computed: today's timings match those of October.

| Bodies | 1,000 | 2,000 | 5,000 | 10,000 | 20,000 | 50,000 | 100,000 |
|---|---:|---:|---:|---:|---:|---:|---:|
| One Verlet step | 0.547 ms | 1.62 ms | 5.08 ms | 10.6 ms | 30.5 ms | 81.9 ms | 196 ms |

## Every milestone

| Date | Commit | Change | 1,000 | 10,000 | 100,000 | Largest scene in 12 ms |
|---|---|---|---:|---:|---:|---|
| 2026-03-17 | `6be8e42` | First complete version | 9.02 ms | 885 ms | — | about 1,200 |
| 2026-03-19 | `78fe5c0` | Parallel and vectorized gravity | 0.315 ms | 27.9 ms | 2.95 s | about 6,600 |
| 2026-03-26 | `7fd03e1` | No more copies, tuned compiler flags | 0.155 ms | — | — | 1,024 (limit of this version) |
| 2026-08-16 | `b2a4058` | EnTT removed | 0.131 ms | 11.3 ms | 1.22 s | about 10,000 |
| 2026-10-05 | `ba6b026` | Collisions and rotation | 0.21 ms | 12.3 ms | 1.32 s | about 9,900 |
| 2026-10-07 | `83f9883` | Barnes–Hut gravity | 0.556 ms | 11.5 ms | 198 ms | about 10,000 |
| 2026-12-15 | `faa9f8e` | Today (1.0.1) | 0.547 ms | 10.6 ms | 196 ms | about 11,000 |

"—" marks a scene the version cannot run. The largest scene is interpolated between the measured sizes.

## What it means when you use it

How long one update takes today, and how much simulated time one second of computation produces.

| Scene | Length of one update | Verlet | PEFRL | Simulated per second of computation |
|---|---|---:|---:|---|
| `solar_systems.json`, 10 bodies | 1 year | 11.9 ms | 12.0 ms | about 80 years |
| 1,000 bodies | 1 day | 5.97 ms | 6.33 ms | about 160 days |
| 10,000 bodies | 1 day | 122 ms | 142 ms | about 7 to 8 days |
| 100,000 bodies | 1 day | 2.94 s | 3.21 s | about 8 hours |

The two integrators cost about the same per simulated day: PEFRL computes gravity 4 times per step, but takes steps 4
times longer. It is far more accurate for that price:

| Check | What is measured (relative error, lower is better) | Verlet | PEFRL |
|---|---|---:|---:|
| `kepler_eccentric` | position on an elongated orbit, after one year | 2.8e-4 | 3.4e-10 |
| `planetary_reference` | positions of a 12-body system against a high-precision reference | 7.8e-6 | 2.4e-11 |
| `timestep_ui_scales` | position over 10 years, with updates from 1 hour to 10 years | 4.4e-5 | 1.2e-9 |
| `timestep_satellite` | position of the Moon after 20 updates of 1 year, compared with its orbit radius | 22 % | 0.11 % |
| `energy_bounded` | growth of the energy error over 10 orbits (1 means it does not grow) | 1.00 | 0.79 |

## How these numbers are measured

- **Machine**: AMD Ryzen 7 PRO 8840HS, 16 threads, on mains power, idle, governor `powersave` with the
  `balance_performance` energy preference. Every version is built in Release with GCC 16.2.1, the compiler of the
  day of the measurement, not the one of its time.
- **Scenes**: random clusters of bodies generated by `physics-qa` with a fixed seed, identical for every version.
  The engine's `solar_systems.json` for the solar system.
- **Timing**: the median time of one call to `update()`, over 3 fresh engines, after a few warm-up updates that
  are not counted. Milestones use velocity Verlet with updates of 2 hours, which is exactly one step in every
  version.
- **Old versions** are built from their own commit. Those of March 2026 export a C API instead of
  `common::IPhysicsEngine`: a small runner in `tests/legacy` drives them, with the Common version that was current at
  their date. The only change to their build is a CMake option that limits Boost to the libraries they use, without
  which recent CMake versions refuse to configure them.
- **Reading them**: absolute times depend on the machine; ratios between versions measured together are reliable.

The raw results are stored in `tests/results/milestones/` (one file per milestone) and
`tests/results/faa9f8eb8947-verlet` and `-pefrl` (today's version, with its accuracy checks).

## Measuring again

From `tests/`, on an idle machine:

```sh
./physics-qa milestones --chart ../docs/images/speed-history.svg
```

It rebuilds and measures every milestone of `tests/config/milestones.json`, redraws the chart and prints the
milestone table of this page. It takes about a quarter of an hour, builds included.

When a change aims at speed, measure it before and after with `physics-qa run` (see the
[measurement protocol](../tests/PERFORMANCE.md)). When it changes the speed noticeably, add it to
`tests/config/milestones.json` with a title and one sentence about the change, measure every milestone again in the
same session, and update this page.
