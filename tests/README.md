# Physics QA

Black-box test, accuracy and benchmark tooling for the physics module. It never
links the module: a small C++ runner `dlopen()`s the built `liborbital_physics.so`
and drives it through `common::IPhysicsEngine` exactly like Core does
(`syncIn`, `update(dt)`, `publish` each frame). Any commit since the interface
stabilised (b2a4058 onward) and any other module implementing the interface can
therefore be measured and compared.

Nothing here is wired into the module's own CMake project: this directory has its
own `CMakeLists.txt`, its own dependency lock (`nlohmann_json`) and needs only
CMake, a C++23 compiler and Python 3 (standard library only).

## Quick start

```sh
cd Physics/tests
./physics-qa run                       # working tree: build, checks, benchmarks, store results
./physics-qa run --ref 6fbfca1         # any git ref, built in a detached worktree under .work/
./physics-qa run --ref main --build-type Debug
./physics-qa test --only kepler_circular convergence_order
./physics-qa bench --bodies 1000 10000
./physics-qa list                      # stored result sets
./physics-qa report --out report.html  # every stored result, chronological
./physics-qa compare 6fbfca1 a54a3ef   # exactly two result sets, exit 2 on a benchmark regression
./physics-qa milestones --chart ../docs/images/speed-history.svg   # speed history since March 2026
./physics-qa clean                     # remove worktrees and builds under .work/
```

```sh
./physics-qa unit                      # white-box unit tests (tests/unit), stored in unit.json
./physics-qa unit --ref main --filter 'Collider.*'   # filtered runs are not stored
./physics-qa overlaps ../../scenes/benchmark_1000.json   # which pairs are in contact at t=0?
```

`run` and `test` also build and run the unit tests (skip them with `--no-unit`);
they exit non-zero when a required check or a unit test fails. `--lib path/to/liborbital_physics.so`
tests an already built library; `--local-common ../../Common` builds against the
Common checkout instead of the tag pinned in `package-lock.cmake`.

The HTML report is a single self-contained file with a navigation bar and six
pages: Overview (how to read it, at-a-glance verdict, versions), Speed, Checks,
Unit tests, Error charts and Method & glossary. It is written for non-specialists: one
plain-language question per check, every error given as a percentage plus its
scientific value and, where possible, a distance, a bar showing how much of the
allowed error was used, and charts with a reading guide, a shaded "too much error"
zone, the worst point of the newest version called out, and a verdict line.

Results land in `results/<commit>/<BuildType>/{meta,correctness,benchmark,unit}.json`
and are meant to be committed, so `report` can chart the whole history. The label
gets a `-dirty` suffix when the working tree has uncommitted changes.

## What is checked

All tolerances live in `config/thresholds.json` (override any subset with
`--thresholds my.json`). Errors are relative: positions are divided by the scene
scale (semi-major axis, or RMS distance to the barycenter), velocities by the RMS
speed, conserved quantities by their initial magnitude or by the sum of the
per-body magnitudes when the total can be zero.

| Check | Category | Ground truth | What a failure means |
|---|---|---|---|
| `kepler_circular`, `kepler_eccentric` | correctness | analytic Kepler orbit (barycentric two-body) | wrong gravity law, wrong G/units, wrong mass decoding |
| `planetary_reference` | correctness | built-in RK4 long double integrator, 16 substeps/frame | wrong N-body force accumulation |
| `conservation` | correctness | energy, momentum, angular momentum, barycenter of a 200-body cluster | non-symmetric forces, self-interaction, lost bodies |
| `energy_bounded` | integrator | energy error over 10 orbits must not grow | integrator lost its symplectic character |
| `reversibility` | integrator | forward N frames, negate velocities, back N frames | integrator not time-reversible (e.g. forces evaluated at the wrong time) |
| `convergence_order` | integrator | error vs dt against the analytic orbit, expected slope 2 | integrator order regressed (e.g. Euler instead of Verlet) |
| `determinism` | robustness | two processes, bitwise equality | non-deterministic reduction order |
| `permutation_invariance`, `translation_invariance` | robustness | same scene reordered / shifted | order- or origin-dependent code paths |
| `padding_sizes` | robustness | body counts around SIMD block boundaries vs reference | tail/padding handling bugs |
| `single_body_inertia`, `empty_world`, `coincident_bodies`, `large_scene_smoke` | robustness | straight line, no crash, no NaN | edge-case handling |
| `massless_body_moves` | robustness (not required) | analytic circular orbit of a massless probe | massless bodies are currently skipped by the integrator |
| `timestep_ui_scales` | timestep | analytic Kepler orbit over 10 years, one run per dt from 1 h to 1 decade | long updates are not split into stable sub-steps (a 1-year dt ejects the planet) |
| `timestep_split_invariance` | timestep | 240 updates of 7200 s vs fewer updates of 2× … 240× 7200 s, bitwise | sub-stepping differs from consecutive updates (state lost between sub-steps, wrong sub-step size) |
| `timestep_changes_mid_run` | timestep | analytic Kepler orbit, dt changed between updates on one engine (`--dt-schedule`) | state cached across updates assumes a constant dt |
| `timestep_satellite` | timestep (not required) | Sun-Earth-Moon, 20 updates of one year vs the RK4 reference (600 s substeps) | the moon's phase drifts; WARN today (≈ 1% of the lunar orbit per year with 7200 s Verlet sub-steps) |
| `timestep_zero_dt`, `timestep_invalid_dt` | timestep | dt = 0 and negative / NaN / ±inf dt leave the state untouched and finite | invalid time steps corrupt the scene |

The time step is chosen by the user (via the UI and Core) and handed to `update(dt)`. The module splits
every update into the smallest number of equal sub-steps of at most 7200 s per force evaluation of the
integrator (7200 s for Verlet, 28800 s for PEFRL, `TimeStep` from `Common/integration`, `src/integration/TimeStep` before), so the accuracy does not
depend on the chosen scale; `convergence_order` therefore measures the order with dt levels at or below
7200 s, and `config/integrators/pefrl.json` runs `timestep_split_invariance` on 28800 s updates. dt = 0 is a no-op, negative and non-finite dt are rejected (state unchanged).

The integrator is chosen through `SpecificDataPhysics::integrator` (`common::IntegratorType`, Verlet by
default; Core fills it from the registry context). `--thresholds config/integrators/pefrl.json` runs every
check with PEFRL (fourth order): it sets `"integrator": "pefrl"`, which the runner forwards as
`--integrator pefrl`, and measures `convergence_order` on an e = 0.9 orbit, because on the default orbit
PEFRL reaches double round-off below 3600 s. Every other limit is the one calibrated on Verlet.

The reference integrator is `runner/Reference.hpp`: classical RK4 in 80-bit long
double on the unsoftened Newtonian problem. With 16 substeps per 7200 s frame its
error is orders of magnitude below the module's double precision Verlet error.

## Collisions: unit tests and scene diagnostics

`common::IPhysicsEngine` does not expose the collision pairs, so the black-box
runner cannot check them. `tests/unit/` is a separate GoogleTest project that
compiles the module's `Octree.cpp`, `collider.cpp` and `Gravity.cpp` directly and compares
`Collider::checkCollisions()` with an O(n²) brute force applying the same rule
(center distance ≤ r₁ + r₂); it also checks the gravitational softening length
(epsilon), which the interface does not expose either, and, when the checkout has
`src/integration/TimeStep.cpp` or takes `TimeStep` from Common (`src/integration/Bodies.hpp` present), how an update is cut into sub-steps. `layouts/legacy` and `layouts/common` give both checkouts the same names for `TimeStep` and the gravitational constant. `./physics-qa unit` configures it under
`.work/<label>/unit-<BuildType>/`, builds it and runs it; it exits non-zero when a
test fails. The outcome of every test is stored in `results/<label>/<BuildType>/unit.json`
(unless `--filter` or `--no-save` is given) and shown on the report's Unit tests page. GTest comes from the system when installed, otherwise CPM fetches it
(`unit/package-lock.cmake`); Common and Boost come from the module's own lock.

| Test group | What it verifies |
|---|---|
| `Collider.Two*`, `Chain*`, `Asymmetric*`, `Coincident*` | the contact rule on 2-3 bodies: overlap, exact touch, separation, r₁ + r₂ (regression for the radius read from `posZ`) |
| `Collider.*AcrossOctreeLeafBoundary*`, `*AcrossEverySplitPlane*`, `LargeBody*` | pairs whose bodies fall in different octree leaves are still reported |
| `Collider.*MatchesBruteForce*` | dense random clusters (hundreds of contacts), mixed radii, two distant clusters: exact pair set equality with the brute force |
| `Collider.SparseBenchmarkLike*` | a scene with the statistics of `scenes/benchmark_*.json` has **no** contact: zero collisions is correct there |
| `Collider.Padding*`, `Deterministic`, `*Order*`, `*Translation*`, `Reusing*` | no phantom pairs from SIMD padding slots, deterministic, order- and origin-independent, no state leaking between frames |
| `Octree.*` | permutation validity, leaves contain their bodies and partition them, leaf capacity, depth limit, rebuild |
| `Epsilon.*` | softening length chosen by `NewtonianState::syncIn()`: a non-zero epsilon is kept, 0 derives `SOFTENING_RADIUS_RATIO` × smallest non-zero radius (order-independent, padding ignored, recomputed every sync), point masses fall back to `DEFAULT_EPSILON` |
| `TimeStep.*` | how `TimeStep::split()` cuts an update: one identical step up to 7200 s, the minimal number of equal sub-steps above (1 day → 12, 1 year → 4383), sub-steps never exceed the maximum and cover the frame exactly, dt = 0 needs none, negative / NaN / ±inf / overflowing durations and invalid maxima are rejected |
| `Integrator.*` | Verlet and PEFRL driven by a fake spring field (exact solution known): measured order 2 and 4, PEFRL more accurate than Verlet at equal cost, 1 force evaluation per Verlet step (plus one refresh when the cache is stale) and 4 per PEFRL step, the cache refreshed when switching from PEFRL to Verlet, time reversibility |
| `IntegratorCatalog.*` | each `common::IntegratorType` maps to the integrator of the right order, Verlet is the default, an unknown value is rejected |
| `Softening.*` | `Gravity::apply()` follows the Plummer kernel with that epsilon; the derived value keeps the force within 1e-6 of Newton at contact distance and 1e-10 at orbital distances, and coincident bodies, self-interaction and padding never produce NaN |

`./physics-qa overlaps SCENE...` applies the same contact rule to a scene file and
prints the number of pairs in contact at t = 0, the closest pair of centers and the
largest possible contact distance (2 × max radius). Use it before concluding that
the module misses collisions: the engine's `benchmark_1000.json` has its closest
centers 1.25e7 km apart for radii below 1e5 km, so no collision can ever be
reported on it. `--expect-some` exits 1 when no scene has any contact.

## Benchmarks

`config/benchmark.json` sets the body counts (1000, 10000, 50000, 100000 by
default: smaller scenes take a few microseconds per update, below the timing noise), the number of warm-up and timed frames, repeats and the regression
threshold. Every repeat uses a fresh engine. The runner times `update()` alone and
the whole frame contract separately; the report uses the median of `update()`.
Deltas below `min_ms_for_verdict` are shown but never judged.

For stable numbers, run on an idle machine with the `performance` CPU governor;
the report shows a warning otherwise. The benchmark runs with all hardware
threads, as the module's TBB parallel loops expect.

[PERFORMANCE.md](PERFORMANCE.md) explains how to compare integrators, time steps and scene sizes, and how
`physics-qa milestones` measures the speed history again, March 2026 versions included.

## Layout

```
tests/
  physics-qa            entry point (python3 -m qa)
  CMakeLists.txt        standalone runner project (PHYSICS_SOURCE_DIR selects the Common version)
  runner/               C++: Plugin.hpp (dlopen), Scene.hpp, Schedule.hpp (dt per update), Integrator.hpp, Invariants.hpp,
                        Reference.hpp, main.cpp
  legacy/               C++ runner for the C API of the March 2026 versions (physicsInit, physicsUpdate), used by
                        `milestones`
  unit/                 C++ GoogleTest project compiling the module's Octree + Collider + Gravity (white-box)
  qa/                   Python: build.py, checks.py, timestep.py (time step checks), suite.py (check registry and
                        runner loop), bench.py, scenes.py, kepler.py, report.py, svg.py, cli.py,
                        unit.py (tests/unit driver), overlaps.py (scene contact diagnostics),
                        milestones.py, milestone_build.py, milestone_report.py (speed history, table and chart)
  config/               thresholds.json, benchmark.json, integrators/pefrl.json, milestones.json
  results/              committed JSON results per commit and build type; milestones/ holds the speed history
  .work/                worktrees, builds, generated scenes, raw runner output (ignored)
```

## Runner on its own

```sh
cmake -S . -B .work/runner -DPHYSICS_SOURCE_DIR=.. && cmake --build .work/runner
.work/runner/physics_qa_runner simulate --lib ../build/liborbital_physics.so \
    --scene ../../scenes/simulation_1.json --dt 7200 --frames 4383 --sample-every 100 --snapshots --out sim.json
.work/runner/physics_qa_runner simulate --lib ../build/liborbital_physics.so \
    --scene ../../scenes/simulation_1.json --dt-schedule 7200:120,86400:30,31557600:1 --sample-every 1 --snapshots --out sched.json
.work/runner/physics_qa_runner bench --lib ../build/liborbital_physics.so --scene ../../scenes/solar_systems.json \
    --dt 31557600 --frames 3 --warmup 1 --integrator pefrl --out year.json
.work/runner/physics_qa_runner reference --scene ../../scenes/simulation_1.json --dt 7200 --frames 4383 --out ref.json
.work/runner/physics_qa_runner bench --lib ../build/liborbital_physics.so --scene ../../scenes/benchmark_1000.json \
    --dt 7200 --frames 30 --warmup 3 --repeats 3 --out bench.json
```

Note: the runner never `dlclose()`s the library. The module leaves TBB worker
threads alive after the engine is destroyed, and unmapping the code they run
crashes the process.
