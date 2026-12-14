# Performance comparisons

How to measure, compare and track the cost of the physics module: integrators, time step, scene size and,
over time, every commit. It relies only on the QA tooling described in [README.md](README.md)
(`physics-qa` and the `physics_qa_runner` executable).

A speed number alone does not choose an integrator. PEFRL evaluates the forces four times per step and
Verlet once; the module compensates by giving PEFRL steps four times longer (28800 s against 7200 s), so
both cost about the same per simulated second while PEFRL stays orders of magnitude more accurate. Every
comparison here therefore pairs a **cost** measurement with an **accuracy** measurement taken on the
same build.

## What is compared

| Axis | Values | How it is selected |
|---|---|---|
| Integrator | `verlet` (order 2, 1 force evaluation, 7200 s steps), `pefrl` (order 4, 4 evaluations, 28800 s steps) | `--thresholds config/integrators/<name>.json`, or `--integrator <name>` on the runner |
| Update length `dt` | 7200 s, 86400 s, 31557600 s (1 year) | `"dt"` in a `--benchmark` override, or `--dt` on the runner |
| Body count | 1000, 10000, 50000, 100000 synthetic clusters; `scenes/*.json` | `"body_counts"` / `--bodies`, or `--scene` on the runner |
| Version | any commit or the working tree | `--ref`, `--label` |
| Build type | `Release` (reference), `Debug` | `--build-type` |

The integrator must always be given explicitly: `common::DEFAULT_INTEGRATOR` is `PEFRL` in Common, so a
run without `--thresholds config/integrators/...` measures PEFRL.

## How Core drives the module

Core advances the simulation with a fixed step, following
[Fix Your Timestep](https://gafferongames.com/post/fix_your_timestep/):

1. every 16 ms tick, the elapsed real time multiplied by the time scale is added to a time debt;
2. Core asks the module for `stepDuration()` and calls `update(k × stepDuration())`, where `k` is the
   number of whole steps owed, capped by what fits in a 12 ms budget (cost of the previous tick);
3. debt beyond the budget is dropped instead of piling up, so the simulation slows down instead of
   stuttering when the machine cannot keep up;
4. the renderer interpolates between the last two published states, so the motion stays smooth even
   when the module publishes less often than the screen refreshes.

## Metrics

| Metric | Meaning | Source |
|---|---|---|
| `update_ms` (median) | wall time of one `update(dt)` | `bench` |
| Cost per step | `update_ms` / number of steps in the update | `bench` |
| Real-time speed | fastest time scale Core can sustain: steps fitting in the 12 ms budget × step duration / 16 ms | derived from the cost per step |
| Position error | relative error against an analytic orbit or the RK4 reference | `test` checks |
| Energy growth | energy error after 10 orbits / after the first one; ≈ 1 means bounded | `energy_bounded` |

When the requested time scale exceeds the real-time speed, Core runs at the real-time speed instead.

## Protocol

1. Build in `Release`, on an idle machine, with the `performance` CPU governor
   (`sudo cpupower frequency-set -g performance`); the report warns when the governor is different.
2. Only compare results measured on the same machine: `meta.json` stores the CPU, governor and compiler.
3. Run each integrator under its own label, `<commit>-<integrator>`, so the two result sets do not
   overwrite each other in `results/<label>/<BuildType>/`.
4. Commit the result sets with the change they measure, so `report` can chart the history.

## Commands

All commands run from `Physics/tests`.

### Accuracy and speed versus body count, per integrator

```sh
COMMIT=$(git rev-parse --short=12 HEAD)
./physics-qa run --thresholds config/integrators/verlet.json --label "$COMMIT-verlet"
./physics-qa run --thresholds config/integrators/pefrl.json  --label "$COMMIT-pefrl"
./physics-qa report "$COMMIT-verlet" "$COMMIT-pefrl" --out integrators.html
```

`run` stores `correctness.json` (accuracy) and `benchmark.json` (`update_ms` per body count, `dt` from
`config/benchmark.json`) under each label. The report shows both side by side; `compare` does the same for
exactly two labels and exits 2 on a speed regression.

### Speed versus `dt`

`config/benchmark.json` benchmarks a single `dt`. A `--benchmark` override changes it without touching the
shared plan:

```sh
echo '{"dt": 31557600, "body_counts": [10, 100, 1000], "frames": 2, "warmup": 1, "repeats": 1}' > /tmp/year.json
./physics-qa bench --benchmark /tmp/year.json --thresholds config/integrators/pefrl.json --label "$COMMIT-pefrl-year"
```

For a scene of the engine rather than a synthetic cluster, call the runner directly; it prints nothing
and writes the raw timings to `--out`:

```sh
RUNNER=.work/$COMMIT/runner-Release/physics_qa_runner
LIB=.work/$COMMIT/build-Release/liborbital_physics.so
for integrator in verlet pefrl; do
    for dt in 7200 86400 31557600; do
        $RUNNER bench --lib $LIB --scene ../../scenes/solar_systems.json --dt $dt \
            --frames 10 --warmup 1 --repeats 3 --integrator $integrator --out "$integrator-$dt.json"
    done
done
```

Both paths exist after any `physics-qa run`, `test` or `build` on that commit (with a `-dirty` suffix for
an uncommitted working tree).

### Speed history: the milestones

`config/milestones.json` lists the versions that changed how fast the module runs, from the first complete version
of March 2026 to today. `milestones` builds each of them, times one 2-hour Verlet step on random clusters of 1,000
to 100,000 bodies, and stores the result in `results/milestones/<ref>.json`:

```sh
./physics-qa milestones --chart ../docs/images/speed-history.svg   # measure every milestone, print the table
./physics-qa milestones --only faa9f8e                              # measure one milestone again
./physics-qa milestones --no-measure --chart ../docs/images/speed-history.svg   # table and chart only
```

It prints the Markdown table of [docs/performance.md](../docs/performance.md) and, with `--chart`, draws its chart.
Measure every milestone in the same session, so that they share the machine state.

Versions older than August 2026 do not implement `common::IPhysicsEngine`: they export a C API
(`physicsInit`, `physicsUpdate`, ...) that receives an EnTT registry. Milestones marked `"api": "legacy"` are driven
by `legacy/`, a small runner for that API. Those versions fetched the `main` branch of Common, so the tool builds
them against the last Common commit made before the version's own commit date (from `--common-repo`, by default
the `Common` checkout next to this module).

`max_bodies` skips the scenes a version cannot run, and `limit` says why: the first version runs out of memory
beyond 10,000 bodies, and the version of 2026-03-26 crashes beyond 1,024.

To add a milestone, append it to `config/milestones.json` with its commit, a title and a one-sentence description
of the change, then run `./physics-qa milestones --only <ref> --chart ../docs/images/speed-history.svg`.

### History of one integrator

```sh
./physics-qa run --ref <older-commit> --thresholds config/integrators/verlet.json --label "<older-commit>-verlet"
./physics-qa report --out history.html
```

## Results

Measured results, version after version, are collected in [docs/performance.md](../docs/performance.md).
