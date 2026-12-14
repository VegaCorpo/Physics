# Accuracy

How close the module's results are to the real motion of the bodies, and where they are known to drift. How fast
the module runs is in [Performance](performance.md).

Every number on this page comes from version 1.0.1 (`faa9f8e`), checked on 2026-12-15 with
[physics-qa](../tests/README.md), once with each integrator.

## How to read the numbers

- Every error is **relative**: the gap with the reference, divided by the size of what is measured. For a position,
  it is the distance to the right position divided by the radius of the orbit. `1e-6` means one part in a million.
  Lower is better.
- The reference is the **exact orbit** when one is known, for two bodies. Otherwise it is a slow, high-precision
  integrator built into physics-qa, independent from the module, whose own error is far below the module's.
- Unless stated otherwise, the checks send updates of 2 hours.

## Orbits

How far the bodies end up from where they should be.

| Check | What is compared | Verlet | PEFRL |
|---|---|---:|---:|
| `kepler_circular` | a planet on a circular orbit, over one year, against the exact orbit | 4.5e-6 | 5.6e-13 |
| `kepler_eccentric` | a planet on an elongated orbit, over one year, against the exact orbit | 2.8e-4 | 3.4e-10 |
| `planetary_reference` | positions in a 12-body system (a star and 11 planets), over 5 months | 7.8e-6 | 2.4e-11 |
| | velocities in the same system | 6.8e-4 | 2.2e-9 |
| `timestep_ui_scales` | a planet over 10 years, with updates from 1 hour to 10 years | 4.4e-5 | 1.2e-9 |
| `timestep_changes_mid_run` | a planet whose update length changes between updates | 1.7e-5 | 8.8e-10 |
| `timestep_satellite` | the Moon after 20 updates of one year, compared with the radius of its orbit | 22 % | 0.11 % |
| | the Earth in the same scene | 8.8e-5 | 3.3e-8 |
| `massless_body_moves` | a body without mass orbiting a star | 4.9e-8 | 3.4e-15 |

PEFRL is from 200 times (the Moon) to 10 million times more accurate than Verlet on these scenes, for about the same
cost per simulated day (see [Performance](performance.md#what-it-means-when-you-use-it)). It is the default
integrator.

## Conserved quantities

Energy, momentum and angular momentum of an isolated system should never change. The table gives their largest
drift during the check.

| Check | Quantity | Verlet | PEFRL |
|---|---|---:|---:|
| `kepler_circular` | energy | 1.1e-12 | 2.8e-14 |
| `kepler_eccentric` | energy | 1.5e-5 | 1.9e-11 |
| `kepler_circular`, `kepler_eccentric` | angular momentum | 8.5e-15 | 1.4e-14 |
| `energy_bounded` | energy, over 10 orbits | 1.1e-6 | 2.3e-13 |
| `conservation` | energy of a 200-body cluster, over 5 months | 2.6e-5 | 1.5e-5 |
| | momentum of the same cluster | 1.2e-4 | 1.2e-4 |
| | angular momentum of the same cluster | 1.5e-4 | 1.5e-4 |
| | drift of its centre of mass, compared with its size | 2.1e-5 | 2.1e-5 |

With both integrators, the energy error goes up and down along an orbit but does not grow over time: over 10 orbits,
`energy_bounded` measures a growth of 1.00 with Verlet and 0.79 with PEFRL, where 1 means no growth.

In the 200-body cluster, momentum and angular momentum are measured against the sum of the momenta of all the bodies.

## Behaviour of the integrators

| Check | What is expected | Verlet | PEFRL |
|---|---|---|---|
| `convergence_order` | how the error shrinks when steps are halved | divided by 4 | divided by 16 |
| `reversibility` | running forward, then backward, returns to the start | within 1e-16 | within 1e-16 |
| `timestep_split_invariance` | one long update and many short ones give the same result | identical | identical |

## Robustness

Both integrators give the same answers on every robustness check:

- two runs of the same scene give bit-for-bit identical results (`determinism`);
- shuffling the bodies changes nothing (`permutation_invariance`), and moving the whole scene changes the result by
  less than 1e-16 (`translation_invariance`);
- scenes of 1 to 65 bodies stay within 6.3e-9 of the reference (`padding_sizes`);
- an empty scene, a single body, two bodies at the same place, 10,000 bodies, an update of zero, a negative or a
  non-numeric update never crash and never produce `NaN`.

## Known gaps

### Barnes–Hut breaks the conservation of momentum

The `conservation` check fails with both integrators. Barnes–Hut makes a body feel a distant group of bodies as a
single mass, but the group does not feel the body back in exactly the same way: the forces between them are no
longer exactly equal and opposite. The total momentum and angular momentum of a cluster then drift by about one part
in ten thousand, whatever the integrator.

Before Barnes–Hut arrived in October 2026, the same check measured drifts of about 1e-15, the limit of the computer's
arithmetic. The check still expects that level, so it reports the failure. Scenes of two bodies are not affected:
each body sees the other one exactly.

### Moons with Verlet

`timestep_satellite` reports a warning with Verlet: after 20 years of yearly updates, the Moon is 22 % of its orbit
radius away from where it should be. The Moon goes around the Earth about 13 times a year, so in 20 years it makes
hundreds of orbits, and the small delay Verlet adds on each of them builds up. PEFRL keeps the Moon within 0.11 %.
This check is not required, so it does not make the suite fail.

### Close encounters

To avoid huge kicks when two bodies pass very close, gravity is slightly softened at short distances (the `epsilon`
setting of [Using the module](usage.md)). When the module derives `epsilon` itself, the unit tests check that the
force stays within one part in a million of Newton's law when two bodies touch, and within one part in ten billion
at orbital distances.

## Measuring again

From `tests/`:

```sh
COMMIT=$(git rev-parse --short=12 HEAD)
./physics-qa test --thresholds config/integrators/verlet.json --label "$COMMIT-verlet"
./physics-qa test --thresholds config/integrators/pefrl.json --label "$COMMIT-pefrl"
```

Each run stores its results in `tests/results/<label>/`; the numbers of this page are those of
`tests/results/faa9f8eb8947-verlet` and `tests/results/faa9f8eb8947-pefrl`. These checks do not measure time, so
they can run while the machine is busy.

Update this page when a change moves any of these numbers, and commit the new results with it.
