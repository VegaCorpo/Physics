# Testing

Everything lives in [`tests/`](../tests/README.md), with its own CMake project, so the module's build never depends
on it.

## physics-qa

`physics-qa` tests the module from the outside, the way the Core uses it: it loads the built plugin and drives it
through `common::IPhysicsEngine`. It checks that:

- orbits match the exact solution of the two-body problem;
- energy, momentum and angular momentum are conserved;
- integrators keep their expected accuracy and stability;
- results do not depend on body order, on the position of the origin, or on how a frame is split into updates;
- edge cases (empty scene, overlapping bodies, invalid time steps) never crash or produce `NaN`.

It also measures speed, stores every result as JSON next to the commit it measures, and renders an HTML report to
compare versions.

```sh
cd tests
./physics-qa run                       # build the working tree, run every check and benchmark
./physics-qa report --out report.html  # chart every stored result
```

See the [physics-qa guide](../tests/README.md) for every command and check, and the
[measurement protocol](../tests/PERFORMANCE.md) before comparing speeds. The measured errors of the current version,
and the checks it is known to fail, are in [Accuracy](accuracy.md).

## Unit tests

`tests/unit` holds white-box tests built with GoogleTest, for the octree, the contact detection, the softening, the
time steps and the integrators.

```sh
cd tests
./physics-qa unit
```
