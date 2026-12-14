# Changelog

Notable changes of the Physics module, version by version. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). The version is the one declared in `project()` in
`CMakeLists.txt`.

Every pull request that raises the version moves the `Unreleased` entries under a new version heading. Work done
before the first numbered version is told in the [history](docs/history.md).

## [Unreleased]

### Added

- Documentation in `docs/`: how the module works, architecture, extension guide, testing, performance and history.

### Changed

- The integrator and acceleration field interfaces, the time step, the physical constants and the vector type now
  come from Common, shared with PhysicsRelativity (#42).
- Pull requests must raise the module version (#43).

## [1.0.0] - 2026-11-04

First numbered version. The plugin reports its name and version to the Core (#40).

At this version, the module provides:

- Newtonian gravity with the Barnes–Hut approximation, multithreaded and vectorized;
- velocity Verlet and PEFRL integrators, chosen by the scene;
- updates of any length, split into fixed steps announced to the Core;
- rotation of the bodies and detection of overlapping bodies;
- pause and resume.
