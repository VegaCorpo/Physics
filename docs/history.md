# History

How the module reached its current shape, from its first commit in March 2026. Each step lists the pull requests
that made it. Version-by-version changes since the first numbered version are in the [changelog](../CHANGELOG.md),
and measured speed in [Performance](performance.md).

## March 2026: first gravity simulation

The module starts as a plugin that the Core loads at runtime, with a plain C entry point that the Core finds by
name (#1–#8). It copies the bodies in and out of the engine (#6) and computes Newtonian gravity between
every pair of bodies (#7, #10).

Bodies are moved with the velocity Verlet integrator, in double precision (#11, #12). The gravitational constant is
corrected shortly after (#14).

## March 2026: making it fast

The code moves to C++23 (#18), uses oneTBB to spread the work over every core (#19), and is rewritten so that the
processor handles several bodies per instruction (#20). Memory is then laid out to make this vectorization
efficient (#21); since then, the module requires a processor with AVX2. One step with 1,000 bodies goes from 9 ms
to 0.3 ms: the largest speed gain in the module's history (see [Performance](performance.md)).

The rewrite also fixes Verlet, which was integrating with the accelerations of the previous step (#20).

## August 2026: a module built around its own data

The module becomes a single class behind the engine interface (#23). It stops storing bodies in the EnTT registry
and keeps them in its own arrays, one per axis, designed for vectorized code (#24), which makes every step about
2.4 times faster. The integrator is rewritten around this new state (#25).

## September 2026: octree, test tool and buffering

The module builds an octree of the scene, the spatial structure needed for faster gravity and contact detection
(#27).

`physics-qa` arrives (#29): a separate tool that drives the plugin like the Core does, checks its results against
known solutions and measures its speed, so that every change can be compared with the previous ones.

The module now hands its results through a `publish()` method, which lets the Core use triple buffering between
the physics and the renderer (#28).

## October 2026: Barnes–Hut, contacts and rotation

- Overlapping bodies are detected with the octree (#31), and bodies rotate around their own axis (#32).
- The softening length can be set by the scene through the Core (#34).
- Gravity switches to the Barnes–Hut approximation, whose cost grows much more slowly with the number of bodies
  (#30): a step with 100,000 bodies becomes 6.7 times faster. A bug that scaled Barnes–Hut accelerations by the
  mass of the pulled body is fixed right after (#36).
- The simulation can be paused (#35).

## October 2026: any time scale, two integrators

- Each update is split into steps short enough to keep orbits accurate, so a single frame can safely advance days or
  years (#37).
- PEFRL, a much more accurate integrator, joins Verlet. A catalog lets each scene choose its integrator (#38).
- The module announces its step length to the Core, which then always asks for whole steps: simulated time stays
  exact even when the machine falls behind (#41).
- The README documents the architecture (#39).

## November 2026: version 1.0.0

The plugin reports its name and version to the Core (#40). This is version 1.0.0, the first numbered version.

## December 2026: shared abstractions

The integrator and acceleration field interfaces, the time step, the physical constants and the vector type move to
Common, so that the Newtonian and relativistic modules share them (#42). Pull requests must now raise the version
number (#43).
