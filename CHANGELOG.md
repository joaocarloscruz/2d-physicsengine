# Changelog

## 1.4.1

Only faster: no API changes, and simulations give the same results as in 1.4.0, bit for
bit.

- A step takes 16 to 40% less time, depending on the scene (`scene_benchmark`, 1.4.0
  against 1.4.1 on one core of a 2.6 GHz Xeon):

  | Scene | 1.4.0 | 1.4.1 | |
  | --- | --- | --- | --- |
  | 2000 circles in the air | 1.15 ms | 0.70 ms | 1.66x |
  | 200 CCD bullets among 200 posts | 1.71 ms | 1.22 ms | 1.40x |
  | Mixed pile of 1000 boxes, circles and capsules | 7.79 ms | 6.05 ms | 1.29x |
  | Game level, 300 crates, 20 characters | 1.68 ms | 1.33 ms | 1.27x |
  | Pyramid of 465 boxes | 4.66 ms | 3.76 ms | 1.24x |
  | 1000 sleeping boxes | 1.13 ms | 0.91 ms | 1.24x |
  | 40 chains of 12 links | 1.25 ms | 1.05 ms | 1.19x |

  In WebAssembly the 22 playground scenes take 15% less time together, also with
  identical motion.

- `scene_benchmark` is new. It times those scenes and prints a hash of all motion in
  each, which shows whether two builds simulate exactly the same thing.

## 1.4.0

Existing code compiles unchanged and simulations give the same results as in 1.3.0.

- An npm package with TypeScript types for the whole JavaScript API, loaders for Node,
  browsers, module workers and bundlers, and a starter game to copy. See
  [npm package](docs/webassembly.md#npm-package). It is built here and not on
  npmjs.com yet.
- World queries and `CharacterController` skip bodies that are out of reach before any
  exact test, and look at only the nearby parts of a `Compound`. In a level with 500
  bodies and 60 characters that each cast a ray per frame, that work went from 20 ms to
  1.4 ms a frame. Results are the same.
- A step is as fast as in 1.2.0 again, or slightly faster. In 1.3.0 every body carried
  the bookkeeping of compound shapes, which took it from 152 to 320 bytes; it is 200 now.
  Rebuild code that uses the shared library, because the class layout changed.
- The web playground and the starter game are tested in Firefox and WebKit, the engine
  of Safari, as well as in Chrome.

## 1.3.0

Everything a 2D game usually needs from its physics. Existing code compiles unchanged.
Start with [making a game](docs/making-a-game.md).

- `CharacterController`: walks, jumps (with coyote time, jump buffering and air jumps),
  climbs steps and slopes, rides moving platforms, drops through one-way ones and
  pushes crates.
- `Compound` shapes: several convex shapes in one body, concave outlines
  (`FromOutline`) and level ground from a line of points (`Terrain`), over which bodies
  slide without catching. A body pays only for the parts near it. See
  [compound shapes](docs/compound-shapes.md).
- Forces: `Buoyancy`, `Wind`, `PointGravity`, and `Explode`. Per body: gravity scale,
  linear and angular damping, forces and impulses at a world point.
- Joints: `GearJoint`, `PulleyJoint`, `MotorJoint`. Every joint reports its load and can
  break (`setBreakLimits`, `onJointBreak`).
- Contacts: one-way platforms, conveyor belts (`SetSurfaceSpeed`), collision groups,
  `World::setContactFilter`, `World::setPreSolve`, `World::getContacts`. Events carry
  `approachSpeed`, `impulse` and the parts that touched.
- Queries: `QueryShape`, `QueryAABB`, `ShapeCastAll` and `ShapeCastNearest` for any shape,
  `ClosestPoint`, `Overlaps`. `QueryFilter` can ignore a body, skip sensors or call a
  function.
- `World::saveState` and `restoreState` rewind a world exactly, solver memory included.
- `Engine::setBeforeStep`, `Engine::getWorld`, interpolated poses, `RigidBody::SetStatic`
  and `Sleep`, and `DebugDraw` for drawing the physics with your own renderer.
- WebAssembly has all of it except the callbacks that would run during a step. See
  [game features](docs/webassembly.md#game-features).
- The web playground opens on Goat Run, a small platform game, and has four new scenes.
- New example `small_game`.

Changed behaviour:

- A static sensor now reports kinematic bodies that enter it. It used to ignore them
  like other static bodies.
- Exported JSON can contain the new shape type `compound`.
- A step costs more than in 1.2.0 for scenes that use none of this. These notes first
  said 3 to 5%; later measurements gave 5 to 20%. Fixed in 1.4.0.

## 1.2.0

Existing code compiles unchanged, but scenes move differently: jointed swings and
springs keep energy they used to lose or gain. If a scene relied on the old losses,
add damping to its springs or bodies.

- Pendulums and other jointed bodies that touch nothing keep their energy. They now
  take a RATTLE step, which is symplectic. Before, a pendulum released at 140 degrees
  lost 44% of its energy in five minutes and had a period 18% too short, one released
  at 20 degrees gained 52%, and a double pendulum could lose 70%. Now the period is
  within 0.02% and the energy within 0.6%. See
  [energy and accuracy](docs/energy-and-accuracy.md).
- Distance springs between such bodies no longer damp themselves: a 2 Hz spring with
  damping ratio 0.1 measures 0.099 instead of 0.200. Scenes tuned around the old
  extra damping need a higher `dampingRatio`.
- Two flat faces that meet bounce at the full restitution. `e = 1` used to return 95%
  of the closing speed and leave the bodies spinning.
- `RigidBody::SetFixedRotation(true)` keeps a dynamic body from turning, for
  characters that must stay upright. It works with every contact and joint, in both
  step orders. Bound in WebAssembly as `setFixedRotation` and `hasFixedRotation`.
  See [fixed rotation](docs/kinematic-bodies.md#fixed-rotation).
- A bounce no longer adds energy. Restitution sets the speed at the contact
  point, and on an oblique hit with friction that could take more energy than the
  impact absorbed: about 2% of random hits gained some, up to 3.4 times the energy
  before the hit. Such a bounce is now cut to break even, in the default step order
  and in CCD impacts. The legacy order without CCD keeps the old rule.
- In the default step order, a body squeezed by, or jointed to, a much heavier or
  faster one no longer passes through static bodies. The solve or the position
  correction could leave it moving several times its own size in one step. A body
  whose middle crosses into a static body that way now stops where it first touched
  it. In 60 random scenes with heavy 150 m/s bullets, 224 bodies without CCD used to
  leave a sealed box; in 80 such scenes now, one does.
- The web playground has a new design: lit timber, steel and lacquer instead of flat
  shapes, a picture for every scene, a live energy chart, readings for the body you
  grab, slow motion, velocity arrows, trails, a dark theme and a layout for phones. A
  Galton board opens it. Six new labs draw the exact solution over the simulation and compare the
  numbers. See [web playground](docs/web-playground.md#labs).

## 1.1.0

- Kinematic bodies: `RigidBody::SetKinematic(true)` on a static body makes the
  world move it by its velocity. It carries and pushes dynamic bodies, wakes the
  ones it touches or is jointed to, and is swept by CCD. A box on a platform
  swinging at 1.5 m/s stays within 2 mm of its place. Bound in WebAssembly as
  `setKinematic` and `isKinematic`. See
  [kinematic bodies](docs/kinematic-bodies.md).
- Bodies no longer catch on the seams of floors built from flush static bodies. A
  frictionless box sliding at 8 m/s over 1 m tiles slowed to 0.28 m/s and hopped
  0.56 m; a circle at 20 m/s was thrown 4.8 m up. Both now keep their speed and
  height. In the legacy order a CCD box could even gain speed, from 2 m/s to
  11 m/s. Contacts with a static body hidden behind the face of a touching
  neighbour are dropped, in both step orders and in CCD.
- The web playground works on touch screens: two fingers pinch to zoom and pan,
  the car scene has on-screen drive buttons, the arena is scaled to fit small
  windows, and the toolbar no longer covers the scene buttons. A second finger
  used to move a dragged body to itself, and lifting it dropped the body; it now
  lets go of the body and starts a pinch.
- `browser-test.cjs` drives the playground in Chromium (every scene, layout,
  mouse, keyboard and touch). CI runs it on the optimized WebAssembly build.

- In the legacy step order, position correction no longer pushes a body into
  a static body it was not touching. Contacts there are detected once, after
  integration, so a light body squeezed by a heavy one could be corrected
  into, and through, a floor that was not yet in the solve: a ball under a
  box 100 times as heavy, overlapping it by 0.5 m, ended below a 20 cm floor.
  Each corrected body is now swept against the static bodies it has no
  contact with and stops where it would enter one. The default order is
  unchanged bit for bit.
- `SimulationConfig::enableJointSubsteps` (off by default) lets groups whose
  joints are all distance or revolute joints take the soft substep path:
  soft joint rows toward the position error at the current poses
  (`jointHertz`, default 60; `jointDampingRatio`, default 2), warm-started
  every substep, plus a rigid relax. A 10-link chain holding a 100x heavier
  box stretches 0.14 m instead of 0.53 m and jitters at 0.12 m/s instead of
  2.3 m/s. Motors, limits, springs and torque caps work per substep. With the
  option off every result is unchanged bit for bit. The fields are bound in
  the WebAssembly `SimulationConfig` value object.
- A CCD circle whose spin an impact changes (friction at the contact) now ends
  the step at the orientation that spin implies: the old spin up to the impact
  and the new one after it, as its position already did. It used to keep
  turning at the pre-impact spin for the whole step. Circles whose spin an
  impact leaves alone are unchanged.
- CCD now sweeps position corrections (joint and contact position solves)
  against moving bodies as well as static ones. A joint pulling a thin CCD
  body toward a thin dynamic plank carried it through the plank in one step,
  since only static targets were swept; now a CCD body's correction is also
  cut at contact with any body it collides with, each target held at the pose
  it ends the step in (a target without CCD keeps its whole correction).
  Scenes without CCD bodies are unchanged bit for bit.
- CCD sweeps only the pairs whose bounds over the step overlap, instead of
  every pair with a CCD body on every impact: a 150-body pile hit by 60 CCD
  bullets of mixed shapes takes 2.2 ms per step instead of 30 ms. Results are
  unchanged bit for bit.
- The legacy step order (`enableSpeculativeContacts = false`) solves joints
  before contacts in each velocity iteration, like the default order. Solving
  joints last left light jointed bodies closing on their contacts, and
  restitution bounced that speed back: scenes with 1:40 to 1:350 jointed mass
  ratios gained up to 32% energy. The default order is unchanged bit for bit.
- GCC and Clang builds disable floating-point contraction
  (`-ffp-contract=off`). GCC fused multiply-adds whenever the target CPU had
  FMA, so builds for newer CPUs (`-march=x86-64-v3`, and the current
  ubuntu-latest CI compiler) gave different results and failed exact-cancellation
  tests. Baseline x86-64 builds are unchanged bit for bit.
- Documented the joint mass-ratio limit and redundant joints (see
  [joints](docs/joints-and-sleeping.md)).

## 1.0.0

The first release considered complete for its documented scope: a 2D rigid-body
engine for games and small numerical models, with fluids and standalone
simulation modules beside it. Measured limits are listed in
[getting started](docs/getting-started.md#known-limits) and
[physics capabilities](docs/physics-capabilities.md).

### Rigid bodies

- Contacts are predicted at the start of each step (speculative contacts), so
  fast bodies stop at surfaces instead of sinking in; resting overlap is zero.
- Contact-only groups are solved in soft substeps (`solverSubsteps = 4`), so
  towers of 20 slightly misaligned boxes stand at 60 Hz. `solverSubsteps = 1`
  keeps the single-pass solve.
- Warm starting at full strength, stable polygon feature ids, two-point
  manifolds corrected as a block, and joints warm-started and solved with the
  contacts.
- Sensor bodies report overlaps through the collision events without pushing.
  Bodies carry opaque user data.
- New joints: `MouseJoint`, `WeldJoint` and `WheelJoint`. `DistanceJoint` gains
  a spring and a length range (rope). Jointed bodies no longer collide with each
  other unless `setCollideConnected(true)`.
- CCD covers every shape pair (circles, polygons and capsules, static or
  moving) and sweeps rotation: thin boxes, capsule bullets and spinning
  polygons no longer pass through thin walls at up to the speed and spin
  limits, and capsule pairs no longer make the step throw. A body pressed into
  another past its allowed depth is stopped for the rest of the step instead of
  being let through.
- CCD also sweeps position correction against static walls, and CCD bodies may
  share a world with sensor capsules. Fixes found by seeded World fuzzing: a
  valid polygon no longer makes the step throw after float rounding, resting or
  wedged CCD bodies no longer exhaust the impact budget and freeze the world,
  and a CCD impact on a sleeping body no longer breaks the step.
- The linear and angular velocity limits are applied again after the solve, so
  joint and contact impulses can no longer push a body past them.
- Narrow-phase fixes found by seeded property tests: capsule manifolds report
  the exact minimum translation, capsule contacts no longer jump on near ties,
  and polygon speculative gaps are no longer overstated.
- An optimization pass made the step about twice as fast without changing any
  result; with the soft substeps, 1000 settled bodies take about 4.4 ms per
  60 Hz step on a Ryzen 7 5700X. Separate Worlds may step on separate threads.

### Fluids

- WCSPH defaults meet all nine physical targets of issue #44 (continuity
  density, Wendland C2 kernel, acoustic damping, particle shifting, hydrostatic
  initialization, constant-pressure wall completion).
- Capsules couple with fluids like circles and polygons.

### WebAssembly

- JavaScript exposes capsules, sensors, user data, every joint type, every
  `SimulationConfig` field, uniform gravity and a bounded collision event
  buffer.
- A browser playground (`examples/web-playground`) runs ten scenes, including a
  drivable car with a sensor goal and a joints gallery.

### Tools and documentation

- A getting-started guide, a cookbook of self-checking examples (platformer,
  ragdoll, vehicle, destructible wall, trigger zones) and a README with
  screenshots.
- CTest gates for visible collision quality, 99 rigid-body scenarios, seeded
  narrow-phase properties and the step benchmark smoke run.
- The SFML visualizer has ten scenes, drags with a mouse joint and draws
  sensors and every joint type.

### Compatibility

- The CMake package is now 1.0.0 with same-major compatibility
  (`find_package(PhysicsEngine 1.0)`).
- Default numerical results differ from 0.2 because of the solver changes
  above.
- Private members were added to `World` and `RigidBody`; rebuild everything
  that links the library.
- JavaScript `setSimulationConfig` needs every field; spread the object from
  `getSimulationConfig()`.
