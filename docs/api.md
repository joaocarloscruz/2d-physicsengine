# Public API and compatibility

Include `physics/physics.h` and link `PhysicsEngine::Engine`. Supported consumer
types are `Engine`, `World`, `RigidBody`, shapes/materials, force generators,
`SimulationConfig`, statistics, fixed-step runner, listeners/events, joints,
particle systems, standalone `SoftBody` mass-spring and `ThermalNetwork`
conduction networks, standalone `WaveMembrane` scalar waves, fluid solvers/containers/coupling, point/ray/sweep queries, and export
functions. Solver caches, constraint preparation, and broad/narrow-phase
implementation headers are internal interfaces without compatibility guarantees.

The supported joints are `DistanceJoint` (with optional spring and length
range), `RevoluteJoint` and `PrismaticJoint` ([joints and sleeping](joints-and-sleeping.md),
[prismatic joints](prismatic-joints.md)), and `MouseJoint`, `WeldJoint` and
`WheelJoint`, `GearJoint`, `PulleyJoint` and `MotorJoint`
([mouse, weld, wheel, gear, pulley and motor joints](joints-mouse-weld-wheel.md)). Bodies
can be [sensors](sensors.md) and carry opaque user data. Static bodies can be
[kinematic](kinematic-bodies.md): moved by their velocity. `SetFixedRotation(true)`
keeps a dynamic body from turning.

For games there are also `CharacterController`, the `Buoyancy`, `Wind` and `PointGravity`
forces, `Explode`, `DebugDraw`, `World::saveState` and the contact callbacks.
[Making a game](making-a-game.md) shows where each belongs.

The native `ChargedParticle`, `UniformElectromagneticField` and `Vector2d` types
support [prescribed-field electromagnetic particle motion](electromagnetic-particles.md).

`NBodyGravity` supports independent [planar Newtonian point-mass gravity](nbody-gravity.md)
with bounded pair work, optional Plummer softening and transactional stepping.

`WaveMembrane` and its configuration/boundary/diagnostic types support
[uniform scalar waves and membranes](wave-membranes.md). Its steps are staged:
numeric or budget failures preserve state, queued acceleration and diagnostics.

`PeriodicMacGrid` supports independent [periodic staggered velocity projection](periodic-mac-projection.md)
with double face velocities, a zero-mean pressure gauge, bounded iterative work,
and transactional publication after checking actual final divergence. Its separate
[constant-viscosity diffusion](periodic-mac-diffusion.md) audits the actual stored
velocity residual and energy/dissipation identity before publication. Both
operations keep owning diagnostic snapshots; neither is a complete fluid step.

`PeriodicScalarTransport` provides independent [conservative periodic scalar
transport](periodic-scalar-transport.md) with frozen MAC face velocities,
first-order donor-cell fluxes, outflow CFL/work bounds and transactional scalar,
clock and diagnostic snapshots. It does not advect the velocity field.

`PeriodicEulerGasGrid` provides an independent [periodic ideal-gas Euler
finite-volume solver](periodic-euler-gas.md), with owned double cell averages,
first-order unsplit Rusanov fluxes, strict positivity/CFL and bounded work,
stored conservation diagnostics and transactional state/clock publication.
Its explicit [second-order option](periodic-euler-second-order.md) adds common
conserved-slope limiting, SSPRK2 and independently bounded stage-CFL retries;
the first-order `step()` default remains unchanged.

`MaxwellGrid` and its configuration/state/diagnostic types support independent
[periodic homogeneous TMz electromagnetic fields](maxwell-grids.md), with
synchronous double fields, strict CFL/work bounds, a fixed-step modified energy
and transactional publication. There is no charge or particle-field coupling.

`PeriodicElectrostaticGrid` supports an independent [neutral periodic static
Poisson solve](periodic-electrostatic-grids.md), with prescribed charge, explicit
roundoff-only neutrality correction, copied snapshots, stored Gauss/energy audits
and bounded transactional work. It advances no clock and has no particle coupling.

Shapes are `Circle`, strictly convex `Polygon`, [`Capsule`](capsules.md), a
rounded centered spine, and [`Compound`](compound-shapes.md), several of the others
joined into one, for concave outlines and terrain. Capsules collide with every shape, support queries and
take part in continuous collision like the other shapes.

See [native spatial queries](spatial-queries.md) for boundary/inside semantics,
finite segment hits, deterministic ordering, collision filters and retained handles.

## Ownership

`RigidBody` owns an immutable cloned shape (`unique_ptr<const Shape>`). The pointer
constructor is retained as a copying adapter; it never adopts the caller's pointer.
Custom shape subclasses must implement `Clone`. The read-only shape observer is
`body.shape.get()`. Bodies cannot be copied, preventing duplicate stable IDs.
World and joint containers hold shared body handles. Removing a body also removes
its attached joints, force registrations, and contacts. IDs are never reused
within the process; they are not portable identifiers across separate simulations.

Collision events contain values and IDs, so they remain valid after removal. The
legacy manifold callback contains borrowed body pointers, valid for that callback.
Listeners are caller-owned: unregister a listener before destruction. A World
destructor does not invoke callbacks. Simulation objects are not thread-safe:
use one World from one thread at a time. Separate Worlds may step concurrently on
separate threads; body IDs come from an atomic counter, and the narrow phase and
solver keep their caches per thread (about 96 KB of thread-local storage per
thread, plus about 0.6 MB of heap on threads that test polygon pairs, freed when
the thread exits).

## Error behavior

Constructors and setters reject invalid numeric arguments with
`std::invalid_argument`, including non-finite vectors, negative timesteps, invalid
shapes/materials and invalid solver settings. Registration APIs reject null inputs;
duplicate bodies, joints and listeners are idempotent. Removing an absent/null
object is a no-op. Joints require two distinct bodies already registered in their
world, with at least one dynamic body. `Engine::getMaterial` throws `out_of_range`
for missing keys. Calling `step` from a collision callback throws `logic_error`.

Step failures caused by numerical overflow or exhausting a fluid substep budget
throw a runtime error and may leave a partially advanced simulation; they are not
transactions. DFSPH pressure iteration exhaustion instead sets `converged=false`
and reports residuals. CCD impact exhaustion reports a flag and leaves bodies at
the last safe sweep time. Listener exceptions propagate after clearing queued
notifications. Export rejects non-finite state instead of emitting invalid JSON.

Rigid-body force/torque accumulation, impulse application and individual
integration updates check derived float results before publication. An
`std::overflow_error` preserves that operation's body state, pending loads and
wake state. Integration uses double intermediates and a stable speed norm for
optional velocity caps. This does not roll back other bodies already advanced by
a failing `World::step`; contact and joint solvers are also separate operations.

`RigidBody::GetAABB()` returns outward-rounded finite float bounds for supported
shapes. It rejects invalid consumed geometry/transforms and throws on bounds
outside finite float range. This prevents rounded extents from hiding broad-phase
candidates; see [bounds and remaining coordinate limits](polygon-manifold-numerics.md#conservative-broad-phase-bounds).

Contact effective masses, restitution bias and cached normal/tangent impulses
use double precision. A physical contact impulse may exceed float range while
its resulting body velocities remain representable. Lever arms, point velocities,
world-anchor midpoints and impulse products use double intermediates; local
anchors still require finite float storage. Each normal, friction or position
pair correction stages both endpoints' proposed float state before publishing
either. A genuine result overflow throws `std::overflow_error` and preserves
both endpoints for that correction; the corresponding internal impulse/cache
update occurs only after an accepted velocity correction. Earlier corrections
in the same contact patch, other contacts and prior World work are not rolled
back. These internal corrections preserve pending loads and do not issue
external wake requests.

`SimulationConfig::enableFrictionDisplacementCorrection` is an opt-in for the
legacy step order (`enableSpeculativeContacts = false`; the default order has
no creep) that moves bodies by half of each solved tangential contact
impulse's velocity change per step, removing static-friction creep; see the
[measured trade-offs](rigid-contact-benchmark.md#opt-in-friction-displacement-correction-91).
It is not exposed to JavaScript.

For two-point patches, both normal impulses and the complete pair velocity
correction are published together. Warm starting also combines both points.
Tangent and positional corrections remain separate; see the
[normal block contract](contact-solver.md#coupled-two-point-normal-impulses).

The contact solver rejects nonfinite consumed legacy body/manifold/cache values,
invalid dynamic inverse mass/inertia, nonzero static inverse properties and
invalid friction/restitution. Contact normals retain the existing finite unit
normal contract from collision detection without an additional norm tolerance.
For compatibility, finite legacy velocities on static bodies contribute to
relative point velocity, while contact corrections leave their stored state
unchanged. `ContactImpulse`, `ContactConstraintPoint` and cache layouts changed;
these are internal solver interfaces, and all native consumers must rebuild.

The standalone `SoftBody` module stages each step and leaves particle state and
substep diagnostics unchanged when numerical or work-budget checks fail. Its
validated state, finite anchors and integration limits are described in
[soft-bodies.md](soft-bodies.md).

`ThermalNetwork` also stages steps and preserves queued powers and energy
accounting on failure. Its units, temperature bounds and reservoir bookkeeping
are described in [thermal-networks.md](thermal-networks.md).

Legacy public body fields are retained for source compatibility. Direct mutation
bypasses validation and wake tracking; use setters and `Wake()` for application
code. Do not change mass/inertia fields independently. Force-generator parameter
changes require explicitly waking affected bodies.

## Versioning

The CMake package version is 1.3.0 and follows semantic versioning for the
documented source API: minor releases add API, patch releases fix behaviour, and
only a major release removes or changes documented API. Numerical results may
change in minor releases when the solver improves; the [changelog](../CHANGELOG.md)
records such changes. Rebuild all consumers on upgrades; binary ABI compatibility
is not promised. CMake accepts any 1.x package for a 1.0 request. Export schemas are
versioned independently (`schemaVersion: 1`); readers should ignore new fields.
Bitwise reproducibility is expected only for identical inputs, builds and platforms.
The CMake build passes `-ffp-contract=off` to GCC and Clang, so a build for a
CPU with fused multiply-add (`-march=x86-64-v3`) gives the same results as a
baseline x86-64 build; keep that flag if you compile the sources yourself.

Migration from the previous unversioned API: replace shape casts such as
`static_cast<Circle*>(body.shape)` with `static_cast<const Circle*>(body.shape.get())`.
Source shape lifetime management is no longer necessary. Default `Material{}` is
now valid. Null registrations and non-finite state setters now throw consistently.

Prismatic slider joints: see [prismatic-joints.md](prismatic-joints.md); public header `physics/core/prismatic_joint.h`.

Native periodic incompressible timestep: `physics/core/fluids/periodic_incompressible_grid.h`;
see [layout, conservative fluxes, clocks, budgets and energy accounting](periodic-incompressible-flow.md).
