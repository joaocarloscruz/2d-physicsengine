# 2D Physics Engine

A C++17 library for 2D physics, built natively and as WebAssembly. Its core is a
rigid-body engine with circles, polygons, capsules, concave shapes and terrain,
contacts, joints, sensors, sleeping, spatial queries and a ready-made character
controller. Beside it are SPH fluids, particles,
mass-spring soft bodies and standalone models for heat, gravity, waves, flow,
gas dynamics and electromagnetism. Use it to [make a game](docs/making-a-game.md), or
to run small, documented numerical models that tests check against analytical
or independent references. It is released under the [MIT License](LICENSE).

The native library has no third-party runtime dependency beyond the C++ runtime.
Catch2 is vendored for the tests. The separate visualizer uses SFML.

![Goat Run, a small platform game in the web playground: a goat swims between floating log rafts chained to the bottom of a lake, with mountains behind](docs/images/goat-run.png)

![The web playground in its dark theme: three pendulums swinging in step with their exact solutions, beside a table of predicted and measured periods and an energy chart](docs/images/web-playground.png)

| Pyramid | Chain and pendulum |
|---------|--------------------|
| ![A 36-box pyramid held up by friction](docs/images/pyramid.png) | ![A capsule chain on revolute joints and a pendulum hitting a stack of boxes](docs/images/chain-pendulum.png) |
| **Car on wheel-joint suspension, sensor goal** | **Joints gallery** |
| ![A car with wheel-joint suspension inside a sensor goal](docs/images/car-sensor-goal.png) | ![Weld, rope, spring and wheel joints](docs/images/joints-gallery.png) |

These are captures of scenes 3, 5, 9 and 10 of the native [SFML visualizer](visualization/README.md).

## Features

### Rigid bodies

- Shapes: circles, convex polygons, [capsules](docs/capsules.md), and [compounds](docs/compound-shapes.md) of them for concave outlines and long terrain. Bodies copy their shapes. ([getting started](docs/getting-started.md))
- Contacts: multi-point manifolds, speculative contacts, friction and restitution, and a
  [substepped soft contact solver](docs/contact-solver.md#substepped-soft-contacts). ([manifolds](docs/contact-manifolds.md))
- [Continuous collision detection](docs/collision-lifecycle-and-ccd.md) for every shape pair, including rotation.
- [Character controller](docs/making-a-game.md#the-player): walks, jumps, climbs steps and slopes, rides platforms and pushes crates.
- [Kinematic bodies](docs/kinematic-bodies.md): moving platforms that carry and push, conveyor belts, bodies that stay upright, and floors built from tiles.
- [Forces](docs/making-a-game.md#forces): gravity, planets, buoyancy, wind, damping and explosions.
- [Sensors and user data](docs/sensors.md): overlap events without contact forces, and an opaque value per body.
- [Collision filtering](docs/collision-filtering.md) by category, group or your own function, and one-way platforms.
- Joints: [distance (spring and length range), revolute (motor and limits), prismatic](docs/joints-and-sleeping.md), [mouse, weld, wheel, gear, pulley and motor](docs/joints-mouse-weld-wheel.md). All report their load and can break.
- [Islands and optional sleeping](docs/joints-and-sleeping.md).
- [Spatial queries](docs/spatial-queries.md): point, ray, box, any shape, and moving shapes.
- [Collision events](docs/collision-lifecycle-and-ccd.md): begin, persist and end, with how hard the bodies hit.
- [Fixed timestep](docs/fixed-timestep.md), [simulation configuration](docs/simulation-configuration.md) and [per-step statistics](docs/simulation-statistics.md).
- [Save and rewind](docs/making-a-game.md#saving-rewinding-netcode) in memory, [JSON and CSV export](docs/state-export.md), and debug drawing with your own renderer.

### Fluids

- [WCSPH](docs/wcsph-solver.md): weakly-compressible SPH with sampled [static containers](docs/fluid-boundaries.md).
- [DFSPH](docs/dfsph-solver.md): a fluid-only free-surface solver, for comparison with WCSPH.
- [Fluid and rigid-body coupling](docs/fluid-rigid-coupling.md): buoyancy and momentum exchange with circles, polygons and capsules, for WCSPH.

### Other simulation modules

Each module owns its state and is documented with its limits.

- [Particles](docs/particles.md) and [soft bodies](docs/soft-bodies.md) (mass-spring networks).
- [Thermal networks](docs/thermal-networks.md): conduction and Stefan-Boltzmann radiation.
- [N-body gravity](docs/nbody-gravity.md): planar Newtonian point masses.
- [Membrane waves](docs/wave-membranes.md) and [elastic P/S waves](docs/elastic-wave-grid.md).
- Periodic grid flow: [MAC projection](docs/periodic-mac-projection.md), [viscosity](docs/periodic-mac-diffusion.md), [incompressible flow](docs/periodic-incompressible-flow.md) and [scalar transport](docs/periodic-scalar-transport.md).
- [Euler gas dynamics](docs/periodic-euler-gas.md), first order by default and [second order](docs/periodic-euler-second-order.md) on request.
- [Maxwell fields](docs/maxwell-grids.md) with optional [Ohmic loss](docs/maxwell-ohmic.md), [electrostatics](docs/periodic-electrostatic-grids.md) and [charged particles](docs/electromagnetic-particles.md) in prescribed fields.

[Physics capabilities](docs/physics-capabilities.md) lists every model with its evidence and its limits.

### WebAssembly

- The [JavaScript API](docs/webassembly.md) covers rigid bodies, particles, soft bodies, thermal networks, charged particles, gravity, membrane and elastic waves, periodic projection and viscosity, complete periodic incompressible flow, scalar transport, ideal-gas flow (first order, or second order on request), electrostatics and lossless or Ohmic Maxwell fields. Spatial queries return owned results. Collision events are read from a bounded buffer after each step. The SPH solvers and rigid-fluid coupling need the native API.
- The [web playground](docs/web-playground.md) runs in a browser: a small platform game, fifteen scenes to play with, and six labs that
  check the engine live against exact solutions.
- An [npm package](docs/webassembly.md#npm-package) with TypeScript types and a starter game to copy.
- The build and the JavaScript API are in [WebAssembly](docs/webassembly.md). The module targets Emscripten 6.0.3 and its [exception boundary](docs/wasm-exception-boundary.md) is documented.

## Quick start

Use CMake 3.16+ and a C++17 compiler (GCC, Clang or MSVC):

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
```

On Windows, run these commands in a compiler environment, or put a portable
LLVM-MinGW `bin` directory on the current process's PATH. `build.ps1` runs the same
configure, build and test sequence. Neither the library nor its tests need SFML.

A ball falls onto a static ground, with continuous collision detection on, and the
world is exported as JSON:

```cpp
#include <physics/physics.h>
using namespace PhysicsEngine;

World world;
world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f}));
world.addBody(std::make_shared<RigidBody>(Polygon::MakeBox(20, 1), Material{}, Vector2{0, -0.5f}, true));
auto ball = std::make_shared<RigidBody>(Circle(0.5f), Material{1.0f, 0.5f, 0.4f, 0.3f}, Vector2{0, 3});
ball->SetCcdEnabled(true);
world.addBody(ball);

for (int frame = 0; frame < 120; ++frame)
    world.step();  // one fixed step of 1/60 s
std::string snapshot = ExportWorldJson(world, 1.0 / 60);
```

Bodies clone their shapes, so stack and temporary shapes are safe, and JavaScript
shape handles can be deleted right after body creation. Worlds own shared body and
joint handles. Listeners stay caller-owned and must be unregistered before they are
destroyed.

- [Getting started](docs/getting-started.md): shapes, units, the game loop, events, joints, sleeping, queries and tuning. Its scene is the runnable [`examples/getting_started.cpp`](examples/getting_started.cpp).
- [Web playground](docs/web-playground.md): run the WebAssembly build in a browser.
- [Visualizer](visualization/README.md): the SFML application, its controls and its ten scenes.

## Install or embed

```sh
cmake --install build --config Release --prefix /path/to/physics-install
```

Consumers set `CMAKE_PREFIX_PATH` to that prefix, then use:

```cmake
find_package(PhysicsEngine 1.0 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE PhysicsEngine::Engine)
```

The same target is available through `add_subdirectory`. Use `BUILD_SHARED_LIBS=OFF`
for static builds, `BUILD_TESTING=OFF` for library-only builds, and
`PHYSICS_BUILD_EXAMPLES=OFF` to omit the examples. Shared-library consumers must
make the installed library and their compiler's runtime available to the loader.

## Examples and benchmarks

Multi-configuration generators put executables in `build/Release`. Single-configuration
generators use `build`. Examples are built unless `PHYSICS_BUILD_EXAMPLES=OFF`.
The benchmarks need tests enabled. Programs marked "CTest" run in the smoke checks.

| Program | What it does |
|---------|--------------|
| `getting_started` | The getting-started scene: box stack, sensor, pendulum, sleeping and a ray cast. Exits nonzero if it misbehaves. CTest. |
| `small_game` | A platform level with terrain, a character, a moving platform, coins and spikes, played by a script at three frame rates. See [making a game](docs/making-a-game.md). CTest. |
| `platformer_character` | A box character with a sensor foot: jumps only when grounded, cannot double-jump, collects a one-time pickup. See the [cookbook](docs/cookbook.md). CTest. |
| `ragdoll` | A capsule ragdoll on limited revolute joints falling down stairs and going to sleep. Checks limits and joint separation. CTest. |
| `vehicle` | A car on suspended, motorized wheel joints over bumps and a ramp, then braking. Checks travel limits and chassis clearance. CTest. |
| `destructible_wall` | A wall of welded boxes shot by a CCD ball; welds are removed from an impulse estimate taken from collision events. CTest. |
| `trigger_zones` | Bodies crossing filtered sensor zones, with an event log and exact entry and exit counts. CTest. |
| `capsule_pile` | Six capsules dropped onto a ground box and a static capsule ramp, with a CCD circle fired at the ramp. CTest. |
| `softbody_rope` | A pinned ten-link rope with gravity and axial damping. Prints energy, strain and substep diagnostics. CTest. |
| `replay_experiment [prefix]` | A fixed 240-step bouncing-ball run. Writes `<prefix>.csv` and `<prefix>.json`, identical on every run of the same build. CTest. |
| `thermal_network_demo`, `thermal_radiation_demo` | Conduction and reservoir energy accounting. Stefan-Boltzmann cooling with timestep convergence. CTest. |
| `gravity_binary`, `wave_membrane_demo` | A two-body orbit against its analytical period. A fixed-edge membrane mode's energy. CTest. |
| `mac_projection_demo`, `mac_diffusion_demo` | Divergence, mean flow and energy before and after a periodic projection. Implicit viscosity and its dissipation. CTest. |
| `incompressible_flow_demo`, `scalar_transport_demo` | A periodic Taylor-Green vortex with diffusion, work and residual reports. Donor-cell transport and its numerical diffusion. CTest. |
| `euler_gas_demo`, `euler_gas_second_order_demo` | Periodic ideal-gas conservation and positivity diagnostics. The second-order method against the default on identical inputs. CTest. |
| `maxwell_grid_demo`, `maxwell_ohmic_demo` | Field energy against the fixed-step modified invariant, with magnetic divergence. Ohmic decay and Joule heating. CTest. |
| `electrostatic_grid_demo`, `elastic_wave_demo` | Potential and field convergence with Gauss residuals. A plane-strain P wave's energy and strain compatibility. CTest. |
| `rigid_step_benchmark [--quick]` | Step time for 100 to 2000 boxes and circles settled in a walled bin. [Reference timings](docs/getting-started.md#performance). CTest with `--quick`. |
| `scene_benchmark [repeats] [scene]` | Step time of seven kinds of game scene, with a hash of all motion: builds whose hashes agree simulate the same thing bit for bit. |
| `collision_quality_benchmark` | Resting overlap, stack and pyramid drift, and impact penetration at 60 Hz, each with a pass threshold. CTest. |
| `physics_scenarios [--verbose]` | Headless rigid-body scenarios, each with a stated expectation and threshold. Exits nonzero if a gated row fails. CTest. |
| `rigid_contact_benchmark --quick` | Resting contacts, stacks, friction and impacts against physical oracles. Its output shows the remaining motion: stacks move at most 7 mm for six boxes in the quick matrix (3 cm for twelve boxes in the full matrix) and keep a small residual speed without warm starting. See [rigid-contact benchmark](docs/rigid-contact-benchmark.md). |
| `broad_phase_benchmark` | One dense broad-phase call over 500 bodies. No wall-clock pass target. CTest. |
| `fluid_solver_comparison [output.csv]` | WCSPH against DFSPH at two resolutions and two DFSPH tolerances. A free-surface compressing patch, not a general ranking. See [DFSPH](docs/dfsph-solver.md). |
| `fluid_benchmark` | WCSPH update time and render-data preparation. See [fluid performance](docs/fluid-performance.md). CTest. |
| `numerical_validation --mode fast` | Float-profile checks written as JSON. See [numerical validation](docs/numerical-validation.md). CTest. |

## Documentation

**Rigid bodies**

- [Getting started with rigid bodies](docs/getting-started.md)
- [Making a game](docs/making-a-game.md)
- [Compound shapes and terrain](docs/compound-shapes.md)
- [Polygon centroids and rigid-body setup](docs/polygon-centering.md)
- [Capsule geometry, contacts, queries and CCD support](docs/capsules.md)
- [Collision events and continuous detection](docs/collision-lifecycle-and-ccd.md)
- [Collision filtering](docs/collision-filtering.md)
- [Kinematic bodies and tiled floors](docs/kinematic-bodies.md)
- [Sensors and user data](docs/sensors.md)
- [Native and JavaScript spatial queries](docs/spatial-queries.md)
- [Joints, islands and sleeping](docs/joints-and-sleeping.md)
- [Prismatic joints](docs/prismatic-joints.md)
- [Mouse, weld, wheel, gear, pulley and motor joints, springs and breaking](docs/joints-mouse-weld-wheel.md)
- [Constraint-based contact solver](docs/contact-solver.md)
- [Multi-point contact manifolds](docs/contact-manifolds.md)
- [Polygon manifold geometry and scale limits](docs/polygon-manifold-numerics.md)
- [Fixed timestep execution](docs/fixed-timestep.md)
- [Simulation configuration](docs/simulation-configuration.md)
- [Per-step simulation statistics](docs/simulation-statistics.md)
- [Particle systems](docs/particles.md)
- [Mass-spring deformable bodies](docs/soft-bodies.md)

**Fluids**

- [WCSPH and boundaries](docs/wcsph-solver.md)
- [DFSPH method and benchmark tradeoffs](docs/dfsph-solver.md)
- [Fluid particles and neighborhoods](docs/fluid-particles.md)
- [Static fluid containers](docs/fluid-boundaries.md)
- [Explicit fluid viscosity and timesteps](docs/fluid-viscosity.md)
- [Validated 2D SPH kernels](docs/sph-kernels.md)
- [Fluid-rigid coupling](docs/fluid-rigid-coupling.md)
- [Fluid performance benchmark](docs/fluid-performance.md)
- [Grid and sampling numerical limits](docs/grid-and-sampling-limits.md)

**Other simulation modules**

- [Charged particles in prescribed electromagnetic fields](docs/electromagnetic-particles.md)
- [Thermal conduction and radiation networks](docs/thermal-networks.md)
- [Planar Newtonian N-body gravity](docs/nbody-gravity.md)
- [Scalar waves and membranes](docs/wave-membranes.md)
- [Periodic elastic P/S waves and plane-strain compatibility](docs/elastic-wave-grid.md)
- [Conservative periodic scalar transport](docs/periodic-scalar-transport.md)
- [Periodic MAC projection and pressure diagnostics](docs/periodic-mac-projection.md)
- [Periodic MAC viscosity and dissipation](docs/periodic-mac-diffusion.md)
- [Complete periodic incompressible flow](docs/periodic-incompressible-flow.md)
- [Periodic ideal-gas flow](docs/periodic-euler-gas.md) and its [second-order method](docs/periodic-euler-second-order.md)
- [Periodic homogeneous TMz electromagnetic fields](docs/maxwell-grids.md)
- [Homogeneous Ohmic evolution and Joule energy accounting](docs/maxwell-ohmic.md)
- [Neutral periodic electrostatic potential and fields](docs/periodic-electrostatic-grids.md)

**API, architecture and tools**

- [Architecture, units and numerical limits](docs/architecture.md)
- [Supported API, ownership, errors and compatibility](docs/api.md)
- [Export schema and replay](docs/state-export.md)
- [WebAssembly build and JavaScript API](docs/webassembly.md)
- [WebAssembly exception boundary](docs/wasm-exception-boundary.md)
- [Web playground](docs/web-playground.md)
- [Energy and accuracy](docs/energy-and-accuracy.md)
- [SFML visualizer](visualization/README.md)

**Validation and experiments**

- [Physics capabilities, evidence and remaining gaps](docs/physics-capabilities.md)
- [Existing numerical validation](docs/numerical-validation.md)
- [Rigid-contact physical benchmark](docs/rigid-contact-benchmark.md)
- [Fluid physics validation matrix](docs/fluid-validation-plan.md)
- [WCSPH consistency diagnostic and formulation plan](docs/fluid-consistency-diagnostic.md)
- [Checkerboard disorder audit](docs/fluid-disorder-diagnostic.md)
- [Opt-in matched cubic kernels: measurements and limits](docs/cubic-kernel-experiments.md)
- [Opt-in Wendland C2 kernels: pressure work and disorder limits](docs/wendland-kernel-experiments.md)
- [Matched pressure at unequal fixed supports](docs/sph-fixed-support-pressure.md)
- [Sampled-wall force and pressure-work audit](docs/fluid-wall-audit.md)
- [Opt-in signed wall-pressure extrapolation](docs/wall-pressure-modes.md)
- [Experimental planar reflection and its measured limits](docs/planar-reflected-experiment.md)
- [Experimental planar contact through the World pipeline](docs/planar-contact-world.md)
- [Bounded planar contact intervals](docs/planar-contact-interval.md)
- [Frozen-contact load integration experiment](docs/contact-load-integration.md)

## Status

The library is experimental. Tests cover its documented operating cases. Read each
feature's limitations before using it as a reference for a new physical regime.
Rigid-body limits, such as the tallest tower that stands at 60 Hz, are in
[Known limits](docs/getting-started.md#known-limits). Limits of every model are in
[physics capabilities](docs/physics-capabilities.md). The
[coverage and validation roadmap](https://github.com/joaocarloscruz/2d-physicsengine/issues/52)
tracks the next capabilities and unresolved numerical work.
