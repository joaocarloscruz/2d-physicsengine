# Web playground

`examples/web-playground/` is a static page that runs the WebAssembly build in a
browser: a small platform game, fifteen scenes, six labs that compare the engine with exact solutions, mouse
dragging, spawning, slow motion and live energy readings. It has no bundler,
framework or npm dependency. See [WebAssembly](webassembly.md) for the
module itself.

## Build and serve

Build the WebAssembly target as described in [WebAssembly](webassembly.md), then
serve the output folder over HTTP. Browsers will not load a `.wasm` file from
`file://`.

```sh
emcmake cmake -S . -B build-wasm -DCMAKE_BUILD_TYPE=Release
cmake --build build-wasm --target physics_engine_wasm --parallel 2
cd build-wasm/wasm
python -m http.server 8000
```

Open <http://localhost:8000/playground.html>. The build copies `playground.html`,
`playground.js`, `renderer.js`, `scenes.js`, `labs.js`, `toys.js`, `game.js`, `game-art.js`, the typeface and the two tests next to `physics_engine.js`, and
refreshes them whenever the sources change, without relinking the module. If the
module cannot be loaded the page shows a message instead of a blank canvas.

## Test

`scenes-test.cjs` runs in Node and needs a build with
`-DPHYSICS_WASM_BOUNDARY_TEST_PROBES=ON`, like the other WebAssembly tests:

```sh
node build-wasm/wasm/scenes-test.cjs
```

For each of the twenty-two scenes it builds the scene, runs 600 fixed steps and asserts
that nothing throws, every pose and joint anchor is finite, no dynamic body leaves
the arena, and the Tower and Pyramid top bodies end within 5 cm of where they
started. It also drives spawning, picking, dragging with a `MouseJoint` (the joint
and its ground body are deleted when the drag ends), the `advance()` frame loop and
culling, and checks that every Embind handle it created is deleted and that the
native heap, the live test-probe objects and the retained JavaScript values
(`count_emval_handles`) are unchanged after repeating all scenes. Body and joint
counts must be the same on every repeat.

Six tests go further:

- **Labs:** every row of every lab is within a set tolerance of its closed form, the
  predicted poses stay within 10 cm of the bodies, no lab gains energy, and the
  closed forms themselves match known values.
- **Galton board:** the piles form one centred bell.
- **Goat Run:** a script that presses the same buttons as a player finishes the level
  without falling, with every rule of the game exercised on the way.
- **New toys:** light things float and heavy ones sink, the moons keep their orbits, the
  gears stay in mesh, the bucket tips the pulley, and the charges break the joints.
- **Car and sensors:** with no throttle the car does not roll (the idle brake holds
  it), with full throttle the rear motor drives it forward over the bumps into the
  goal, the engine's sensor Begin event counts one entry, staying inside does not
  count again, reversing out raises the End event, driving back in counts a second
  entry, a `queryCircle` cover of the car agrees with the events on both sides, the
  suspension stays inside its stroke, and dragging the chassis leaves the body and
  joint counts alone.
- **Joints gallery:** the weld segments stay together (separation under 10 cm
  during the impact, under 0.05 rad bend once settled), the soft weld swings, the
  rope never stretches past 4 m and goes slack, the spring changes length, and the
  suspension rig travels inside its stops.

`browser-test.cjs` loads the page itself, in Chromium or in the
browser that `PLAYWRIGHT_BROWSER` names (`firefox`, `webkit`). It needs
[Playwright](https://playwright.dev) where Node can find it, which the engine does
not otherwise depend on, and works with any WebAssembly build:

```sh
node build-wasm/wasm/browser-test.cjs [screenshot-directory]
```

It loads all twenty-two scenes and checks that each one runs, draws and logs no error,
that no panel covers another or leaves the window (desktop, tablet, and a phone in
both orientations), and that the mouse, the keys, a two-finger pinch, slow motion, the
lab table and the car's drive buttons work. Set `PLAYWRIGHT_CHANNEL=chrome` to use an installed Chrome.

## Controls

| Input | Action |
| --- | --- |
| Left drag on a body | Drag it with a `MouseJoint` (5 Hz spring, force cap 200 N per kilogram, about 20 times its weight) |
| Left drag on empty space, middle or right drag | Pan the camera |
| Mouse wheel | Zoom at the cursor (10 to 300 pixels per metre) |
| Two fingers | Pinch to zoom, move together to pan; lets go of a dragged body |
| Arrow keys | Pan (in the car scene Left/Right drive instead; `Shift` + arrows pan) |
| `Left`/`Right` or `A`/`D` | Car scene: drive left or right with the rear-wheel motor; the on-screen arrow buttons do the same |
| Goat Run | `Left`/`Right` or `A`/`D` run, `Space`, `Up` or `W` jumps (hold for higher), `Down` or `S` drops through a one-way platform. On-screen buttons on touch |
| `1` to `9`, `0` | Load scene 1 to 9, or scene 10 with `0`, and reset the camera |
| `R` | Rebuild the current scene |
| `P`, `N` | Pause or resume (`Space` too, outside the game); single-step (pauses first) |
| `C`, `B`, `K` | Drop a circle, box or capsule at the cursor |
| `S` | Next speed: real time, a half, a quarter, a tenth |
| `V`, `T` | Show velocity arrows (0.15 m long for each m/s); show trails |
| `Tab`, `H` | Show or hide the readings; show the help. Once a control has the focus, `Tab` moves the focus as usual |

The toolbar and scene list do the same. Goat Run opens first and has no key, like the toys and the labs. The numbered scenes are the ones in the native
visualizer (`visualization/scenes.cpp`): Playground, Tower, Pyramid, Dominoes,
Chain and pendulum, Capsules and ramps, Seesaw and mass ratio, Machines, Car and
sensors, Joints gallery.

Bodies are drawn as objects under one light: boxes as timber crates, planks and
painted dominoes, circles as lacquered balls, wheel-joint circles as tyres, capsules
as pills or steel links, fixed bodies as steel. `renderer.js` decides this from how a
body is used and never changes the simulation. The scene list draws its pictures by
building each scene and running it for a moment. The page follows the system's light
or dark setting. The fine grid is one metre.

The readings show the energy of the last eight seconds, split into motion (kinetic),
height (potential, from the floor) and distance springs, the mass, speed and spin of
the last body you grabbed, body and joint counts, a smoothed wall-clock cost of one
fixed step, and the frame rate. Energy in welds and wheel suspensions is not counted.
On a narrow window the Readings button opens them next to the simulation.

## Goat Run

`game.js` holds the level and its rules, `game-art.js` the drawing. It uses the engine's
public JavaScript API only: `createTerrain` for the hills, `createCharacter` for the
goat, kinematic platforms, a one-way bridge, a springboard, buoyancy in the water and sensors
for what can be collected. A fall puts the goat back at the last flag. Read it as an
example of a whole game.

`toys.js` has four scenes for the rest: Harbour (buoyancy), Small worlds (point
gravity), Gears and pulleys, and Demolition (explosions and breaking joints).

## Labs

`labs.js` holds six experiments with an exact answer. Dashed outlines show where the
theory puts each body at that moment, dotted lines the predicted paths, and a table
gives the predicted and the measured values. The theory is computed from the starting
conditions only and never reads the simulation.

| Lab | Compared with |
| --- | --- |
| Projectiles | The parabola, for 30, 45 and 60 degrees |
| Pendulums | The elliptic-integral period and Jacobi `sn` motion, for 20, 80 and 140 degrees |
| Slopes | Coulomb friction and rolling without slipping |
| Collisions | Momentum conservation with restitution 1, 0.5 and 0 |
| Springs | The damped oscillator, for damping ratios 0, 0.1 and 1 |
| Catenary | The `cosh` curve of a hanging chain |

Grabbing or adding a body ends the comparison until a reset, except in the Catenary
lab, whose prediction is the shape at rest. The accuracy behind the table is described
in [energy and accuracy](energy-and-accuracy.md).

To add a lab, write a builder that sets `scene.lab` (its fields are listed at the top
of `labs.js`), add it to `LABS`, and give it a time and tolerance in `LAB_RUNS` in
`scenes-test.cjs`.

## How it steps

`scenes.js` contains the scene builders and the `Scene` class. It has no DOM
dependency, so the page and the Node test share it. Each frame calls
`Scene.advanceFrame(seconds)`:

- The frame time is clamped to 0.1 s, as in the native visualizer.
- The scene calls `engine.advance()` once per fixed step, passing exactly the time
  that completes the next step, and the engine keeps the remainder. This lets the
  drag spring and the Machines slider controller run before every step, which
  matters because applied forces are cleared after each step. The `alpha` it
  returns is the `interpolationAlpha` of the last `advance` call.
- Gravity is a universal force added with `addGravity(engine, {x, y})`.

The JavaScript API exposes no previous body poses. The scene therefore copies each
dynamic body's pose just before every step, and the renderer blends that copy with
the current pose using `alpha`. Joint lines are drawn from the same blended poses
and the joints' local anchors.

Dragging creates a `MouseJoint` (`createMouseJoint`) from a ground body to the
grabbed body at the local point that was grabbed: 5 Hz, damping ratio 0.9 (the
engine's implicit solve adds damping, so this settles like a critically damped
spring), with the force capped at 1000 times the body mass, as in
`visualization/renderer.cpp`. The joint needs a static body that is already in the
engine, so `beginDrag` creates a tiny static circle that collides with nothing and
`endDrag` removes both. Neither appears in the scene's body or joint lists, so the
counts and drawing do not change while dragging. The pointer only calls
`setTarget`; the engine applies the pull on every step. Dragging a body that is
asleep wakes it.

## Car and sensors, and the joints gallery

Scene 9 and scene 10 use the joints and sensors added after the original eight
scenes. Their layout mirrors the native scenes.

The goal is a static body with `setSensor(true)` (and a user data tag). The scene
turns on the engine's [collision events](webassembly.md#collision-events) and, after
every fixed step, takes the buffer with `takeCollisionEvents()` and passes each event to
its handlers. The goal handler keeps the set of car parts (the chassis and the two
wheels) that are inside: a sensor Begin or Persist event between the goal and a car part
adds it, a sensor End removes it. The first part in is one entry, and the last part out
is one exit. These are the same events a native `ICollisionListener` sees. The list is
an owned collection and is deleted in a `finally` block after every step. A buffer
overflow throws instead of silently losing an entry.

The car's chassis and wheels are joined by `createWheelJoint` with a spring
(3 Hz, damping ratio 0.7) and a 0.3 m stroke limit. The rear wheel's motor runs at
up to 16 rad/s with 16 N m, and holds with a small torque when no key is pressed.
The page sets `scene.input.throttle` from the keys, and the scene's pre-step
controller applies it, so it works the same under `advance()`, single-step and the
Node test.

The gallery uses `createWeldJoint` (rigid, and one with `setAngularSpring`),
`createDistanceJoint` with `setLengthRange(0, 4)` (rope) and `setSpring` (spring)
and `createWheelJoint` with a spring and limits. Springs are drawn as coils, ropes
as twisted cord, rods and sliders as steel bars, wheel joints with a bar for their
stroke, pins as round heads and welds as hexagonal ones. The sensor goal is a dashed
zone that fills while the car is in it.

## Handle lifetimes

A `Scene` owns every handle it creates: the engine, each body and joint, and the
temporary shapes (deleted right after `createRigidBody`). `dispose()` deletes them
all, and the page calls it on every scene change and reset. `queryPoint` results
are owned collections; `pick` reads only the `BigInt` body ids and deletes the
collection in a `finally` block, so it creates no body handle. Spawned bodies that
get farther than 60 m from the origin are removed with `engine.removeBody` and
their handle is deleted.

## Typeface

`instrument-sans.woff2` is the Latin part of
[Instrument Sans](https://github.com/Instrument/instrument-sans), under the SIL Open
Font License in `instrument-sans-OFL.txt`. Keep the two files together. The formulas
are MathML.

## Limits

- The page is tested in Chromium, Firefox and WebKit, the engine of Safari. Dragging
  and pinching with fingers are tested in Chromium only, with emulated touch. Safari
  itself and physical phones are untested.
- At most 500 bodies exist at once; further spawns are ignored.
- Dragging works only while the simulation runs; a paused scene does not move.
- Below about 10 fps the simulation runs slower than real time instead of
  catching up.
- `addGravity` stacks and cannot be undone on an engine, so each scene starts from
  a fresh `Engine`.
