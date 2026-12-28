# Making a game

What a 2D game needs from its physics, and which call does it. The runnable version
is [`examples/small_game.cpp`](../examples/small_game.cpp): ground, a player, a moving
platform, coins, spikes and a goal in about 150 lines. The
[web playground](web-playground.md)'s Goat Run is a longer one in JavaScript
(`examples/web-playground/game.js`).

Work in metres, kilograms and seconds with +y up, and convert to pixels only when
drawing. A character 1 to 2 m tall and crates of 0.5 to 2 m suit the defaults.

## The loop

`Engine::advance` runs as many fixed steps as the frame's time needs, so the game
plays the same at 30 and 144 frames per second.

```cpp
Engine engine;
engine.setBeforeStep([&](float dt) {   // before every step, at the fixed rate
    lift->SetVelocity({0, 1.5f * std::sin(clock += dt)});
    player.update(dt);
});

void frame(float seconds) {
    readButtons();                                     // 1. inputs
    const FixedStepResult result = engine.advance(seconds);    // 2. steps
    applyWhatHappened();                               // 3. rules
    draw(body->GetInterpolatedPosition(result.interpolationAlpha),   // 4. picture
         body->GetInterpolatedOrientation(result.interpolationAlpha));
}
```

Forces and velocities you set per step belong in `setBeforeStep`, or they depend on
the frame rate. The interpolated pose lies between the last two steps. Without it,
motion stutters whenever the frame rate and the step rate differ.

The world cannot change while it steps. Collision callbacks should note what
happened, and the game acts on it after `advance`: see `collected` and `hurt` in the
example.

## The player

`CharacterController` walks, jumps, climbs steps and slopes, rides moving platforms
and pushes crates. It moves by rules and not by forces, so it answers at once and
never tips over or sticks to a wall.

```cpp
CharacterSettings settings;
settings.walkSpeed = 7;
settings.jumpHeight = 2.5f;
settings.airJumps = 1;
CharacterController player(engine.getWorld(), {0, 2}, settings);

player.move(direction);        // -1 to 1, kept until changed
player.jump();                 // when the button goes down
player.releaseJump();          // when it goes up: a tap is a small hop
player.dropThrough();          // through the one-way platform it stands on
player.update(dt);             // once before each step
```

| To | Use |
| --- | --- |
| Choose an animation | `isGrounded()`, `getVelocity()`, `justJumped()`, `getLandingSpeed()` |
| Wall slide or wall jump | `getWall()`: -1 left, 1 right. Then `setVelocity` |
| Dash, launch pad, knock-back | `setVelocity`. It leaves the ground if the velocity points away from it |
| Respawn | `teleport` |
| Swim or fly | `setSettings` with a lower `gravity` and `maxFallSpeed` while in the water |
| Know what it stands on | `getGround()`, `getGroundNormal()` |
| Pass through some bodies | Collision categories, or `setFilter` |

A jump pressed up to `jumpBuffer` seconds before landing still happens, and one
pressed up to `coyoteTime` after running off a ledge counts as made on the ground.
Set both to 0 to turn that off. `jumpHeight` is the height the feet reach, and
`gravity` is the character's own, independent of the world's.

Its body is kinematic. Dynamic bodies collide with it, it weighs on what it stands on
with `mass`, and it pushes with `pushForce`. Two controllers block each other like
walls; put them in the same negative collision group to let them pass.
Sensors see it, so coins and spikes work as usual. It is meant for things that walk
upright. Cars, balls and ragdolls are better as ordinary dynamic bodies.

## The level

| Thing | How |
| --- | --- |
| Hills and caves | [`Compound::Terrain(points)`](compound-shapes.md#terrain): bodies slide over the joints without catching |
| Tiles | Static boxes edge to edge. They act as [one floor](kinematic-bodies.md#tiled-floors) |
| Concave props | [`Compound::FromOutline`](compound-shapes.md) |
| Moving platform, lift, door | [Kinematic body](kinematic-bodies.md) with a velocity |
| One-way platform | `SetOneWay(true)` |
| Conveyor belt | `SetSurfaceSpeed(2)` |
| Platform that falls once stepped on | `SetStatic(false)` |
| Ice, rubber | `Material` friction and restitution |
| Rope, bridge, chain | [Joints](joints-and-sleeping.md) |
| Breakable joint | `joint->setBreakLimits(maxForce, maxTorque)`, then `onJointBreak` |
| Gears, pulleys, lifts that can stall | [`GearJoint`, `PulleyJoint`, `MotorJoint`](joints-mouse-weld-wheel.md#gear-pulley-and-motor-joints) |
| Coins, checkpoints, spikes | [Sensors](sensors.md) with `SetUserData` |
| Fast bullets | `SetCcdEnabled(true)`, or a ray cast if they are instant |

## Forces

| Thing | How |
| --- | --- |
| Gravity | `addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f}))` |
| Floaty or weightless bodies | `SetGravityScale(0.3f)` |
| Drag on one body | `SetLinearDamping`, `SetAngularDamping` |
| Water | `Buoyancy(lower, upper, density)`: a body floats if its density is lower. `setFlow` makes a current, `setSurface` a tide |
| Wind, fans, air resistance | `Wind(velocity)`, or with a box |
| Small planets | `PointGravity(center, radius, surfaceGravity)`; `getOrbitSpeed(distance)` |
| Top-down friction | `MotorJoint` to a static body with `correction` 0 |
| Explosions | `Explode(engine, {center, radius, impulse})` returns who was hit, how hard and how far away, for damage |

`Buoyancy` treats the water as a box with a flat surface. For water that splashes there
are the [SPH solvers](wcsph-solver.md), which cost far more.

## What happened

Listen with `ICollisionListener`, or ask `World::getContacts()` after a step. Each
event says which bodies, which parts of a compound, where, and how hard:

- `approachSpeed` is the closing speed at the touch. Use it for the volume of a
  thud or for fall damage.
- `impulse` is what the contact delivered during the step. Use it for damage from
  weight and crushing. A resting contact has a small one every step.

To decide whether two bodies collide, use
[categories, groups or a filter](collision-filtering.md). To change how a contact
behaves for one step, `World::setPreSolve` can disable it or alter its friction,
restitution or surface speed.

## Asking the world

[Queries](spatial-queries.md) answer without a step: `RayCastNearest` for line of
sight and lasers, `QueryShape` for a sword swing, `ShapeCastNearest` for "does it fit
through there", `QueryAABB` for what is on screen, `ClosestPoint` for homing. Pass
`filter.ignore = body` to leave out the one that asks.

## Saving, rewinding, netcode

`World::saveState()` keeps every body's motion and the solver's memory.
`restoreState` followed by the same steps repeats them exactly, in the same build on
the same machine. A `CharacterController` keeps its own state: copy it beside the
world's. Bodies added after the save leave the world on restore and removed ones
return. Settings such as masses, filters and motors are not part of the state, and
neither are force generators, so keep those yourself.

This is an in-memory object. A save file should hold your own description of the level.
Different compilers or processors can differ in the last bits, so lockstep networking
between unlike machines needs corrections from a server.

## Seeing what the physics sees

Implement `DebugDraw`'s three drawing calls with your renderer and call
`DrawWorld(engine, draw)` after your own drawing. Bodies, joints and contacts appear
over the game. `bounds`, `centers` and `velocities` add more.

## Performance

- Set `enableSleeping` in the [configuration](simulation-configuration.md): bodies at
  rest cost almost nothing until something touches them. Off by default.
- One `Terrain` is cheaper than hundreds of separate static boxes, and a body on it
  only pays for the segments near it.
- Remove what left the level. Bodies that fall forever keep being simulated.
- CCD is for small fast things. Leave it off elsewhere.
- Queries and characters skip what is out of their reach. Rays that end where they need
  to are cheaper than rays across the whole level.
- [Reference timings](getting-started.md#performance).

## In JavaScript

The [npm package](webassembly.md#npm-package) has a small platform game to copy, in
`starter/`, and TypeScript types. The same things as above are there, with factories that
return handles. Every handle is deleted once.
There is no `setBeforeStep`: step in a loop of your own when something has to happen
before each step.

```javascript
import createPhysicsEngine from '2d-physicsengine';

const physics = await createPhysicsEngine();
const engine = new physics.Engine();
physics.addGravity(engine, {x: 0, y: -9.81});
engine.enableCollisionEvents(true);

const line = new physics.PointList();
for (const [x, y] of [[-10, 0], [5, 0], [9, 2], [30, 2]]) line.add({x, y});
const hills = physics.createTerrain(line, 2, false);
const stone = {density: 1, restitution: 0, staticFriction: 0.8, dynamicFriction: 0.6};
const ground = physics.createRigidBody(hills, stone, {x: 0, y: 0}, true);
engine.addBody(ground);
line.delete(); hills.delete();

const settings = physics.defaultCharacterSettings();
settings.jumpHeight = 2.5;
const player = physics.createCharacter(engine, {x: 0, y: 2}, settings);

const dt = engine.getSimulationConfig().fixedTimeStep;
let late = 0;
function frame(seconds, buttons) {
    player.move(buttons.right - buttons.left);
    if (buttons.jumpPressed) player.jump();
    if (buttons.jumpReleased) player.releaseJump();
    for (late = Math.min(late + seconds, 0.1); late >= dt; late -= dt) {
        player.update(dt);
        engine.stepFixed();
    }
    const events = engine.takeCollisionEvents();
    try {
        for (let i = 0; i < events.size(); ++i) { /* coins, damage, sounds */ }
    } finally { events.delete(); }
    return player.getBody().getInterpolatedPosition(late / dt);
}
```

[WebAssembly](webassembly.md#game-features) lists the names.
