# Kinematic bodies, fixed rotation and tiled floors

## Kinematic bodies

A kinematic body moves by its own velocity and cannot be pushed: a moving
platform, a lift, a door, a spinning blade. Build it as a static body and turn
the flag on:

```cpp
auto lift = std::make_shared<RigidBody>(Polygon::MakeBox(4, 0.5f), Material{},
                                        Vector2{0, 0}, true);
lift->SetKinematic(true);
world.addBody(lift);

// every frame, before world.step():
lift->SetVelocity({0, 1.5f * std::sin(time)});
```

`IsStatic()` stays true: the body has infinite mass and ignores forces, contacts
and joints. `SetKinematic(true)` on a body that was built as dynamic throws
`std::logic_error`.

| Situation | Behaviour |
| --- | --- |
| Movement | Each step moves the pose by `velocity * dt` and `angularVelocity * dt`. The engine never changes the velocity. |
| Riders | Contacts and friction use the platform's velocity, so it carries what stands on it, within the friction it has. |
| Sleeping | A moving kinematic body wakes the bodies it touches or is jointed to, and they stay awake while it moves. |
| Joints | It can be either end of any joint, as a static body can. |
| CCD | Swept with its motion against bodies that have CCD on. |
| Static and other kinematic bodies | No collision. It passes through them. |
| A body crushed between it and a static one | Both cannot be satisfied, so the body ends up overlapping. Stop the platform in game code if that matters. |

To reach a target pose, set the velocity to `(target - position) / dt`.
`SetPosition` teleports: riders are left behind.

For a conveyor belt, `SetSurfaceSpeed(speed)` drives what touches a body along its
surface, clockwise around it, so a positive speed moves what lies on top towards +x. It
works on any body, moving or not. (A static body with a velocity but without the
kinematic flag does the same in one fixed direction.)

`SetStatic` changes a body's kind later: `SetStatic(false)` lets a platform fall once it
was stepped on, and `SetStatic(true)` freezes a dynamic body where it is.

For a player, see [`CharacterController`](making-a-game.md#the-player). It is a kinematic
body that comes with walking, jumping, steps and slopes.

With the legacy step order (`enableSpeculativeContacts = false`), stacked bodies
that have CCD on can creep over each other under a sideways load, on a platform or
a slope. Use the default order for them.

In JavaScript the methods are `body.setKinematic(true)` and `body.isKinematic()`.

## Fixed rotation

`body->SetFixedRotation(true)` keeps a dynamic body from turning, which is what a
player character usually needs. It is still pushed, slowed by friction and moved by
joints. Its inverse inertia is zero (`GetInertia()` keeps the shape's value), so
torques and off-centre hits do not spin it, and `SetAngularVelocity` leaves it at
zero. The current orientation is kept, and `SetOrientation` still works.

It works with every joint. Between two bodies that cannot turn, a joint's angular
parts (a weld's angle, a hinge's motor and limits) have nothing to act on and do
nothing.

In JavaScript the methods are `body.setFixedRotation(true)` and
`body.hasFixedRotation()`.

## Tiled floors

A floor made of several static bodies placed edge to edge acts as one surface. A
body sliding over it does not catch on the seams, with or without CCD, in both step
orders.

Within a step, a contact with a static body is dropped when all of this holds:

- the moving body also touches another static polygon, the support;
- the contact lies on that support, within a quarter of `penetrationSlop`;
- the whole static body is behind the support's contact face;
- both static bodies have the same velocity.

Such a body cannot be an obstacle. A step up, a wall or an uphill ramp rises above
the face and keeps its contact. A large body or a fast one can reach several tiles
in a step, so the support grows from neighbour to neighbour.

Tiles that are not flush are real steps, and a sharp-edged box stops at one. Give
characters a capsule or circle shape if the level has small steps.
