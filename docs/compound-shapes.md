# Compound shapes and terrain

`Circle`, `Polygon` and `Capsule` are convex. `Compound` joins several into one shape,
for a hammer, an L, a concave outline or the ground of a whole level.

```cpp
// A hammer from parts, each placed in the hammer's own frame.
Compound hammer({CompoundPart::Of(Polygon::MakeBox(0.2f, 2)),
                 CompoundPart::Of(Polygon::MakeBox(1, 0.5f), {0, 1.2f})});
// A concave outline, in either winding, cut into convex pieces.
Compound star = Compound::FromOutline(corners);

world.addBody(std::make_shared<RigidBody>(hammer, material, Vector2{0, 5}));
```

It is one rigid body: one pose, one mass, one id. Everything that works with a body
works with a compound one: contacts, joints, sensors, CCD, queries, sleeping, export.

## Mass and centre

A body turns about its position, so a compound moves its parts to put their centre of
mass at the local origin. `GetOffset()` says where that point was in the frame you gave
the parts in. To keep a drawing in place, put the body at `origin + GetOffset()` and
draw the sprite at `body->GetWorldPoint(-shape.GetOffset())`. Pass `recenter = false`
to keep the parts where they are, which is what static bodies want.

Mass is spread evenly over the areas of the parts. Parts that overlap count twice
there, so let them touch and not overlap when mass matters. All parts share the body's
material.

## Which part was hit

`CollisionEvent::partA` and `partB` are the indices of the parts that touch. Each pair
of parts has its own Begin, Persist and End, so a body lying on two parts of the ground
has two contacts. For "is it touching at all", count Begins minus Ends per pair of
bodies, or ask `World::getContacts(body)`.

`FromOutline` chooses the pieces itself. `Decompose` returns them if you need to know
them. Both throw `std::invalid_argument` for fewer than three corners, an outline that
crosses itself or one without area.

## Terrain

```cpp
std::vector<Vector2> line{{-20, 0}, {0, 0}, {5, 2}, {12, 1}, {40, 1}};
auto ground = std::make_shared<RigidBody>(Compound::Terrain(line, 2), rock, Vector2{}, true);
```

Solid ground under a line of points. The surface is on the left of the direction of
travel, so points from left to right face up and points from right to left make a
ceiling. `thickness` is how deep the ground goes: 1 to 3 m stops most things from
tunnelling through. `closed = true` joins the last point to the first: a loop of points
going counterclockwise is a cave with the surface inside, a clockwise one an island with
the surface outside.

Bodies slide over the joints between segments without catching, as on
[tiled floors](kinematic-bodies.md#tiled-floors). Terrain is for static bodies and is
never recentred.

A body only pays for the segments it touches, however long the ground is, so make
segments about as long as the bodies on them, or longer. The limit is 65535 parts.

## Limits

- Parts of the same body never collide with each other.
- The [fluid solvers](fluid-rigid-coupling.md) reject compound bodies. `Buoyancy`
  takes them.
- A moving compound tests its parts one by one. Keep moving ones to tens of parts.
- Shapes cannot change after creation. To break something, remove its body and add
  the pieces.

## JavaScript

```javascript
const builder = new physics.CompoundBuilder();
builder.add(handleShape, {x: 0, y: 0}, 0);
builder.add(headShape, {x: 0, y: 1.2}, 0);
const hammer = builder.build(true);          // recentre

const points = new physics.PointList();
points.add({x: 0, y: 0}); /* ... */
const star = physics.createConcave(points, true);
const ground = physics.createTerrain(points, 2, false);
```

Delete the builder, the list, the parts and the shapes once the bodies exist.
