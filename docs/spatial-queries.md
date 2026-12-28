# Native point, circle overlap and finite sweep queries

Include `physics/physics.h` (or `physics/core/spatial_queries.h`) and link the
installed `PhysicsEngine::Engine` target. Queries support every shape without
requiring narrow-phase headers.

Every scene query below accepts either `World` or `Engine`. The overloads use
the same scans and return the same retained bodies and copied geometry; no
access to Engine's private World is required.

```cpp
using namespace PhysicsEngine;
World world;
auto body = std::make_shared<RigidBody>(Circle(1), Material{}, Vector2{2, 0});
world.addBody(body);

bool inside = ContainsPoint(*body, {2, 0});
auto bodies = QueryPoint(world, {2, 0});
bool touching = OverlapsCircle(*body, {3.5f, 0}, 0.5f);
auto disks = QueryCircle(world, {3.5f, 0}, 0.5f);
auto nearest = RayCastNearest(world, {0, 0}, {4, 0});
auto all = RayCastAll(world, {0, 0}, {4, 0});
auto circleHit = SweepCircleNearest(world, {0, 0}, {4, 0}, 0.5f);
auto circleHits = SweepCircleAll(world, {0, 0}, {4, 0}, 0.5f);
if (circleHit) {
    // fraction=.125, center=(.5,0), target contactPoint=(1,0), normal=(-1,0)
    SweptCircleHit geometry = circleHit->hit;
}
if (nearest) {
    // fraction=0.25, point=(1,0), normal=(-1,0)
    RigidBodyPtr retained = nearest->body;
    RayHit geometry = nearest->hit;
}

// Query a shape directly without constructing a body:
Polygon box = Polygon::MakeBox(2, 2);
auto hit = RayCast(box, {0, 0}, {4, 0}, Vector2{2, 0}, 0.0f);
```

## Geometry and boundary semantics

`ContainsPoint(shape, point, position={}, orientation=0)` and
`RayCast(shape, start, end, position={}, orientation=0)` accept a shape's
world position and angle in radians. The corresponding body overloads use its
current position and orientation. Polygon vertices keep their original local
coordinates, including offsets from the origin; they are rotated and translated
without recentering. Both clockwise and counterclockwise polygons work.

`OverlapsCircle(shape, center, radius, position={}, orientation=0)` and its body
overload test a closed disk. Radius must be finite and nonnegative. Contact,
complete containment and partial overlap all count. Circle targets use the sum
of radii; convex polygon targets use containment or distance to finite edges,
including their endpoint corners. This is the rounded expansion of the target,
rather than the larger intersection of offset edge half-planes. Radius zero
delegates to `ContainsPoint`, preserving boundary semantics exactly.
`QueryCircle(world, center, radius, filter={})` returns all overlapping body
handles in stable ID order, with the same filtering and retained ownership as
`QueryPoint`. Radius is validated even with an empty world or no matching bodies.

Containment includes edges and vertices. A ray is the **closed finite segment**
from `start` to `end`; hits beyond either endpoint are excluded. Its first
contact returns `std::optional<RayHit>` with:

- `fraction`: double parameter in [0,1] along the segment.
- `point`: world contact point.
- `normal`: outward unit surface normal for a start outside the shape.

Tangency and endpoint contact count as hits. For polygon corner entry, the
normal belongs to the lowest stored edge index among equally timed entry faces;
it is a face normal, rather than an averaged corner normal.

A start **inside or on the boundary** immediately hits with fraction zero,
point equal to `start`, and normal (0,0), independent of the ray's direction.
This includes zero-length segments. A zero-length segment outside the shape
returns no hit. These are containment results and do not search for an exit face.

`SweepCircle(shape, start, end, radius, position={}, orientation=0)` and its
body overload find the first contact along a **closed linear center path**.
The radius stays constant. Circle targets use a disk expanded by the query radius;
polygon targets use finite outward-offset edges and circular vertex corners,
the actual rounded Minkowski expansion. A diagonal path can miss a rounded
corner even when it crosses the intersection of expanded edge half-planes.
The result is `std::optional<SweptCircleHit>`:

- `fraction`: double center-path parameter in [0,1].
- `center`: moving circle's world center at contact.
- `contactPoint`: world point on the target surface.
- `normal`: outward unit target normal, pointing from the target toward `center`.

Outside starts include tangency and endpoint contact. If the disk initially
overlaps **or touches** the target, it returns fraction zero, `center=start`,
`contactPoint=start` and normal (0,0). This intentionally reports containment,
so its `contactPoint` need not lie on the target surface. Outside zero-motion
queries miss. Radius zero delegates to `RayCast` exactly: center and contactPoint
both equal its point, with identical fractions and corner-normal conventions.
Circle target orientation has no geometric effect, though it must still be finite.

For positive radius, exact feature-parameter ties select finite offset edges
before circular vertices, each in stored index order. No epsilon merges distinct
parameters. Normals at rounded corners are radial; face normals remain outward.
Geometry is calculated near target features instead of interpolating huge
endpoints, then converted to checked finite float vectors. At extreme scales
the reported double fraction may collapse distinct events; the independently
constructed feature contact can still retain local geometry. The numerical
conditioning limits below also apply to overlaps and sweeps.

Coordinates, shape position and orientation must be finite. Invalid numeric
arguments or unsupported shape subclasses throw `std::invalid_argument`.
World helpers validate query coordinates even when the world is empty or the
filter excludes every body. They validate the transforms of bodies that pass
the filter; unrelated velocity/material state is not used.

Geometry and fractions use double intermediates to avoid overflow from float
coordinate subtraction, squared distances and cross products. Returned
`Vector2` points/normals still use floats. A reported fraction can round at
extreme scales even when the contact point remains distinguishable; ordering
uses the reported double fractions, with no epsilon-based merging.

Double precision does not provide exact arithmetic for arbitrary extreme input.
Nearly cancelling line-offset products can lose a small displacement relative
to enormous endpoints, so a poorly conditioned ray can miss a small target or
report an inaccurate contact. Prefer coordinates and segment lengths suited to
the target's scale. Derived points/normals that cannot be represented as finite
`Vector2` values throw `std::overflow_error` before conversion.

## World results, filtering and ownership

`QueryPoint` returns all containing `RigidBodyPtr` handles in ascending stable
body ID order. `RayCastAll` returns one `WorldRayHit` per intersected body,
ordered by hit fraction, then stable body ID for exact fraction ties.
`RayCastNearest` returns the first result under the same ordering, or
`std::nullopt`. Static and sleeping bodies are included. Results are not
truncated and do not depend on registration order.

`SweepCircleAll` returns one `WorldSweptCircleHit` per matching body, sorted by
reported fraction then stable ID. `SweepCircleNearest` uses exactly that ordering
in a single scan and returns nullopt on a miss. Both validate the path and radius
before scanning, including empty or fully filtered worlds. Their body handles
retain ownership after removal and their geometry is a value snapshot.

Each point result and `WorldRayHit::body` retains shared ownership, so a body
remains accessible after removal, `clearBodies()`, or World destruction.
The hit geometry is a value snapshot; the retained body may later move.

All world helpers accept an optional `QueryFilter{categoryBits, maskBits}`.
Like collision filtering, both bit intersections must be nonzero:

```cpp
(body.GetCollisionCategoryBits() & filter.maskBits) != 0 &&
(filter.categoryBits & body.GetCollisionMaskBits()) != 0
```

The default category and mask are both `0xFFFFFFFF`, admitting every body
whose category and mask are nonzero. For example, a query with category 4 and
mask 2 includes a category-2 body only if that body's mask also accepts 4.
Zero category or mask excludes all bodies. Shape/body queries apply no filter.

World queries look at every body, but one that is out of reach costs only a comparison
with its bounding circle: a ray through 1000 bodies took 7 µs where this was measured.
The exact test for the bodies that remain costs O(vertices), or for a compound body
O(vertices of the parts near the query). There is no index that could go stale after
you move a body, and no implicit vertex or result limit.
Queries do not advance the simulation or rely on its broad-phase pairs. Simulation objects
remain unsynchronized; do not mutate a World concurrently with queries.
They do not enable circle CCD in `World::step`, and moving shapes keep their angle.

## Shapes, boxes and the nearest point

```cpp
// What does the sword hit? Any shape at a pose, including a Compound.
auto struck = QueryShape(world, Capsule(0.6f, 0.15f), hand, angle);
// Does the crate fit through there? A shape moved along a straight path.
QueryFilter others;
others.ignore = crate.get();
auto blocked = ShapeCastNearest(world, *crate->shape, crate->position, crate->orientation, {5, 0}, others);
if (blocked) stopAt(blocked->hit.position);
// What is on screen? Bounding boxes only.
auto visible = QueryAABB(world, cameraLow, cameraHigh);
// Where to aim, and how far that is.
Vector2 target = ClosestPoint(*enemy, muzzle);
```

`ShapeCastAll` sorts like the ray queries. A shape that overlaps its target at the start
hits at fraction 0 with a zero normal. Hits are found iteratively, within 1e-5 of the
shapes' size. `ShapeCast` and `Overlaps` do the same for one body or two shapes.

`QueryFilter` has three more fields, for every query: `ignore` leaves out one body,
usually the one that asks. `includeSensors = false` skips sensors. `accept` is a
function that decides for each body.

A [compound](compound-shapes.md) answers for the union of its parts.

## JavaScript queries and result ownership

The WASM module provides `queryPoint(engine, point, filter?)`,
`queryCircle(engine, center, radius, filter?)`, `rayCastAll` / `rayCastNearest`
`(engine, start, end, filter?)`, and `sweepCircleAll` / `sweepCircleNearest`
`(engine, start, end, radius, filter?)`. They use the native Engine overloads
and the geometry, sorting and filtering rules above. A supplied filter must
contain both `categoryBits` and `maskBits`, each a finite integer in
`[0, 4294967295]`. Invalid or fractional values are rejected before unsigned
conversion. Omit the filter for the native all-bits defaults.

All functions return an **owned result collection**, including nearest queries
(size zero on a miss, one on a hit). Release every collection with `.delete()`.
Collections expose `.size()`, `.getBodyId(index)` and `.getBody(index)`.
IDs are exact JavaScript `BigInt` values, matching `RigidBody.getId()`; convert
them to strings for JSON. Indices must be finite nonnegative integers smaller
than the result size. Ray and sweep collections also expose `.getHit(index)`.

```js
const results = physics.sweepCircleNearest(engine,
    {x: 0, y: 0}, {x: 4, y: 0}, 0.5);
try {
    if (results.size()) {
        const id = results.getBodyId(0);
        const hit = results.getHit(0); // Plain copied object; no delete().
        console.log(id.toString(), hit.fraction, hit.contactPoint);
        const body = results.getBody(0); // Explicit shared-ownership handle.
        try { console.log(body.getPosition()); }
        finally { body.delete(); }
    }
} finally { results.delete(); }
```

Hit objects and their nested vectors are independent snapshots. Editing one or
moving its body does not alter stored hit geometry. Collections retain bodies
after removal, `engine.clearBodies()`, Engine deletion, or deletion of earlier
JavaScript body handles. A handle returned by `getBody` independently retains
that body after collection deletion and must itself be deleted. No borrowed
native arrays or live memory views are exposed. Result classes are created by
the query functions, not constructed directly.

`queryAABB(engine, lower, upper, filter?)`, `queryShape(engine, shape, position, angle,
filter?, ignoredBody?)`, `shapeCastAll` and `shapeCastNearest(engine, shape, start,
angle, translation, filter?, ignoredBody?)` follow the same rules.
`rayCastNearest(engine, start, end, filter, ignoredBody)` leaves one body out, and
`closestPoint(body, point)` returns a plain point.
