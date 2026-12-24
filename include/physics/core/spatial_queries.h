#pragma once

#include "physics/core/shape.h"
#include "physics/core/types.h"
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace PhysicsEngine {
class World;
class Engine;

// Query categories and masks use the same mutual agreement as body collisions.
// The default accepts every body whose category and mask are both nonzero.
struct QueryFilter {
    std::uint32_t categoryBits = 0xFFFFFFFFu;
    std::uint32_t maskBits = 0xFFFFFFFFu;
    // Left out of the result: usually the body that is asking.
    const RigidBody* ignore = nullptr;
    bool includeSensors = true;
    // When set, only bodies it returns true for.
    std::function<bool(const RigidBody&)> accept = {};
};

struct RayHit {
    double fraction = 0; // Parameter on the closed segment [start, end].
    Vector2 point;
    Vector2 normal; // Outward unit normal; zero for an initially contained start.
};

struct WorldRayHit {
    RigidBodyPtr body; // Retained ownership, valid after removal from the World.
    RayHit hit;
};

struct SweptCircleHit {
    double fraction = 0; // Parameter of the moving center on [start, end].
    Vector2 center;
    Vector2 contactPoint; // Point on the target, except the initial-overlap convention.
    Vector2 normal; // Outward target normal, pointing toward the moving center.
};

struct WorldSweptCircleHit {
    RigidBodyPtr body; // Retained ownership; geometry is a value snapshot.
    SweptCircleHit hit;
};

struct ShapeHit {
    double fraction = 0; // Parameter of the moving shape's path.
    Vector2 position;    // Position of the moving shape there.
    Vector2 point;       // Contact point.
    Vector2 normal;      // From the target toward the moving shape; zero for an overlap at the start.
};

struct WorldShapeHit {
    RigidBodyPtr body;
    ShapeHit hit;
};

// Circle, convex Polygon, Capsule and Compound queries. A Compound answers for
// the union of its parts, the earliest hit counting (the first part on ties). Polygon vertices remain in their
// original local frame, including an offset from the origin; position/orientation
// supply the body's world transform. Boundary points are contained. Capsule
// ray and sweep ties prefer its +y then -y local side, then its -x then +x cap.
bool ContainsPoint(const Shape& shape, Vector2 point,
    Vector2 position = {}, float orientation = 0);
bool ContainsPoint(const RigidBody& body, Vector2 point);

// Closed disk overlap, including boundary contact. Radius must be finite and
// nonnegative; zero radius delegates to ContainsPoint for identical semantics.
bool OverlapsCircle(const Shape& shape, Vector2 center, float radius,
    Vector2 position = {}, float orientation = 0);
bool OverlapsCircle(const RigidBody& body, Vector2 center, float radius);

// First contact with a finite segment, including both endpoints and tangency.
// A contained start (also a zero-length contained segment) returns fraction 0,
// point=start, normal=(0,0). An outside zero-length segment has no hit.
// Polygon corner normals use the lowest stored edge index among entry faces.
std::optional<RayHit> RayCast(const Shape& shape, Vector2 start, Vector2 end,
    Vector2 position = {}, float orientation = 0);
std::optional<RayHit> RayCast(const RigidBody& body, Vector2 start, Vector2 end);

// First contact of a disk on a closed linear center path. Polygon expansion has
// finite offset edges and circular corners. Initially overlapping/touching disks
// return fraction=0, center=contactPoint=start, normal=(0,0). Outside zero motion
// misses. Radius zero delegates RayCast (including its polygon corner normals).
// Exact feature ties prefer stored edges, then stored vertices, in index order.
std::optional<SweptCircleHit> SweepCircle(const Shape& shape, Vector2 start,
    Vector2 end, float radius, Vector2 position = {}, float orientation = 0);
std::optional<SweptCircleHit> SweepCircle(const RigidBody& body, Vector2 start,
    Vector2 end, float radius);

// Whether two shapes overlap or touch, each at its own pose. Any shapes.
bool Overlaps(const Shape& a, Vector2 positionA, float angleA,
    const Shape& b, Vector2 positionB, float angleB);

// Point of the body's outline closest to `point`, or `point` itself inside it.
Vector2 ClosestPoint(const RigidBody& body, Vector2 point);

// First contact of a shape that moves from start by `translation` at a fixed
// angle: will this door, crate or character fit through? Found iteratively,
// within 1e-5 of the shapes' size, for every pair of shapes.
std::optional<ShapeHit> ShapeCast(const RigidBody& target, const Shape& shape, Vector2 start,
    float angle, Vector2 translation);

// Linear scans of the current body transforms; no result limit or broad phase.
// Point results sort by ID; ray results sort by (fraction, ID), without epsilon
// ties. Static and sleeping bodies participate. Inputs must be finite, even in
// an empty world; relevant invalid body transforms throw invalid_argument.
std::vector<RigidBodyPtr> QueryPoint(const World& world, Vector2 point,
    QueryFilter filter = {});
// All overlapping bodies, in stable ID order, with retained ownership.
std::vector<RigidBodyPtr> QueryCircle(const World& world, Vector2 center,
    float radius, QueryFilter filter = {});
std::vector<WorldRayHit> RayCastAll(const World& world, Vector2 start, Vector2 end,
    QueryFilter filter = {});
std::optional<WorldRayHit> RayCastNearest(const World& world, Vector2 start,
    Vector2 end, QueryFilter filter = {});
std::vector<WorldSweptCircleHit> SweepCircleAll(const World& world, Vector2 start,
    Vector2 end, float radius, QueryFilter filter = {});
std::optional<WorldSweptCircleHit> SweepCircleNearest(const World& world,
    Vector2 start, Vector2 end, float radius, QueryFilter filter = {});

// Engine overloads share exactly the same scans, filtering and ownership rules.
std::vector<RigidBodyPtr> QueryPoint(const Engine& engine, Vector2 point, QueryFilter filter = {});
std::vector<RigidBodyPtr> QueryCircle(const Engine& engine, Vector2 center, float radius, QueryFilter filter = {});
std::vector<WorldRayHit> RayCastAll(const Engine& engine, Vector2 start, Vector2 end, QueryFilter filter = {});
std::optional<WorldRayHit> RayCastNearest(const Engine& engine, Vector2 start, Vector2 end, QueryFilter filter = {});
std::vector<WorldSweptCircleHit> SweepCircleAll(const Engine& engine, Vector2 start,
    Vector2 end, float radius, QueryFilter filter = {});
std::optional<WorldSweptCircleHit> SweepCircleNearest(const Engine& engine, Vector2 start,
    Vector2 end, float radius, QueryFilter filter = {});

// Bodies whose bounds meet the box from lower to upper, such as the camera's
// view. Bounds only, so a slanted body near a corner may be included.
std::vector<RigidBodyPtr> QueryAABB(const World& world, Vector2 lower, Vector2 upper, QueryFilter filter = {});
// Bodies that overlap a shape: a sword swing, room for a building.
std::vector<RigidBodyPtr> QueryShape(const World& world, const Shape& shape, Vector2 position,
    float angle = 0, QueryFilter filter = {});
std::vector<WorldShapeHit> ShapeCastAll(const World& world, const Shape& shape, Vector2 start,
    float angle, Vector2 translation, QueryFilter filter = {});
std::optional<WorldShapeHit> ShapeCastNearest(const World& world, const Shape& shape, Vector2 start,
    float angle, Vector2 translation, QueryFilter filter = {});
std::vector<RigidBodyPtr> QueryAABB(const Engine& engine, Vector2 lower, Vector2 upper, QueryFilter filter = {});
std::vector<RigidBodyPtr> QueryShape(const Engine& engine, const Shape& shape, Vector2 position,
    float angle = 0, QueryFilter filter = {});
std::vector<WorldShapeHit> ShapeCastAll(const Engine& engine, const Shape& shape, Vector2 start,
    float angle, Vector2 translation, QueryFilter filter = {});
std::optional<WorldShapeHit> ShapeCastNearest(const Engine& engine, const Shape& shape, Vector2 start,
    float angle, Vector2 translation, QueryFilter filter = {});
}
