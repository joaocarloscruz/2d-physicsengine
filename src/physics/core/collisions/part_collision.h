#pragma once
// Engine-internal narrow phase over the parts of compound bodies.
#include "physics/core/collisions/collision_manifold.h"
#include "physics/core/rigidbody.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace PhysicsEngine {
namespace Detail {
// The body whose shape is part `index` of `body`, at its current pose: a
// stand-in owned by a compound body, or the body itself otherwise.
RigidBody* PartBody(const RigidBody& body, std::size_t index);
// CheckCollision without its rule that two static bodies never collide.
CollisionManifold CheckShapes(RigidBody* a, RigidBody* b, float margin);
// One pair of parts; the manifold names the bodies themselves and the parts.
CollisionManifold CheckParts(RigidBody* a, std::size_t partA, RigidBody* b, std::size_t partB, float margin);
// Largest coordinate of the body's outline along a unit direction.
double Support(const RigidBody& body, const Vector2& direction);
// Bounds of each part at the body's current pose. Kept while the body stays.
const std::vector<AABB>& PartBounds(const RigidBody& body);
// The parts whose bounds overlap the box, in ascending order. Long terrain
// costs a binary search and not a scan of all its parts.
void PartsNear(const RigidBody& body, const AABB& box, std::vector<std::size_t>& parts);
// Radius around the body's origin that holds its whole shape at any angle.
inline double Reach(const RigidBody& body) { return body.reach; }

// The region a query looks at: the box around a path from `start` to `end`,
// grown by `margin`. Rejects far bodies from their bounding circle alone,
// which costs a few operations each and needs nothing kept up to date.
struct Region {
    Region(Vector2 start, Vector2 end, double margin)
        : x(start.x), y(start.y), dx(double(end.x) - start.x), dy(double(end.y) - start.y),
          lowX(std::min(start.x, end.x)), lowY(std::min(start.y, end.y)),
          highX(std::max(start.x, end.x)), highY(std::max(start.y, end.y)),
          margin(margin), length(std::hypot(dx, dy)) {
        scale = std::max({std::abs(lowX), std::abs(lowY), std::abs(highX), std::abs(highY)}) + margin;
    }
    // Only ever wrongly true. True as well for a pose that is not finite, so
    // that the exact test gets to report it.
    bool mayTouch(const RigidBody& body) const {
        const double px = body.position.x, py = body.position.y;
        // Rounding of the exact tests, which work in float world coordinates.
        const double r = Reach(body) + margin + 1e-6 * (1 + scale + std::abs(px) + std::abs(py));
        if (!(std::abs(px) <= Largest && std::abs(py) <= Largest) || !std::isfinite(body.orientation)) return true;
        if (px + r < lowX || px - r > highX || py + r < lowY || py - r > highY) return false;
        return std::abs(dx * (py - y) - dy * (px - x)) <= r * length + 1e-12 * scale * scale || length == 0;
    }
    AABB box() const {
        const double pad = margin + 1e-6 * (1 + scale);
        AABB result;
        result.min = {static_cast<float>(lowX - pad), static_cast<float>(lowY - pad)};
        result.max = {static_cast<float>(highX + pad), static_cast<float>(highY + pad)};
        return result;
    }
private:
    static constexpr double Largest = std::numeric_limits<float>::max();
    double x, y, dx, dy, lowX, lowY, highX, highY, margin, length, scale = 0;
};
}
}
