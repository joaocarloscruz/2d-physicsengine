#pragma once
// Engine-internal narrow phase over the parts of compound bodies.
#include "physics/core/collisions/collision_manifold.h"
#include "physics/core/rigidbody.h"
#include <cstddef>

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
}
}
