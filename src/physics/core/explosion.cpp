#include "physics/core/explosion.h"
#include "physics/core/world.h"
#include "collisions/part_collision.h"
#include "engine.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace PhysicsEngine {
std::vector<BlastHit> Explode(World& world, const Explosion& blast) {
    if (!std::isfinite(blast.radius) || blast.radius <= 0 || !std::isfinite(blast.impulse))
        throw std::invalid_argument("An explosion needs a positive radius and a finite impulse.");
    std::vector<BlastHit> hits;
    for (const RigidBodyPtr& body : QueryCircle(world, blast.center, blast.radius, blast.filter)) {
        if (body->IsStatic() || body->IsSensor()) continue;
        const Vector2 nearest = ClosestPoint(*body, blast.center);
        double x = double(nearest.x) - blast.center.x, y = double(nearest.y) - blast.center.y;
        const double distance = std::hypot(x, y);
        if (blast.blockedByStatics && distance > 0) {
            QueryFilter walls;
            walls.includeSensors = false;
            walls.accept = [](const RigidBody& other) { return other.IsStatic() && !other.IsOneWay(); };
            // Up to just short of the body, which may be leaning on a wall. A
            // blast inside a wall is not stopped by that wall.
            const Vector2 end = blast.center + (nearest - blast.center) * 0.999f;
            bool shielded = false;
            for (const auto& wall : RayCastAll(world, blast.center, end, walls)) shielded = shielded || wall.hit.fraction > 0;
            if (shielded) continue;
        }
        Vector2 at = nearest;
        double length = distance;
        if (length < 1e-6) { // the centre is inside: push from it through the body's own
            x = double(body->position.x) - blast.center.x;
            y = double(body->position.y) - blast.center.y;
            length = std::hypot(x, y);
            at = body->position;
            if (length < 1e-6) { x = 0; y = length = 1; }
        }
        const Vector2 out{static_cast<float>(x / length), static_cast<float>(y / length)}, across{-out.y, out.x};
        const double width = Detail::Support(*body, across) + Detail::Support(*body, across * -1.0f);
        const double strength = blast.impulse * width * std::max(0.0, 1 - distance / blast.radius);
        const Vector2 impulse = out * static_cast<float>(strength);
        body->ApplyImpulseAt(impulse, at);
        hits.push_back({body, static_cast<float>(distance), impulse});
    }
    return hits;
}
std::vector<BlastHit> Explode(Engine& engine, const Explosion& blast) { return Explode(engine.getWorld(), blast); }
}
