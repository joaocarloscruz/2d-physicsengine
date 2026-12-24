#ifndef EXPLOSION_H
#define EXPLOSION_H

#include "spatial_queries.h"
#include <vector>

namespace PhysicsEngine {
    struct Explosion {
        Vector2 center;
        float radius = 1.0f;
        // Impulse (N s) per metre of body width facing the centre. It falls
        // linearly to zero at the radius, measured to the nearest point.
        float impulse = 1.0f;
        // Static bodies shield what is behind them.
        bool blockedByStatics = true;
        QueryFilter filter;
    };

    struct BlastHit {
        RigidBodyPtr body;
        float distance = 0;  // from the centre to the nearest point
        Vector2 impulse;     // what it was given
    };

    // Pushes every dynamic body in reach away from the centre, once, at its
    // nearest point, and returns them in order of id, for damage and effects.
    // Call it between steps. A negative impulse pulls inwards.
    std::vector<BlastHit> Explode(World& world, const Explosion& explosion);
    std::vector<BlastHit> Explode(Engine& engine, const Explosion& explosion);
}

#endif // EXPLOSION_H
