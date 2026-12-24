#ifndef CONTACT_SETTINGS_H
#define CONTACT_SETTINGS_H

#include "collision_manifold.h"

namespace PhysicsEngine {
    // How one contact is solved this step. A pre-solve callback
    // (World::setPreSolve) may change it before the solve.
    struct ContactSettings {
        // false lets the bodies pass through each other here this step; the
        // contact raises no events.
        bool enabled = true;
        float staticFriction = 0;
        float dynamicFriction = 0;
        float restitution = 0;
        // Speed of the two surfaces past each other that friction aims for
        // (RigidBody::SetSurfaceSpeed of both bodies, summed).
        float surfaceSpeed = 0;
    };

    // Geometric mean of the frictions, the larger restitution, and the sum of
    // the surface speeds.
    ContactSettings DefaultContactSettings(const RigidBody& a, const RigidBody& b);
}

#endif // CONTACT_SETTINGS_H
