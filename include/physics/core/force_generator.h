#ifndef FORCE_GENERATOR_H
#define FORCE_GENERATOR_H

#include "rigidbody.h"

namespace PhysicsEngine {
    // This is the interface that all force generators will implement.
    class IForceGenerator {
    public:
        virtual ~IForceGenerator() = default;

        virtual void applyForce(RigidBody* body) = 0;

        // Called before applyForce with the duration of the step the force
        // will act for, for forces that depend on it.
        virtual void prepareStep(float deltaTime) { (void)deltaTime; }
    };
}

#endif // FORCE_GENERATOR_H
