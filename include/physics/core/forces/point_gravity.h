#ifndef POINT_GRAVITY_H
#define POINT_GRAVITY_H

#include "../force_generator.h"

namespace PhysicsEngine {
    // Gravity towards a point, for small planets and orbits. At distance d
    // the acceleration is surfaceGravity * (radius / d)^2, and inside the
    // radius it falls linearly to zero at the centre, as in a uniform planet.
    // A negative surfaceGravity repels. Times each body's gravity scale.
    // In a world it is evaluated where the body will be halfway through the
    // step, which keeps orbits closed.
    class PointGravity : public IForceGenerator {
    public:
        // range > 0 limits it to bodies whose centre is that close.
        PointGravity(const Vector2& center, float radius, float surfaceGravity, float range = 0.0f);
        void applyForce(RigidBody* body) override;
        void prepareStep(float deltaTime) override { stepDuration = deltaTime; }
        Vector2 getCenter() const { return center; }
        void setCenter(const Vector2& next);
        // Speed of a circular orbit at this distance from the centre.
        double getOrbitSpeed(double distance) const;

    private:
        double accelerationAt(double distance) const;
        Vector2 center;
        float radius, surfaceGravity, range;
        float stepDuration = 0;
    };
}

#endif // POINT_GRAVITY_H
