#ifndef WIND_H
#define WIND_H

#include "../force_generator.h"

namespace PhysicsEngine {
    // Air moving at `velocity` through a box (everywhere by default). Pushes a
    // body with half the air density times the drag coefficient, its width
    // across the flow and the square of the air's speed relative to it. With
    // zero velocity it is air resistance that depends on size and attitude.
    class Wind : public IForceGenerator {
    public:
        explicit Wind(const Vector2& velocity, float airDensity = 1.2f, float dragCoefficient = 1.0f);
        Wind(const Vector2& velocity, float airDensity, float dragCoefficient, const Vector2& lower, const Vector2& upper);
        void applyForce(RigidBody* body) override;
        void setVelocity(const Vector2& next);
        Vector2 getVelocity() const { return velocity; }

    private:
        Vector2 velocity;
        float airDensity, dragCoefficient;
        bool bounded = false;
        Vector2 lower, upper;
    };
}

#endif // WIND_H
