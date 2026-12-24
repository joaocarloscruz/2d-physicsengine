#include "physics/core/forces/wind.h"
#include "../collisions/part_collision.h"
#include "force_arithmetic.h"

namespace PhysicsEngine {
    namespace {
        void ValidateVector(const Vector2& v) {
            if (!std::isfinite(v.x) || !std::isfinite(v.y)) throw std::invalid_argument("Wind requires finite vectors.");
        }
    }

    Wind::Wind(const Vector2& velocity, float airDensity, float dragCoefficient)
        : velocity(velocity), airDensity(airDensity), dragCoefficient(dragCoefficient) {
        ValidateVector(velocity);
        if (!std::isfinite(airDensity) || airDensity < 0 || !std::isfinite(dragCoefficient) || dragCoefficient < 0)
            throw std::invalid_argument("Wind requires a non-negative air density and drag coefficient.");
    }

    Wind::Wind(const Vector2& velocity, float airDensity, float dragCoefficient, const Vector2& lower, const Vector2& upper)
        : Wind(velocity, airDensity, dragCoefficient) {
        ValidateVector(lower);
        ValidateVector(upper);
        if (lower.x >= upper.x || lower.y >= upper.y) throw std::invalid_argument("Wind box corners must be in order.");
        bounded = true;
        this->lower = lower;
        this->upper = upper;
    }

    void Wind::setVelocity(const Vector2& next) { ValidateVector(next); velocity = next; }

    void Wind::applyForce(RigidBody* body) {
        if (!body) throw std::invalid_argument("Wind requires a body.");
        if (body->IsStatic() || body->IsSensor()) return;
        const Vector2 p = body->GetPosition(), v = body->GetVelocity();
        if (bounded && (p.x < lower.x || p.x > upper.x || p.y < lower.y || p.y > upper.y)) return;
        const double x = double(velocity.x) - v.x, y = double(velocity.y) - v.y, speed = std::hypot(x, y);
        if (speed == 0) return;
        const Vector2 across{static_cast<float>(-y / speed), static_cast<float>(x / speed)};
        const double width = Detail::Support(*body, across) + Detail::Support(*body, across * -1.0f);
        const double gain = 0.5 * airDensity * dragCoefficient * width * speed;
        body->ApplyForce(ForceArithmetic::CheckedForce(gain * x, gain * y));
    }
}
