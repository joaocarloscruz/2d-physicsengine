#include "physics/core/forces/point_gravity.h"
#include "force_arithmetic.h"

namespace PhysicsEngine {
    namespace {
        void ValidatePoint(const Vector2& p) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y))
                throw std::invalid_argument("Point gravity requires finite positions.");
        }
    }

    PointGravity::PointGravity(const Vector2& center, float radius, float surfaceGravity, float range)
        : center(center), radius(radius), surfaceGravity(surfaceGravity), range(range) {
        ValidatePoint(center);
        if (!std::isfinite(radius) || radius <= 0 || !std::isfinite(surfaceGravity) || !std::isfinite(range) || range < 0)
            throw std::invalid_argument("Point gravity requires a positive radius, a finite strength and a non-negative range.");
    }

    void PointGravity::setCenter(const Vector2& next) { ValidatePoint(next); center = next; }

    double PointGravity::accelerationAt(double distance) const {
        const double ratio = distance / radius;
        return ratio < 1 ? surfaceGravity * ratio : surfaceGravity / (ratio * ratio);
    }

    double PointGravity::getOrbitSpeed(double distance) const {
        if (!std::isfinite(distance) || distance < 0) throw std::invalid_argument("Orbit distance must be finite and non-negative.");
        return std::sqrt(std::max(accelerationAt(distance) * distance, 0.0));
    }

    void PointGravity::applyForce(RigidBody* body) {
        if (!body) throw std::invalid_argument("Point gravity requires a body.");
        if (body->IsStatic()) return;
        const Vector2 position = body->GetPosition();
        ValidatePoint(position);
        const Vector2 velocity = body->GetVelocity();
        const double half = 0.5 * stepDuration;
        const double x = center.x - (position.x + half * velocity.x), y = center.y - (position.y + half * velocity.y);
        const double distance = std::hypot(x, y);
        if (distance == 0 || (range > 0 && distance > range)) return;
        const double pull = accelerationAt(distance) * body->GetMass() * body->GetGravityScale() / distance;
        body->ApplyForce(ForceArithmetic::CheckedForce(pull * x, pull * y));
    }
}
