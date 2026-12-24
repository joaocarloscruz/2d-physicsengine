#include "physics/core/forces/buoyancy.h"
#include "../collisions/part_collision.h"
#include "force_arithmetic.h"
#include <algorithm>
#include <vector>

namespace PhysicsEngine {
    namespace {
        struct Point { double x, y; };
        constexpr double Pi = 3.14159265358979323846;
        constexpr int Sides = 64;

        void ValidateCoordinates(const Vector2& p) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y))
                throw std::invalid_argument("Buoyancy requires finite vectors.");
        }

        // World outline of a convex part, curves replaced by a regular polygon
        // of the same area.
        std::vector<Point> Outline(const RigidBody& part) {
            const double c = std::cos(double(part.orientation)), s = std::sin(double(part.orientation));
            std::vector<Point> points;
            const auto add = [&](double x, double y) {
                points.push_back({part.position.x + c * x - s * y, part.position.y + s * x + c * y});
            };
            if (part.shape->type == ShapeType::POLYGON) {
                for (const Vector2& v : static_cast<const Polygon&>(*part.shape).getVertices()) add(v.x, v.y);
                return points;
            }
            const double half = part.shape->type == ShapeType::CAPSULE
                ? static_cast<const Capsule&>(*part.shape).GetHalfLength() : 0.0;
            // The caps of a capsule meet its sides at the true radius; only a
            // little area is lost there, made up by the whole.
            const double exact = part.shape->GetRadius();
            const double area = Pi * exact * exact + 4 * half * exact;
            const double sector = 0.5 * Sides * std::sin(2 * Pi / Sides);
            // sector * r^2 + 4 * half * r = area
            const double r = (-4 * half + std::sqrt(16 * half * half + 4 * sector * area)) / (2 * sector);
            for (int i = 0; i <= Sides / 2; ++i)
                add(half + r * std::sin(2 * Pi * i / Sides), -r * std::cos(2 * Pi * i / Sides));
            for (int i = 0; i <= Sides / 2; ++i)
                add(-half - r * std::sin(2 * Pi * i / Sides), r * std::cos(2 * Pi * i / Sides));
            return points;
        }

        // Keeps the side of a convex outline where sign * (axis - limit) <= 0.
        void Clip(std::vector<Point>& points, double Point::*axis, double limit, double sign) {
            std::vector<Point> kept;
            for (std::size_t i = 0; i < points.size(); ++i) {
                const Point a = points[i], b = points[(i + 1) % points.size()];
                const double da = sign * (a.*axis - limit), db = sign * (b.*axis - limit);
                if (da <= 0) kept.push_back(a);
                if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                    const double t = da / (da - db);
                    kept.push_back({a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t});
                }
            }
            points = std::move(kept);
        }
    }

    Buoyancy::Buoyancy(const Vector2& lower, const Vector2& upper, float density, const Vector2& gravity,
                       float linearDrag, float angularDrag)
        : lower(lower), upper(upper), density(density), gravity(gravity), linearDrag(linearDrag), angularDrag(angularDrag) {
        ValidateCoordinates(lower);
        ValidateCoordinates(upper);
        ValidateCoordinates(gravity);
        if (lower.x >= upper.x || lower.y >= upper.y) throw std::invalid_argument("Buoyancy box corners must be in order.");
        if (!std::isfinite(density) || density <= 0 || !std::isfinite(linearDrag) || linearDrag < 0
            || !std::isfinite(angularDrag) || angularDrag < 0)
            throw std::invalid_argument("Buoyancy requires a positive density and non-negative drag.");
    }

    void Buoyancy::setFlow(const Vector2& velocity) { ValidateCoordinates(velocity); flow = velocity; }

    void Buoyancy::setSurface(float height) {
        if (!std::isfinite(height) || height <= lower.y)
            throw std::invalid_argument("The fluid surface must be finite and above the floor of the box.");
        upper.y = height;
    }

    Buoyancy::Submerged Buoyancy::measure(const RigidBody& body) const {
        const AABB box = body.GetAABB();
        if (box.max.x <= lower.x || box.min.x >= upper.x || box.max.y <= lower.y || box.min.y >= upper.y) return {};
        double twice = 0, mx = 0, my = 0;
        const double ox = body.position.x, oy = body.position.y;
        for (std::size_t p = 0; p < body.GetPartCount(); ++p) {
            std::vector<Point> points = Outline(*Detail::PartBody(body, p));
            Clip(points, &Point::x, lower.x, -1);
            Clip(points, &Point::x, upper.x, 1);
            Clip(points, &Point::y, lower.y, -1);
            Clip(points, &Point::y, upper.y, 1);
            double partTwice = 0, partX = 0, partY = 0;
            for (std::size_t i = 0; i < points.size(); ++i) {
                const Point a{points[i].x - ox, points[i].y - oy};
                const Point& next = points[(i + 1) % points.size()];
                const Point b{next.x - ox, next.y - oy};
                const double cross = a.x * b.y - a.y * b.x;
                partTwice += cross;
                partX += cross * (a.x + b.x);
                partY += cross * (a.y + b.y);
            }
            const double winding = partTwice < 0 ? -1 : 1;
            twice += winding * partTwice;
            mx += winding * partX;
            my += winding * partY;
        }
        if (!(twice > 0)) return {};
        return {0.5 * twice, ForceArithmetic::CheckedForce(ox + mx / (3 * twice), oy + my / (3 * twice))};
    }

    void Buoyancy::applyForce(RigidBody* body) {
        if (!body) throw std::invalid_argument("Buoyancy requires a body.");
        if (body->IsStatic() || body->IsSensor()) return;
        const Submerged in = measure(*body);
        if (in.area <= 0) return;
        const double displaced = density * in.area;
        const double rx = double(in.center.x) - body->position.x, ry = double(in.center.y) - body->position.y;
        const double vx = body->velocity.x - double(body->angularVelocity) * ry;
        const double vy = body->velocity.y + double(body->angularVelocity) * rx;
        const double drag = linearDrag * displaced;
        body->ApplyForceAt(ForceArithmetic::CheckedForce(-displaced * gravity.x - drag * (vx - flow.x),
                                                        -displaced * gravity.y - drag * (vy - flow.y)), in.center);
        const double share = std::min(1.0, in.area / body->shape->GetArea());
        const double ratio = body->mass > 0 ? displaced / body->mass : 0;
        const double torque = -angularDrag * share * ratio * body->GetInertia() * body->angularVelocity;
        body->ApplyTorque(ForceArithmetic::CheckedForce(torque, 0).x);
    }
}
