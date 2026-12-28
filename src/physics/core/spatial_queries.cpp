#include "physics/core/spatial_queries.h"
#include "physics/core/rigidbody.h"
#include "physics/core/compound_shape.h"
#include "collisions/part_collision.h"
#include "collisions/time_of_impact.h"
#include "physics/core/world.h"
#include "engine.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace PhysicsEngine {
namespace {
struct DVector {
    double x, y;
    DVector operator+(DVector b) const { return {x + b.x, y + b.y}; }
    DVector operator-(DVector b) const { return {x - b.x, y - b.y}; }
    DVector operator*(double t) const { return {x * t, y * t}; }
};
DVector ToDouble(Vector2 p) { return {p.x, p.y}; }
Vector2 ToFloat(DVector p) {
    const double maximum = std::numeric_limits<float>::max();
    if (!std::isfinite(p.x) || !std::isfinite(p.y)
        || std::abs(p.x) > maximum || std::abs(p.y) > maximum)
        throw std::overflow_error("Spatial query result exceeds finite Vector2 range.");
    return {static_cast<float>(p.x), static_cast<float>(p.y)};
}
double Dot(DVector a, DVector b) { return a.x * b.x + a.y * b.y; }
double Cross(DVector a, DVector b) { return a.x * b.y - a.y * b.x; }
void Validate(Vector2 p) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y))
        throw std::invalid_argument("Spatial query coordinates must be finite.");
}
void ValidateRadius(float radius) {
    if (!std::isfinite(radius) || radius < 0)
        throw std::invalid_argument("Query circle radius must be finite and nonnegative.");
}
struct Transform {
    DVector position;
    double cosine, sine;
    Transform(Vector2 p, float angle) : position(ToDouble(p)) {
        Validate(p);
        if (!std::isfinite(angle))
            throw std::invalid_argument("Spatial query orientation must be finite.");
        cosine = std::cos(static_cast<double>(angle));
        sine = std::sin(static_cast<double>(angle));
    }
    DVector LocalDouble(DVector p) const {
        const DVector relative = p - position;
        return {cosine * relative.x + sine * relative.y,
            -sine * relative.x + cosine * relative.y};
    }
    DVector Local(Vector2 p) const { return LocalDouble(ToDouble(p)); }
    DVector Rotate(DVector p) const {
        return {cosine * p.x - sine * p.y, sine * p.x + cosine * p.y};
    }
    Vector2 World(DVector p) const { return ToFloat(Rotate(p) + position); }
};
const Circle& AsCircle(const Shape& shape) {
    const auto* circle = dynamic_cast<const Circle*>(&shape);
    if (!circle || !std::isfinite(circle->GetRadius()) || circle->GetRadius() <= 0)
        throw std::invalid_argument("Spatial queries require a valid Circle or convex Polygon.");
    return *circle;
}
const Polygon& AsPolygon(const Shape& shape) {
    const auto* polygon = dynamic_cast<const Polygon*>(&shape);
    if (!polygon || polygon->getVertices().size() < 3)
        throw std::invalid_argument("Spatial queries require a valid Circle or convex Polygon.");
    return *polygon;
}
const Capsule& AsCapsule(const Shape& shape) {
    const auto* capsule = dynamic_cast<const Capsule*>(&shape);
    if (!capsule || !std::isfinite(capsule->GetHalfLength()) || capsule->GetHalfLength() < 0
        || !std::isfinite(capsule->GetRadius()) || capsule->GetRadius() <= 0)
        throw std::invalid_argument("Spatial queries require a valid Capsule.");
    return *capsule;
}
// Distance from a local point to the spine from (-h, 0) to (h, 0).
double SpineDistance(const Capsule& capsule, DVector local) {
    const double h = capsule.GetHalfLength();
    return std::hypot(local.x - std::clamp(local.x, -h, h), local.y);
}
// Polygon's constructor guarantees strict convexity in either winding.
double Winding(const Polygon& polygon) {
    const auto& v = polygon.getVertices();
    for (const auto& point : v) Validate(point);
    return Cross(ToDouble(v[1]) - ToDouble(v[0]), ToDouble(v[2]) - ToDouble(v[0])) > 0 ? 1 : -1;
}
DVector Outward(DVector a, DVector b, double winding) {
    const DVector edge = b - a;
    const double length = std::hypot(edge.x, edge.y);
    return {winding * edge.y / length, -winding * edge.x / length};
}
bool PolygonContains(const Polygon& polygon, DVector point) {
    const auto& vertices = polygon.getVertices();
    const double winding = Winding(polygon);
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const DVector a = ToDouble(vertices[i]);
        const DVector b = ToDouble(vertices[(i + 1) % vertices.size()]);
        if (winding * Cross(b - a, point - a) < 0) return false;
    }
    return true;
}
bool PolygonCircle(const Polygon& polygon, DVector center, double radius) {
    if (PolygonContains(polygon, center)) return true;
    const auto& vertices = polygon.getVertices();
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const DVector a = ToDouble(vertices[i]);
        const DVector edge = ToDouble(vertices[(i + 1) % vertices.size()]) - a;
        const double fraction = std::clamp(Dot(center - a, edge) / Dot(edge, edge), 0.0, 1.0);
        const DVector separation = center - (a + edge * fraction);
        if (std::hypot(separation.x, separation.y) <= radius) return true;
    }
    return false;
}
std::optional<RayHit> CircleRay(const Circle& circle, DVector position,
    Vector2 start, Vector2 end) {
    const double radius = circle.GetRadius();
    const DVector localStart = ToDouble(start) - position;
    const DVector localEnd = ToDouble(end) - position;
    if (Dot(localStart, localStart) <= radius * radius)
        return RayHit{0, start, {}};
    const DVector motion = ToDouble(end) - ToDouble(start);
    const double length = std::hypot(motion.x, motion.y);
    if (length == 0) return std::nullopt;
    const DVector direction = motion * (1 / length);
    // Geometric line/disk intersection avoids subtracting enormous squared
    // terms in the quadratic discriminant. Construct the point on the circle
    // itself: start + fraction * motion loses a small radius on enormous rays.
    const double perpendicular = Cross(direction, localStart);
    const double distance = std::abs(perpendicular);
    if (distance > radius) return std::nullopt;
    const double halfChord = std::sqrt((radius - distance) * (radius + distance));
    const double entry = -halfChord;
    const double startProjection = Dot(localStart, direction);
    const double endProjection = Dot(localEnd, direction);
    // Endpoint projections preserve small offsets that the total length loses.
    if (entry < startProjection || entry > endProjection) return std::nullopt;
    const DVector closest = DVector{-direction.y, direction.x} * perpendicular;
    const DVector localPoint = closest + direction * entry;
    return RayHit{std::clamp((entry - startProjection) / length, 0.0, 1.0),
        ToFloat(localPoint + position), ToFloat(localPoint * (1 / radius))};
}
std::optional<RayHit> PolygonRay(const Polygon& polygon, const Transform& transform,
    Vector2 start, Vector2 end) {
    const DVector localStart = transform.Local(start);
    if (PolygonContains(polygon, localStart)) return RayHit{0, start, {}};
    const DVector motion = ToDouble(end) - ToDouble(start);
    const double length = std::hypot(motion.x, motion.y);
    if (length == 0) return std::nullopt;
    const DVector worldDirection = motion * (1 / length);
    DVector direction{transform.cosine * worldDirection.x + transform.sine * worldDirection.y,
        -transform.sine * worldDirection.x + transform.cosine * worldDirection.y};
    const double directionLength = std::hypot(direction.x, direction.y);
    direction = direction * (1 / directionLength);
    // Anchor the infinite ray at a coordinate axis before rotating it. Choosing
    // the larger direction component bounds the slope and preserves simple
    // axis/diagonal lines without normalizing a tangent's line offset.
    DVector worldReference;
    if (std::abs(motion.x) >= std::abs(motion.y))
        worldReference = {0, std::fma(-static_cast<double>(start.x), motion.y / motion.x, start.y)};
    else
        worldReference = {std::fma(-static_cast<double>(start.y), motion.x / motion.y, start.x), 0};
    const DVector reference = transform.LocalDouble(worldReference);
    const auto& vertices = polygon.getVertices();
    const double winding = Winding(polygon);
    double entry = -std::numeric_limits<double>::infinity();
    double exit = std::numeric_limits<double>::infinity();
    DVector entryNormal{};
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const DVector vertex = ToDouble(vertices[i]);
        const DVector normal = Outward(vertex, ToDouble(vertices[(i + 1) % vertices.size()]), winding);
        const double offset = Dot(normal, vertex - reference);
        const double speed = Dot(normal, direction);
        if (speed == 0) {
            if (offset < 0) return std::nullopt;
            continue;
        }
        // Clip signed distance along the line near the polygon, rather than
        // endpoint fractions: entry fractions at different faces may round to
        // the same value for a ray from -FLT_MAX to FLT_MAX.
        const double distance = offset / speed;
        if (speed < 0) {
            if (distance > entry) {
                entry = distance;
                entryNormal = normal;
            }
        } else {
            exit = std::min(exit, distance);
        }
        if (entry > exit) return std::nullopt;
    }
    const double startProjection = Dot(worldDirection, ToDouble(start) - worldReference) * directionLength;
    const double endProjection = Dot(worldDirection, ToDouble(end) - worldReference) * directionLength;
    if (entry < startProjection || entry > endProjection) return std::nullopt;
    const DVector point = reference + direction * entry;
    return RayHit{std::clamp((entry - startProjection) / (length * directionLength), 0.0, 1.0),
        transform.World(point), ToFloat(transform.Rotate(entryNormal))};
}
bool Matches(const RigidBody& body, QueryFilter filter) {
    return &body != filter.ignore && (filter.includeSensors || !body.IsSensor())
        && (body.GetCollisionCategoryBits() & filter.maskBits) != 0
        && (filter.categoryBits & body.GetCollisionMaskBits()) != 0
        && (!filter.accept || filter.accept(body));
}
// Represent the supporting line near the target, rather than constructing a
// boundary point by interpolating huge segment endpoints. The dominant-axis
// anchor bounds its slope and preserves simple axis/diagonal line offsets.
struct SweepLine {
    DVector reference, direction;
    double startProjection, endProjection, length;
    SweepLine(Vector2 start, Vector2 end, const Transform& transform) {
        const DVector motion = ToDouble(end) - ToDouble(start);
        const double worldLength = std::hypot(motion.x, motion.y);
        const DVector worldDirection = motion * (1 / worldLength);
        DVector worldReference;
        if (std::abs(motion.x) >= std::abs(motion.y))
            worldReference = {0, std::fma(-static_cast<double>(start.x), motion.y / motion.x, start.y)};
        else
            worldReference = {std::fma(-static_cast<double>(start.y), motion.x / motion.y, start.x), 0};
        reference = transform.LocalDouble(worldReference);
        direction = {transform.cosine * worldDirection.x + transform.sine * worldDirection.y,
                     -transform.sine * worldDirection.x + transform.cosine * worldDirection.y};
        const double scale = std::hypot(direction.x, direction.y);
        direction = direction * (1 / scale);
        startProjection = Dot(worldDirection, ToDouble(start) - worldReference) * scale;
        endProjection = Dot(worldDirection, ToDouble(end) - worldReference) * scale;
        length = worldLength * scale;
    }
    bool Includes(double projection) const {
        return projection >= startProjection && projection <= endProjection;
    }
    double Fraction(double projection) const {
        return std::clamp((projection - startProjection) / length, 0.0, 1.0);
    }
};
struct SweepCandidate { double projection; DVector center, contact, normal; };
std::optional<SweepCandidate> DiskEntry(const SweepLine& line, DVector center,
                                       double expandedRadius, double targetRadius) {
    const double perpendicular = Cross(line.direction, line.reference - center);
    const double distance = std::abs(perpendicular);
    if (distance > expandedRadius) return std::nullopt;
    const double halfChord = std::sqrt((expandedRadius - distance) * (expandedRadius + distance));
    const double entry = Dot(center - line.reference, line.direction) - halfChord;
    if (!line.Includes(entry)) return std::nullopt;
    const DVector offset = DVector{-line.direction.y, line.direction.x} * perpendicular
        - line.direction * halfChord;
    const DVector normal = offset * (1 / expandedRadius);
    return SweepCandidate{entry, center + offset, center + normal * targetRadius, normal};
}
// Earliest entry into a capsule's spine expanded by expandedRadius, in its
// local frame. Side faces precede the end disks for exact feature ties.
std::optional<SweepCandidate> CapsuleEntry(const SweepLine& line, double halfLength,
                                           double expandedRadius, double targetRadius) {
    std::optional<SweepCandidate> best;
    const auto consider = [&](const SweepCandidate& candidate) {
        if (line.Includes(candidate.projection) && (!best || candidate.projection < best->projection))
            best = candidate;
    };
    for (const double side : {1.0, -1.0}) {
        if (side * line.direction.y >= 0) continue;
        const double projection = (side * expandedRadius - line.reference.y) / line.direction.y;
        const double x = line.reference.x + line.direction.x * projection;
        if (x < -halfLength || x > halfLength) continue;
        consider({projection, {x, side * expandedRadius}, {x, side * targetRadius}, {0, side}});
    }
    for (const double end : {-halfLength, halfLength})
        if (const auto disk = DiskEntry(line, {end, 0}, expandedRadius, targetRadius)) consider(*disk);
    return best;
}
std::optional<SweptCircleHit> PolygonSweep(const Polygon& polygon, const Transform& transform,
    Vector2 start, Vector2 end, double radius) {
    const SweepLine line(start, end, transform);
    const auto& vertices = polygon.getVertices();
    const double winding = Winding(polygon);
    std::optional<SweepCandidate> best;
    const auto consider = [&](const SweepCandidate& candidate) {
        if (line.Includes(candidate.projection) && (!best || candidate.projection < best->projection))
            best = candidate;
    };
    // Finite outward offset faces are checked before corner disks, giving
    // deterministic exact-parameter feature ties in stored index order.
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const DVector a = ToDouble(vertices[i]), b = ToDouble(vertices[(i + 1) % vertices.size()]);
        const DVector normal = Outward(a, b, winding);
        if (Dot(normal, line.direction) >= 0) continue;
        const DVector edge = b - a;
        const double edgeLength = std::hypot(edge.x, edge.y);
        const DVector tangent = edge * (1 / edgeLength);
        const DVector offset = a + normal * radius;
        const double denominator = Cross(line.direction, tangent);
        const double alongEdge = Cross(offset - line.reference, line.direction) / denominator;
        if (alongEdge < 0 || alongEdge > edgeLength) continue;
        const DVector contact = a + tangent * alongEdge;
        const DVector center = contact + normal * radius;
        consider({Dot(center - line.reference, line.direction), center, contact, normal});
    }
    // The polygon, face strips and full vertex disks form the exact rounded
    // Minkowski expansion. Earliest entry into this union is on its boundary;
    // interior portions of a corner disk cannot preempt an earlier feature.
    for (const auto& vertex : vertices)
        if (const auto corner = DiskEntry(line, ToDouble(vertex), radius, 0)) consider(*corner);
    if (!best) return std::nullopt;
    return SweptCircleHit{line.Fraction(best->projection), transform.World(best->center),
        transform.World(best->contact), ToFloat(transform.Rotate(best->normal))};
}
// Calls visit(shape, position, angle) with the world pose of each part of a
// Compound until it returns true.
template<class Visit>
bool AnyPart(const Shape& shape, const Transform& transform, float angle, Visit&& visit) {
    const auto* compound = dynamic_cast<const Compound*>(&shape);
    if (!compound) throw std::invalid_argument("Spatial queries require a valid Compound.");
    for (const CompoundPart& part : compound->GetParts())
        if (visit(*part.shape, transform.World(ToDouble(part.position)), angle + part.angle)) return true;
    return false;
}
// The same for the parts of a body near a region.
template<class Visit>
bool AnyPartNear(const RigidBody& body, const Detail::Region& region, Visit&& visit) {
    const auto* compound = dynamic_cast<const Compound*>(body.shape.get());
    if (!compound) throw std::invalid_argument("Spatial queries require a valid Compound.");
    const Transform transform(body.GetPosition(), body.GetOrientation());
    std::vector<std::size_t> near;
    Detail::PartsNear(body, region.box(), near);
    for (const std::size_t i : near) {
        const CompoundPart& part = compound->GetParts()[i];
        if (visit(*part.shape, transform.World(ToDouble(part.position)), body.GetOrientation() + part.angle)) return true;
    }
    return false;
}
// The earliest hit over the parts that each(visit) goes through.
template<class Each>
std::optional<RayHit> RayParts(Vector2 start, Vector2 end, Each&& each) {
    std::optional<RayHit> best;
    each([&](const Shape& part, Vector2 at, float angle) {
        const auto hit = RayCast(part, start, end, at, angle);
        // Starting inside any part is starting inside the body.
        if (hit && (!best || hit->fraction < best->fraction || (hit->normal.x == 0 && hit->normal.y == 0))) best = hit;
        return best && best->normal.x == 0 && best->normal.y == 0;
    });
    return best;
}
template<class Each>
std::optional<SweptCircleHit> SweepParts(Vector2 start, Vector2 end, float radius, Each&& each) {
    std::optional<SweptCircleHit> best;
    each([&](const Shape& part, Vector2 at, float angle) {
        const auto hit = SweepCircle(part, start, end, radius, at, angle);
        if (hit && (!best || hit->fraction < best->fraction)) best = hit;
        return false;
    });
    return best;
}
std::vector<Detail::CcdProxy> Proxies(const Shape& shape) {
    std::vector<Detail::CcdProxy> proxies(Detail::PartCount(shape));
    for (std::size_t i = 0; i < proxies.size(); ++i)
        if (!Detail::MakePartProxy(shape, i, proxies[i]))
            throw std::invalid_argument("Spatial queries require a Circle, convex Polygon, Capsule or Compound.");
    return proxies;
}
Detail::CcdPose PoseOf(Vector2 position, float angle) {
    Validate(position);
    if (!std::isfinite(angle)) throw std::invalid_argument("Spatial query orientation must be finite.");
    return {position.x, position.y, angle};
}
// Bounds of the shape's whole path, for a quick rejection.
AABB PathBounds(const Shape& shape, Vector2 start, float angle, Vector2 translation) {
    const RigidBody stand(shape, Material{}, start, true);
    RigidBody& posed = const_cast<RigidBody&>(stand);
    posed.SetOrientation(angle);
    AABB box = posed.GetAABB();
    box.min = {box.min.x + std::min(translation.x, 0.0f), box.min.y + std::min(translation.y, 0.0f)};
    box.max = {box.max.x + std::max(translation.x, 0.0f), box.max.y + std::max(translation.y, 0.0f)};
    return box;
}
// A box as a region: its middle, with half its diagonal as the margin.
Detail::Region Around(const AABB& box) {
    const DVector low = ToDouble(box.min), size = ToDouble(box.max) - low;
    const Vector2 middle = ToFloat(low + size * 0.5);
    return {middle, middle, 0.5 * std::hypot(size.x, size.y)};
}
// The parts of a body that a shape on this path could meet, all of them for a
// body of a few.
std::vector<Detail::CcdProxy> ProxiesNear(const RigidBody& body, const Shape& shape, Vector2 start, float angle,
    Vector2 translation) {
    if (body.GetPartCount() <= 8) return Proxies(*body.shape);
    std::vector<std::size_t> near;
    Detail::PartsNear(body, Around(PathBounds(shape, start, angle, translation)).box(), near);
    std::vector<Detail::CcdProxy> proxies(near.size());
    for (std::size_t i = 0; i < near.size(); ++i)
        if (!Detail::MakePartProxy(*body.shape, near[i], proxies[i]))
            throw std::invalid_argument("Spatial queries require a Circle, convex Polygon, Capsule or Compound.");
    return proxies;
}
bool Earlier(const WorldRayHit& first, const WorldRayHit& second) {
    if (first.hit.fraction != second.hit.fraction)
        return first.hit.fraction < second.hit.fraction;
    return first.body->GetId() < second.body->GetId();
}
bool EarlierSweep(const WorldSweptCircleHit& first, const WorldSweptCircleHit& second) {
    if (first.hit.fraction != second.hit.fraction) return first.hit.fraction < second.hit.fraction;
    return first.body->GetId() < second.body->GetId();
}
}

bool ContainsPoint(const Shape& shape, Vector2 point, Vector2 position, float orientation) {
    Validate(point);
    const Transform transform(position, orientation);
    if (shape.type == ShapeType::CIRCLE) {
        const double radius = AsCircle(shape).GetRadius();
        const DVector relative = ToDouble(point) - transform.position;
        return Dot(relative, relative) <= radius * radius;
    }
    if (shape.type == ShapeType::POLYGON)
        return PolygonContains(AsPolygon(shape), transform.Local(point));
    if (shape.type == ShapeType::CAPSULE) {
        const Capsule& capsule = AsCapsule(shape);
        return SpineDistance(capsule, transform.Local(point)) <= capsule.GetRadius();
    }
    if (shape.type == ShapeType::COMPOUND)
        return AnyPart(shape, transform, orientation, [&](const Shape& part, Vector2 at, float angle) {
            return ContainsPoint(part, point, at, angle);
        });
    throw std::invalid_argument("Spatial queries require a Circle, convex Polygon, Capsule or Compound.");
}
bool ContainsPoint(const RigidBody& body, Vector2 point) {
    if (!body.shape) throw std::invalid_argument("Spatial queries require a body shape.");
    Validate(point);
    if (body.IsCompound())
        return AnyPartNear(body, {point, point, 0}, [&](const Shape& part, Vector2 at, float angle) {
            return ContainsPoint(part, point, at, angle);
        });
    return ContainsPoint(*body.shape, point, body.GetPosition(), body.GetOrientation());
}
bool OverlapsCircle(const Shape& shape, Vector2 center, float radius, Vector2 position, float orientation) {
    Validate(center); ValidateRadius(radius);
    if (radius == 0) return ContainsPoint(shape, center, position, orientation);
    const Transform transform(position, orientation);
    if (shape.type == ShapeType::CIRCLE) {
        const double sum = static_cast<double>(AsCircle(shape).GetRadius()) + radius;
        const DVector relative = ToDouble(center) - transform.position;
        return std::hypot(relative.x, relative.y) <= sum;
    }
    if (shape.type == ShapeType::POLYGON)
        return PolygonCircle(AsPolygon(shape), transform.Local(center), radius);
    if (shape.type == ShapeType::CAPSULE) {
        const Capsule& capsule = AsCapsule(shape);
        return SpineDistance(capsule, transform.Local(center)) <= static_cast<double>(capsule.GetRadius()) + radius;
    }
    if (shape.type == ShapeType::COMPOUND)
        return AnyPart(shape, transform, orientation, [&](const Shape& part, Vector2 at, float angle) {
            return OverlapsCircle(part, center, radius, at, angle);
        });
    throw std::invalid_argument("Spatial queries require a Circle, convex Polygon, Capsule or Compound.");
}
bool OverlapsCircle(const RigidBody& body, Vector2 center, float radius) {
    if (!body.shape) throw std::invalid_argument("Spatial queries require a body shape.");
    Validate(center); ValidateRadius(radius);
    if (body.IsCompound())
        return AnyPartNear(body, {center, center, radius}, [&](const Shape& part, Vector2 at, float angle) {
            return OverlapsCircle(part, center, radius, at, angle);
        });
    return OverlapsCircle(*body.shape, center, radius, body.GetPosition(), body.GetOrientation());
}
std::optional<RayHit> RayCast(const Shape& shape, Vector2 start, Vector2 end,
    Vector2 position, float orientation) {
    Validate(start); Validate(end);
    const Transform transform(position, orientation);
    if (shape.type == ShapeType::CIRCLE)
        return CircleRay(AsCircle(shape), transform.position, start, end);
    if (shape.type == ShapeType::POLYGON)
        return PolygonRay(AsPolygon(shape), transform, start, end);
    if (shape.type == ShapeType::CAPSULE) {
        const Capsule& capsule = AsCapsule(shape);
        if (SpineDistance(capsule, transform.Local(start)) <= capsule.GetRadius())
            return RayHit{0, start, {}};
        if (start.x == end.x && start.y == end.y) return std::nullopt;
        const SweepLine line(start, end, transform);
        const auto hit = CapsuleEntry(line, capsule.GetHalfLength(), capsule.GetRadius(), capsule.GetRadius());
        if (!hit) return std::nullopt;
        return RayHit{line.Fraction(hit->projection), transform.World(hit->contact),
            ToFloat(transform.Rotate(hit->normal))};
    }
    if (shape.type == ShapeType::COMPOUND) {
        return RayParts(start, end, [&](auto&& visit) { AnyPart(shape, transform, orientation, visit); });
    }
    throw std::invalid_argument("Spatial queries require a Circle, convex Polygon, Capsule or Compound.");
}
std::optional<RayHit> RayCast(const RigidBody& body, Vector2 start, Vector2 end) {
    if (!body.shape) throw std::invalid_argument("Spatial queries require a body shape.");
    Validate(start); Validate(end);
    if (body.IsCompound())
        return RayParts(start, end, [&](auto&& visit) { AnyPartNear(body, {start, end, 0}, visit); });
    return RayCast(*body.shape, start, end, body.GetPosition(), body.GetOrientation());
}
std::optional<SweptCircleHit> SweepCircle(const Shape& shape, Vector2 start, Vector2 end,
    float radius, Vector2 position, float orientation) {
    Validate(start); Validate(end); ValidateRadius(radius);
    if (radius == 0) {
        const auto hit = RayCast(shape, start, end, position, orientation);
        if (!hit) return std::nullopt;
        return SweptCircleHit{hit->fraction, hit->point, hit->point, hit->normal};
    }
    const Transform transform(position, orientation);
    if (OverlapsCircle(shape, start, radius, position, orientation))
        return SweptCircleHit{0, start, start, {}};
    if (start.x == end.x && start.y == end.y) return std::nullopt;
    if (shape.type == ShapeType::CIRCLE) {
        const double targetRadius = AsCircle(shape).GetRadius();
        const SweepLine line(start, end, Transform({}, 0));
        const auto hit = DiskEntry(line, transform.position, targetRadius + radius, targetRadius);
        if (!hit) return std::nullopt;
        return SweptCircleHit{line.Fraction(hit->projection), ToFloat(hit->center),
            ToFloat(hit->contact), ToFloat(hit->normal)};
    }
    if (shape.type == ShapeType::POLYGON)
        return PolygonSweep(AsPolygon(shape), transform, start, end, radius);
    if (shape.type == ShapeType::CAPSULE) {
        const Capsule& capsule = AsCapsule(shape);
        const SweepLine line(start, end, transform);
        const auto hit = CapsuleEntry(line, capsule.GetHalfLength(),
            static_cast<double>(capsule.GetRadius()) + radius, capsule.GetRadius());
        if (!hit) return std::nullopt;
        return SweptCircleHit{line.Fraction(hit->projection), transform.World(hit->center),
            transform.World(hit->contact), ToFloat(transform.Rotate(hit->normal))};
    }
    if (shape.type == ShapeType::COMPOUND) {
        return SweepParts(start, end, radius, [&](auto&& visit) { AnyPart(shape, transform, orientation, visit); });
    }
    throw std::invalid_argument("Spatial queries require a Circle, convex Polygon, Capsule or Compound.");
}
bool Overlaps(const Shape& a, Vector2 positionA, float angleA, const Shape& b, Vector2 positionB, float angleB) {
    const auto as = Proxies(a), bs = Proxies(b);
    const Detail::CcdPose poseA = PoseOf(positionA, angleA), poseB = PoseOf(positionB, angleB);
    for (const auto& p : as)
        for (const auto& q : bs)
            if (Detail::ComputeSeparation(p, poseA, q, poseB).distance <= 0) return true;
    return false;
}
Vector2 ClosestPoint(const RigidBody& body, Vector2 point) {
    if (!body.shape) throw std::invalid_argument("Spatial queries require a body shape.");
    Validate(point);
    if (ContainsPoint(body, point)) return point;
    Detail::CcdProxy dot;
    dot.count = 1; // a circle of radius 0 at the origin
    const Detail::CcdPose pose = PoseOf(body.GetPosition(), body.GetOrientation());
    Detail::CcdSeparation nearest;
    nearest.distance = std::numeric_limits<double>::infinity();
    for (const auto& part : Proxies(*body.shape)) {
        const auto s = Detail::ComputeSeparation(part, pose, dot, {point.x, point.y, 0});
        if (s.distance < nearest.distance) nearest = s;
    }
    return ToFloat({nearest.ax, nearest.ay});
}
std::optional<ShapeHit> ShapeCast(const RigidBody& target, const Shape& shape, Vector2 start,
    float angle, Vector2 translation) {
    if (!target.shape) throw std::invalid_argument("Spatial queries require a body shape.");
    Validate(translation);
    const Detail::CcdMotion moving{PoseOf(start, angle), translation.x, translation.y, 0};
    const Detail::CcdMotion still{PoseOf(target.GetPosition(), target.GetOrientation()), 0, 0, 0};
    std::optional<ShapeHit> best;
    const auto movers = Proxies(shape);
    for (const auto& p : ProxiesNear(target, shape, start, angle, translation))
        for (const auto& q : movers) {
            const auto now = Detail::ComputeSeparation(p, still.pose, q, moving.pose);
            if (now.distance <= 0) return ShapeHit{0, start, ToFloat({now.bx, now.by}), {}};
            const double tolerance = 1e-5 * std::min(p.reach + p.radius, q.reach + q.radius);
            // The gap between convex shapes that translate is a convex
            // function of time: one that does not close now never does.
            if (now.distance <= tolerance && now.normalX * translation.x + now.normalY * translation.y >= 0) continue;
            const auto toi = Detail::TimeOfImpact(p, still, q, moving, 1, 0, tolerance);
            if (toi.state == Detail::CcdToi::State::Separated || (best && toi.time >= best->fraction)) continue;
            best = ShapeHit{toi.time, ToFloat(ToDouble(start) + ToDouble(translation) * toi.time),
                ToFloat({toi.separation.ax, toi.separation.ay}), ToFloat({toi.separation.normalX, toi.separation.normalY})};
        }
    return best;
}
std::optional<SweptCircleHit> SweepCircle(const RigidBody& body, Vector2 start, Vector2 end, float radius) {
    if (!body.shape) throw std::invalid_argument("Spatial queries require a body shape.");
    Validate(start); Validate(end); ValidateRadius(radius);
    if (body.IsCompound() && radius > 0) {
        if (OverlapsCircle(body, start, radius)) return SweptCircleHit{0, start, start, {}};
        return SweepParts(start, end, radius, [&](auto&& visit) { AnyPartNear(body, {start, end, radius}, visit); });
    }
    return SweepCircle(*body.shape, start, end, radius, body.GetPosition(), body.GetOrientation());
}
namespace {
template<class Scene>
std::vector<RigidBodyPtr> PointResults(const Scene& world, Vector2 point, QueryFilter filter) {
    Validate(point);
    std::vector<RigidBodyPtr> result;
    const Detail::Region region(point, point, 0);
    for (const auto& body : world.getBodies())
        if (region.mayTouch(*body) && Matches(*body, filter) && ContainsPoint(*body, point)) result.push_back(body);
    std::sort(result.begin(), result.end(), [](const RigidBodyPtr& a, const RigidBodyPtr& b) {
        return a->GetId() < b->GetId();
    });
    return result;
}
template<class Scene>
std::vector<RigidBodyPtr> CircleResults(const Scene& world, Vector2 center, float radius, QueryFilter filter) {
    Validate(center); ValidateRadius(radius);
    std::vector<RigidBodyPtr> result;
    const Detail::Region region(center, center, radius);
    for (const auto& body : world.getBodies())
        if (region.mayTouch(*body) && Matches(*body, filter) && OverlapsCircle(*body, center, radius)) result.push_back(body);
    std::sort(result.begin(), result.end(), [](const RigidBodyPtr& a, const RigidBodyPtr& b) {
        return a->GetId() < b->GetId();
    });
    return result;
}
template<class Scene>
std::vector<WorldRayHit> RayResults(const Scene& world, Vector2 start, Vector2 end, QueryFilter filter) {
    Validate(start); Validate(end);
    std::vector<WorldRayHit> result;
    const Detail::Region region(start, end, 0);
    for (const auto& body : world.getBodies()) {
        if (!region.mayTouch(*body) || !Matches(*body, filter)) continue;
        if (const auto hit = RayCast(*body, start, end)) result.push_back({body, *hit});
    }
    std::sort(result.begin(), result.end(), Earlier);
    return result;
}
template<class Scene>
std::optional<WorldRayHit> NearestRay(const Scene& world, Vector2 start, Vector2 end, QueryFilter filter) {
    Validate(start); Validate(end);
    std::optional<WorldRayHit> result;
    const Detail::Region region(start, end, 0);
    for (const auto& body : world.getBodies()) {
        if (!region.mayTouch(*body) || !Matches(*body, filter)) continue;
        if (const auto hit = RayCast(*body, start, end)) {
            WorldRayHit candidate{body, *hit};
            if (!result || Earlier(candidate, *result)) result = candidate;
        }
    }
    return result;
}
template<class Scene>
std::vector<WorldSweptCircleHit> SweepResults(const Scene& world, Vector2 start, Vector2 end,
    float radius, QueryFilter filter) {
    Validate(start); Validate(end); ValidateRadius(radius);
    std::vector<WorldSweptCircleHit> result;
    const Detail::Region region(start, end, radius);
    for (const auto& body : world.getBodies()) {
        if (!region.mayTouch(*body) || !Matches(*body, filter)) continue;
        if (const auto hit = SweepCircle(*body, start, end, radius)) result.push_back({body, *hit});
    }
    std::sort(result.begin(), result.end(), EarlierSweep);
    return result;
}
template<class Scene>
std::optional<WorldSweptCircleHit> NearestSweep(const Scene& world, Vector2 start, Vector2 end,
    float radius, QueryFilter filter) {
    Validate(start); Validate(end); ValidateRadius(radius);
    std::optional<WorldSweptCircleHit> result;
    const Detail::Region region(start, end, radius);
    for (const auto& body : world.getBodies()) {
        if (!region.mayTouch(*body) || !Matches(*body, filter)) continue;
        if (const auto hit = SweepCircle(*body, start, end, radius)) {
            WorldSweptCircleHit candidate{body, *hit};
            if (!result || EarlierSweep(candidate, *result)) result = candidate;
        }
    }
    return result;
}
template<class Scene>
std::vector<RigidBodyPtr> BoxResults(const Scene& world, Vector2 lower, Vector2 upper, const QueryFilter& filter) {
    Validate(lower); Validate(upper);
    if (lower.x > upper.x || lower.y > upper.y) throw std::invalid_argument("Query box corners must be in order.");
    AABB box;
    box.min = lower;
    box.max = upper;
    const Detail::Region region = Around(box);
    std::vector<RigidBodyPtr> result;
    for (const auto& body : world.getBodies())
        if (region.mayTouch(*body) && body->GetAABB().IsOverlapping(box) && Matches(*body, filter)) result.push_back(body);
    std::sort(result.begin(), result.end(), [](const RigidBodyPtr& a, const RigidBodyPtr& b) { return a->GetId() < b->GetId(); });
    return result;
}
bool OverlapsBody(const RigidBody& body, const Shape& shape, Vector2 position, float angle) {
    const Detail::CcdPose bodyPose = PoseOf(body.GetPosition(), body.GetOrientation()), pose = PoseOf(position, angle);
    const auto parts = Proxies(shape);
    for (const auto& p : ProxiesNear(body, shape, position, angle, {}))
        for (const auto& q : parts)
            if (Detail::ComputeSeparation(p, bodyPose, q, pose).distance <= 0) return true;
    return false;
}
template<class Scene>
std::vector<RigidBodyPtr> ShapeResults(const Scene& world, const Shape& shape, Vector2 position, float angle,
    const QueryFilter& filter) {
    const AABB box = PathBounds(shape, position, angle, {});
    const Detail::Region region = Around(box);
    std::vector<RigidBodyPtr> result;
    for (const auto& body : world.getBodies())
        if (region.mayTouch(*body) && body->GetAABB().IsOverlapping(box) && Matches(*body, filter)
            && OverlapsBody(*body, shape, position, angle)) result.push_back(body);
    std::sort(result.begin(), result.end(), [](const RigidBodyPtr& a, const RigidBodyPtr& b) { return a->GetId() < b->GetId(); });
    return result;
}
template<class Scene>
std::vector<WorldShapeHit> CastResults(const Scene& world, const Shape& shape, Vector2 start, float angle,
    Vector2 translation, const QueryFilter& filter) {
    Validate(translation);
    const AABB box = PathBounds(shape, start, angle, translation);
    const Detail::Region region = Around(box);
    std::vector<WorldShapeHit> result;
    for (const auto& body : world.getBodies()) {
        if (!region.mayTouch(*body) || !body->GetAABB().IsOverlapping(box) || !Matches(*body, filter)) continue;
        if (const auto hit = ShapeCast(*body, shape, start, angle, translation)) result.push_back({body, *hit});
    }
    std::sort(result.begin(), result.end(), [](const WorldShapeHit& a, const WorldShapeHit& b) {
        return a.hit.fraction != b.hit.fraction ? a.hit.fraction < b.hit.fraction : a.body->GetId() < b.body->GetId();
    });
    return result;
}
std::optional<WorldShapeHit> First(std::vector<WorldShapeHit> hits) {
    if (hits.empty()) return std::nullopt;
    return hits.front();
}
} // namespace

std::vector<RigidBodyPtr> QueryPoint(const World& s, Vector2 p, QueryFilter f) { return PointResults(s,p,f); }
std::vector<RigidBodyPtr> QueryPoint(const Engine& s, Vector2 p, QueryFilter f) { return PointResults(s,p,f); }
std::vector<RigidBodyPtr> QueryCircle(const World& s, Vector2 p, float r, QueryFilter f) { return CircleResults(s,p,r,f); }
std::vector<RigidBodyPtr> QueryCircle(const Engine& s, Vector2 p, float r, QueryFilter f) { return CircleResults(s,p,r,f); }
std::vector<WorldRayHit> RayCastAll(const World& s, Vector2 a, Vector2 b, QueryFilter f) { return RayResults(s,a,b,f); }
std::vector<WorldRayHit> RayCastAll(const Engine& s, Vector2 a, Vector2 b, QueryFilter f) { return RayResults(s,a,b,f); }
std::optional<WorldRayHit> RayCastNearest(const World& s, Vector2 a, Vector2 b, QueryFilter f) { return NearestRay(s,a,b,f); }
std::optional<WorldRayHit> RayCastNearest(const Engine& s, Vector2 a, Vector2 b, QueryFilter f) { return NearestRay(s,a,b,f); }
std::vector<WorldSweptCircleHit> SweepCircleAll(const World& s, Vector2 a, Vector2 b, float r, QueryFilter f) { return SweepResults(s,a,b,r,f); }
std::vector<WorldSweptCircleHit> SweepCircleAll(const Engine& s, Vector2 a, Vector2 b, float r, QueryFilter f) { return SweepResults(s,a,b,r,f); }
std::optional<WorldSweptCircleHit> SweepCircleNearest(const World& s, Vector2 a, Vector2 b, float r, QueryFilter f) { return NearestSweep(s,a,b,r,f); }
std::optional<WorldSweptCircleHit> SweepCircleNearest(const Engine& s, Vector2 a, Vector2 b, float r, QueryFilter f) { return NearestSweep(s,a,b,r,f); }
std::vector<RigidBodyPtr> QueryAABB(const World& s, Vector2 a, Vector2 b, QueryFilter f) { return BoxResults(s,a,b,f); }
std::vector<RigidBodyPtr> QueryShape(const World& s, const Shape& h, Vector2 p, float a, QueryFilter f) { return ShapeResults(s,h,p,a,f); }
std::vector<WorldShapeHit> ShapeCastAll(const World& s, const Shape& h, Vector2 p, float a, Vector2 t, QueryFilter f) { return CastResults(s,h,p,a,t,f); }
std::optional<WorldShapeHit> ShapeCastNearest(const World& s, const Shape& h, Vector2 p, float a, Vector2 t, QueryFilter f) { return First(CastResults(s,h,p,a,t,f)); }
std::vector<RigidBodyPtr> QueryAABB(const Engine& s, Vector2 a, Vector2 b, QueryFilter f) { return BoxResults(s,a,b,f); }
std::vector<RigidBodyPtr> QueryShape(const Engine& s, const Shape& h, Vector2 p, float a, QueryFilter f) { return ShapeResults(s,h,p,a,f); }
std::vector<WorldShapeHit> ShapeCastAll(const Engine& s, const Shape& h, Vector2 p, float a, Vector2 t, QueryFilter f) { return CastResults(s,h,p,a,t,f); }
std::optional<WorldShapeHit> ShapeCastNearest(const Engine& s, const Shape& h, Vector2 p, float a, Vector2 t, QueryFilter f) { return First(CastResults(s,h,p,a,t,f)); }
}
