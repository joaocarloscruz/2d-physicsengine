#include "physics/core/compound_shape.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace PhysicsEngine {
namespace {
struct P { double x = 0, y = 0; };
P ToP(Vector2 v) { return {v.x, v.y}; }
double Turn(P a, P b, P c) { return (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x); }
float Stored(double value) {
    if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
        throw std::invalid_argument("Compound geometry exceeds finite float range.");
    return static_cast<float>(value);
}
bool Finite(Vector2 v) { return std::isfinite(v.x) && std::isfinite(v.y); }
double SignedArea(const std::vector<P>& p) {
    double twice = 0;
    for (std::size_t i = 1; i + 1 < p.size(); ++i)
        twice += (p[i].x - p[0].x) * (p[i + 1].y - p[0].y) - (p[i].y - p[0].y) * (p[i + 1].x - p[0].x);
    return twice / 2;
}
int Side(P a, P b, P c) {
    const double cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    return cross > 0 ? 1 : cross < 0 ? -1 : 0;
}
bool Within(P a, P b, P p) {
    return std::min(a.x, b.x) <= p.x && p.x <= std::max(a.x, b.x) && std::min(a.y, b.y) <= p.y && p.y <= std::max(a.y, b.y);
}
bool Cross(P a, P b, P c, P d) {
    const int abc = Side(a, b, c), abd = Side(a, b, d), cda = Side(c, d, a), cdb = Side(c, d, b);
    if (abc != abd && cda != cdb) return true;
    return (abc == 0 && Within(a, b, c)) || (abd == 0 && Within(a, b, d)) || (cda == 0 && Within(c, d, a))
        || (cdb == 0 && Within(c, d, b));
}
bool Convex(const std::vector<P>& p) {
    for (std::size_t i = 0; i < p.size(); ++i)
        if (!(Turn(p[i], p[(i + 1) % p.size()], p[(i + 2) % p.size()]) > 0)) return false;
    return true;
}
std::vector<Vector2> ToVertices(const std::vector<P>& p) {
    std::vector<Vector2> v;
    for (const P& q : p) v.emplace_back(Stored(q.x), Stored(q.y));
    return v;
}
bool Usable(const std::vector<P>& p) {
    try { Polygon::ValidateOutline(ToVertices(p)); return true; }
    catch (const std::invalid_argument&) { return false; }
}
}

CompoundPart CompoundPart::Of(const Shape& shape, Vector2 position, float angle) {
    return {std::shared_ptr<const Shape>(shape.Clone()), position, angle};
}

Compound::Compound(const std::vector<CompoundPart>& given, bool recenter) : Shape(ShapeType::COMPOUND) {
    if (given.empty() || given.size() > MaximumParts)
        throw std::invalid_argument("A Compound needs between 1 and 65535 parts.");
    double momentX = 0, momentY = 0;
    for (const auto& part : given) {
        if (!part.shape) throw std::invalid_argument("Compound parts need a shape.");
        if (!Finite(part.position) || !std::isfinite(part.angle))
            throw std::invalid_argument("Compound part placement must be finite.");
        CompoundPart own = part;
        P centroid = ToP(part.position);
        if (part.shape->type == ShapeType::POLYGON) {
            const auto* polygon = dynamic_cast<const Polygon*>(part.shape.get());
            if (!polygon) throw std::invalid_argument("Compound parts must be a Circle, Polygon or Capsule.");
            if (part.position.x != 0 || part.position.y != 0 || part.angle != 0) {
                const double c = std::cos(double(part.angle)), s = std::sin(double(part.angle));
                std::vector<Vector2> placed;
                for (const auto& v : polygon->getVertices())
                    placed.emplace_back(Stored(part.position.x + c * v.x - s * v.y),
                                        Stored(part.position.y + s * v.x + c * v.y));
                own.shape = std::make_shared<Polygon>(placed);
                own.position = {};
                own.angle = 0;
            }
            centroid = ToP(static_cast<const Polygon&>(*own.shape).GetCentroid());
        } else if (!(part.shape->type == ShapeType::CIRCLE && dynamic_cast<const Circle*>(part.shape.get()))
                   && !(part.shape->type == ShapeType::CAPSULE && dynamic_cast<const Capsule*>(part.shape.get()))) {
            throw std::invalid_argument("Compound parts must be a Circle, Polygon or Capsule.");
        }
        const double partArea = own.shape->GetArea();
        area += partArea;
        momentX += partArea * centroid.x;
        momentY += partArea * centroid.y;
        parts.push_back(std::move(own));
    }
    if (!std::isfinite(area) || area <= 0 || area > std::numeric_limits<float>::max())
        throw std::invalid_argument("Compound area must be positive and finite.");
    if (!recenter) return;
    offset = {Stored(momentX / area), Stored(momentY / area)};
    if (offset.x == 0 && offset.y == 0) return;
    for (auto& part : parts) {
        if (part.shape->type != ShapeType::POLYGON) {
            part.position = {Stored(double(part.position.x) - offset.x), Stored(double(part.position.y) - offset.y)};
            continue;
        }
        std::vector<Vector2> moved;
        for (const auto& v : static_cast<const Polygon&>(*part.shape).getVertices())
            moved.emplace_back(Stored(double(v.x) - offset.x), Stored(double(v.y) - offset.y));
        part.shape = std::make_shared<Polygon>(moved);
    }
}

float Compound::GetInertia(float mass) const {
    // Each part's own inertia is about its local origin; the parallel-axis
    // term carries it to the compound's.
    double inertia = 0;
    for (const auto& part : parts) {
        const double partMass = double(mass) * part.shape->GetArea() / area;
        const double x = part.position.x, y = part.position.y;
        inertia += part.shape->GetInertia(static_cast<float>(partMass)) + partMass * (x * x + y * y);
    }
    return static_cast<float>(inertia);
}

std::vector<std::vector<Vector2>> Compound::Decompose(const std::vector<Vector2>& outline) {
    std::vector<P> ring;
    for (const auto& v : outline) {
        if (!Finite(v)) throw std::invalid_argument("Outline points must be finite.");
        ring.push_back(ToP(v));
    }
    if (ring.size() < 3) throw std::invalid_argument("An outline needs at least three points.");
    // Corners that do not turn add nothing and would make empty triangles.
    for (bool removed = true; removed && ring.size() >= 3;) {
        removed = false;
        for (std::size_t i = 0; i < ring.size(); ++i) {
            const P a = ring[(i + ring.size() - 1) % ring.size()], b = ring[i], c = ring[(i + 1) % ring.size()];
            const double scale = std::hypot(b.x - a.x, b.y - a.y) * std::hypot(c.x - b.x, c.y - b.y);
            if (std::abs(Turn(a, b, c)) <= 1e-6 * scale) {
                ring.erase(ring.begin() + static_cast<std::ptrdiff_t>(i));
                removed = true;
                break;
            }
        }
    }
    if (ring.size() < 3) throw std::invalid_argument("An outline must enclose an area.");
    const std::size_t n = ring.size();
    for (std::size_t i = 0; i < n; ++i)
        for (std::size_t j = i + 1; j < n; ++j) {
            if (j == i + 1 || (i == 0 && j == n - 1)) continue; // neighbours share a corner
            if (Cross(ring[i], ring[(i + 1) % n], ring[j], ring[(j + 1) % n]))
                throw std::invalid_argument("An outline must not cross or touch itself.");
        }
    if (SignedArea(ring) < 0) std::reverse(ring.begin(), ring.end());

    // Ear clipping, taking the ear with the widest smallest angle first.
    std::vector<std::vector<P>> pieces;
    std::vector<P> left = ring;
    while (left.size() > 3) {
        // Clipping can leave three points in a line, which enclose nothing.
        bool flat = false;
        for (std::size_t i = 0; i < left.size() && !flat; ++i) {
            const P a = left[(i + left.size() - 1) % left.size()], b = left[i], c = left[(i + 1) % left.size()];
            const double scale = std::hypot(b.x - a.x, b.y - a.y) * std::hypot(c.x - b.x, c.y - b.y);
            if (std::abs(Turn(a, b, c)) > 1e-6 * scale) continue;
            left.erase(left.begin() + static_cast<std::ptrdiff_t>(i));
            flat = true;
        }
        if (flat) continue;
        std::size_t best = left.size();
        double quality = -1;
        for (std::size_t i = 0; i < left.size(); ++i) {
            const P a = left[(i + left.size() - 1) % left.size()], b = left[i], c = left[(i + 1) % left.size()];
            const double area2 = Turn(a, b, c);
            if (!(area2 > 0)) continue;
            bool empty = true;
            for (std::size_t k = 0; empty && k < left.size(); ++k) {
                if (k == i || k == (i + 1) % left.size() || k == (i + left.size() - 1) % left.size()) continue;
                empty = !(Side(a, b, left[k]) >= 0 && Side(b, c, left[k]) >= 0 && Side(c, a, left[k]) >= 0);
            }
            if (!empty) continue;
            const double longest = std::max({std::hypot(b.x - a.x, b.y - a.y), std::hypot(c.x - b.x, c.y - b.y),
                                             std::hypot(a.x - c.x, a.y - c.y)});
            const double value = area2 / (longest * longest);
            if (value > quality) { quality = value; best = i; }
        }
        if (best == left.size()) throw std::invalid_argument("An outline must be a simple polygon.");
        pieces.push_back({left[(best + left.size() - 1) % left.size()], left[best], left[(best + 1) % left.size()]});
        left.erase(left.begin() + static_cast<std::ptrdiff_t>(best));
    }
    if (Usable(left)) pieces.push_back(left);

    // Join neighbours across a shared edge while the result stays convex.
    const auto same = [](P a, P b) { return a.x == b.x && a.y == b.y; };
    for (bool merged = true; merged;) {
        merged = false;
        for (std::size_t a = 0; a < pieces.size() && !merged; ++a)
            for (std::size_t b = a + 1; b < pieces.size() && !merged; ++b)
                // merged comes first: a merge may have erased the last piece.
                for (std::size_t i = 0; !merged && i < pieces[a].size(); ++i)
                    for (std::size_t j = 0; !merged && j < pieces[b].size(); ++j) {
                        const auto& p = pieces[a];
                        const auto& q = pieces[b];
                        if (!same(p[i], q[(j + 1) % q.size()]) || !same(p[(i + 1) % p.size()], q[j])) continue;
                        std::vector<P> joined;
                        for (std::size_t k = 1; k <= p.size(); ++k) joined.push_back(p[(i + k) % p.size()]);
                        for (std::size_t k = 2; k < q.size(); ++k) joined.push_back(q[(j + k) % q.size()]);
                        if (!Convex(joined) || !Usable(joined)) continue;
                        pieces[a] = std::move(joined);
                        pieces.erase(pieces.begin() + static_cast<std::ptrdiff_t>(b));
                        merged = true;
                    }
    }
    std::vector<std::vector<Vector2>> result;
    for (const auto& piece : pieces) result.push_back(ToVertices(piece));
    return result;
}

Compound Compound::FromOutline(const std::vector<Vector2>& outline, bool recenter) {
    std::vector<CompoundPart> parts;
    for (const auto& piece : Decompose(outline)) parts.push_back(CompoundPart::Of(Polygon(piece)));
    return Compound(parts, recenter);
}

Compound Compound::Terrain(const std::vector<Vector2>& points, float thickness, bool closed) {
    if (!std::isfinite(thickness) || thickness <= 0)
        throw std::invalid_argument("Terrain thickness must be positive and finite.");
    std::vector<P> line;
    for (const auto& v : points) {
        if (!Finite(v)) throw std::invalid_argument("Terrain points must be finite.");
        if (line.empty() || line.back().x != v.x || line.back().y != v.y) line.push_back(ToP(v));
    }
    if (closed && line.size() > 1 && line.front().x == line.back().x && line.front().y == line.back().y) line.pop_back();
    if (line.size() < (closed ? 3u : 2u)) throw std::invalid_argument("Terrain needs at least two distinct points.");
    const std::size_t n = line.size(), segments = closed ? n : n - 1;
    std::vector<P> down(segments); // from the surface into the ground, per segment
    for (std::size_t i = 0; i < segments; ++i) {
        const P a = line[i], b = line[(i + 1) % n];
        const double length = std::hypot(b.x - a.x, b.y - a.y);
        down[i] = {(b.y - a.y) / length * thickness, -(b.x - a.x) / length * thickness};
    }
    // Neighbours share the side at their joint (a mitre) wherever that leaves
    // both convex, so that the ground has no gaps below the surface.
    const auto mitre = [&](std::size_t before, std::size_t after) {
        const P sum{down[before].x + down[after].x, down[before].y + down[after].y};
        const double square = sum.x * sum.x + sum.y * sum.y, unit = double(thickness) * thickness;
        // |sum|^2 = 2 t^2 (1 + cos): no mitre longer than about 1.4 thicknesses.
        if (square < 2 * unit) return P{0, 0};
        const double scale = 2 * unit / square;
        return P{sum.x * scale, sum.y * scale};
    };
    std::vector<CompoundPart> parts;
    for (std::size_t i = 0; i < segments; ++i) {
        const P a = line[i], b = line[(i + 1) % n];
        P atA = down[i], atB = down[i];
        if (closed || i > 0) { const P m = mitre((i + n - 1) % n, i); if (m.x != 0 || m.y != 0) atA = m; }
        if (closed || i + 1 < segments) { const P m = mitre(i, (i + 1) % n); if (m.x != 0 || m.y != 0) atB = m; }
        std::vector<P> quad{a, {a.x + atA.x, a.y + atA.y}, {b.x + atB.x, b.y + atB.y}, b};
        if (!Convex(quad) || !Usable(quad))
            quad = {a, {a.x + down[i].x, a.y + down[i].y}, {b.x + down[i].x, b.y + down[i].y}, b};
        parts.push_back(CompoundPart::Of(Polygon(ToVertices(quad))));
    }
    return Compound(parts, false);
}
}
