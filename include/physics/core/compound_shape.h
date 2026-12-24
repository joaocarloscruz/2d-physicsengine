#ifndef COMPOUND_SHAPE_H
#define COMPOUND_SHAPE_H

#include "shape.h"
#include <cstddef>
#include <memory>
#include <vector>

namespace PhysicsEngine {
    // One convex piece of a Compound, placed in the compound's own frame.
    struct CompoundPart {
        std::shared_ptr<const Shape> shape; // Circle, Polygon or Capsule
        Vector2 position;
        float angle = 0.0f;

        // Copies the shape, so the source may be a temporary.
        static CompoundPart Of(const Shape& shape, Vector2 position = {}, float angle = 0.0f);
    };

    // Several convex shapes that move as one rigid body: an L, a hammer, a
    // concave outline, or a whole level's ground. A body with a Compound
    // collides, is queried and takes part in CCD through each part. Events
    // report which parts touched (CollisionEvent::partA, partB).
    //
    // Mass is spread uniformly over the summed areas of the parts, so parts
    // that overlap count twice there. See docs/compound-shapes.md.
    class Compound : public Shape {
    public:
        static constexpr std::size_t MaximumParts = 65535;

        // recenter moves the parts so that their common centre of mass is the
        // local origin, the point a dynamic body turns about. GetOffset() is
        // where that point was in the frame the parts were given in: place the
        // body at (authored origin + offset). Turn it off for static bodies
        // whose parts should stay where they were authored.
        explicit Compound(const std::vector<CompoundPart>& parts, bool recenter = true);

        // A simple polygon that may be concave, in either winding, split into
        // convex pieces. Throws std::invalid_argument when the outline has
        // fewer than three corners, crosses itself or has no area.
        static Compound FromOutline(const std::vector<Vector2>& outline, bool recenter = true);
        static std::vector<std::vector<Vector2>> Decompose(const std::vector<Vector2>& outline);

        // Solid ground under a line of points. The surface is on the left of
        // the direction of travel, so points going from left to right face up.
        // closed joins the last point to the first. Bodies slide over the
        // joints between segments without catching. For static bodies: it is
        // never recentred.
        static Compound Terrain(const std::vector<Vector2>& points, float thickness = 1.0f, bool closed = false);

        std::unique_ptr<Shape> Clone() const override { return std::make_unique<Compound>(*this); }
        float GetArea() const override { return static_cast<float>(area); }
        float GetInertia(float mass) const override;

        // Polygon parts have their placement baked into their vertices, so
        // their position and angle are zero.
        const std::vector<CompoundPart>& GetParts() const { return parts; }
        std::size_t GetPartCount() const { return parts.size(); }
        Vector2 GetOffset() const { return offset; }

    private:
        std::vector<CompoundPart> parts;
        double area = 0;
        Vector2 offset;
    };
}

#endif // COMPOUND_SHAPE_H
