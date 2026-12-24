#include "physics/core/debug_draw.h"
#include "physics/core/compound_shape.h"
#include "physics/core/joints.h"
#include "physics/core/world.h"
#include "engine.h"

namespace PhysicsEngine {
namespace {
void DrawShape(const Shape& shape, const Vector2& position, float angle, DebugColor color, DebugDraw& draw) {
    const float c = std::cos(angle), s = std::sin(angle);
    const auto place = [&](const Vector2& p) { return Vector2{position.x + c * p.x - s * p.y, position.y + s * p.x + c * p.y}; };
    if (const auto* polygon = dynamic_cast<const Polygon*>(&shape)) {
        std::vector<Vector2> points;
        for (const Vector2& v : polygon->getVertices()) points.push_back(place(v));
        draw.drawPolygon(points, color);
    } else if (const auto* capsule = dynamic_cast<const Capsule*>(&shape)) {
        draw.drawCapsule(place({-capsule->GetHalfLength(), 0}), place({capsule->GetHalfLength(), 0}), capsule->GetRadius(), color);
    } else if (const auto* compound = dynamic_cast<const Compound*>(&shape)) {
        for (const CompoundPart& part : compound->GetParts())
            DrawShape(*part.shape, place(part.position), angle + part.angle, color, draw);
    } else if (shape.type == ShapeType::CIRCLE) {
        draw.drawCircle(position, shape.GetRadius(), {c, s}, color);
    }
}
}

void DebugDraw::drawCapsule(const Vector2& from, const Vector2& to, float radius, DebugColor color) {
    const float x = to.x - from.x, y = to.y - from.y, length = std::hypot(x, y);
    const Vector2 axis = length > 0 ? Vector2{x / length, y / length} : Vector2{1, 0};
    const Vector2 side{-axis.y * radius, axis.x * radius};
    drawCircle(from, radius, axis, color);
    drawCircle(to, radius, axis, color);
    drawSegment(from + side, to + side, color);
    drawSegment(from - side, to - side, color);
}

void DrawWorld(const World& world, DebugDraw& draw) {
    for (const RigidBodyPtr& body : world.getBodies()) {
        const Vector2 position = body->GetInterpolatedPosition(draw.interpolationAlpha);
        const float angle = body->GetInterpolatedOrientation(draw.interpolationAlpha);
        const DebugColor color = body->IsSensor() ? DebugColor{178, 128, 230}
            : body->IsKinematic() ? DebugColor{110, 200, 120}
            : body->IsStatic() ? DebugColor{150, 156, 166}
            : body->IsAwake() ? DebugColor{240, 160, 70} : DebugColor{110, 150, 215};
        if (draw.shapes) DrawShape(*body->shape, position, angle, color, draw);
        if (draw.bounds) {
            const AABB box = body->GetAABB();
            draw.drawPolygon({box.min, {box.max.x, box.min.y}, box.max, {box.min.x, box.max.y}}, {90, 90, 90});
        }
        if (draw.centers && !body->IsStatic()) {
            const Vector2 x{0.1f * std::cos(angle), 0.1f * std::sin(angle)};
            draw.drawSegment(position, position + x, {230, 80, 80});
            draw.drawSegment(position, position + Vector2{-x.y, x.x}, {90, 200, 90});
        }
        if (draw.velocities && (!body->IsStatic() || body->IsKinematic()))
            draw.drawSegment(position, position + body->GetVelocity() * 0.1f, {240, 230, 90});
    }
    if (draw.joints)
        for (const JointPtr& joint : world.getJoints()) {
            const DebugColor color{90, 210, 220};
            const Vector2 a = joint->getAnchorA(), b = joint->getAnchorB();
            draw.drawSegment(joint->getBodyA()->GetPosition(), a, color);
            draw.drawSegment(a, b, color);
            draw.drawSegment(b, joint->getBodyB()->GetPosition(), color);
        }
    if (draw.contacts)
        for (const CollisionEvent& contact : world.getContacts()) {
            if (contact.sensor) continue;
            for (std::size_t i = 0; i < contact.contactCount; ++i)
                draw.drawSegment(contact.contacts[i].position, contact.contacts[i].position + contact.normal * 0.2f, {235, 70, 70});
        }
}
void DrawWorld(const Engine& engine, DebugDraw& draw) { DrawWorld(engine.getWorld(), draw); }
}
