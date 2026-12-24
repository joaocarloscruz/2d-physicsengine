#ifndef DEBUG_DRAW_H
#define DEBUG_DRAW_H

#include "types.h"
#include "../math/vector2.h"
#include <cstdint>
#include <vector>

namespace PhysicsEngine {
    class World;
    class Engine;

    struct DebugColor { std::uint8_t r = 255, g = 255, b = 255; };

    // Implement these few calls with your renderer to see the physics world
    // drawn over the game. Coordinates are world metres, y up.
    class DebugDraw {
    public:
        virtual ~DebugDraw() = default;
        virtual void drawPolygon(const std::vector<Vector2>& vertices, DebugColor color) = 0;
        // axis is a unit vector that turns with the body.
        virtual void drawCircle(const Vector2& center, float radius, const Vector2& axis, DebugColor color) = 0;
        virtual void drawSegment(const Vector2& from, const Vector2& to, DebugColor color) = 0;
        // Capsules arrive as two segments and two circles unless overridden.
        virtual void drawCapsule(const Vector2& from, const Vector2& to, float radius, DebugColor color);

        bool shapes = true, joints = true, contacts = true, bounds = false, centers = false, velocities = false;
        // Between the last two steps, see FixedStepResult::interpolationAlpha.
        double interpolationAlpha = 1.0;
    };

    // Dynamic bodies are drawn orange (blue asleep), static grey, kinematic
    // green, sensors violet, joints cyan and contact normals red.
    void DrawWorld(const World& world, DebugDraw& draw);
    void DrawWorld(const Engine& engine, DebugDraw& draw);
}

#endif // DEBUG_DRAW_H
