#ifndef VECTOR2_H
#define VECTOR2_H

#include <cmath>

namespace PhysicsEngine {
    class Vector2 {
    public:
        float x, y;

        Vector2(float x = 0.0f, float y = 0.0f) : x(x), y(y) {}

        Vector2 operator+(const Vector2& other) const { return {x + other.x, y + other.y}; }
        Vector2 operator-(const Vector2& other) const { return {x - other.x, y - other.y}; }
        Vector2 operator*(float scalar) const { return {x * scalar, y * scalar}; }
        Vector2 operator/(float scalar) const { return {x / scalar, y / scalar}; }
        bool operator==(const Vector2& other) const { return x == other.x && y == other.y; }

        // Defined once in the library, so that a caller built with other
        // floating-point options (fused multiply-add) gets the same bits.
        float magnitude() const;
        float magnitudeSquared() const;
        Vector2 normalized() const;
        float dot(const Vector2& other) const;
        float cross(const Vector2& other) const;
        static Vector2 cross(const Vector2& v, float scalar);
        static Vector2 cross(float scalar, const Vector2& v);
    };
}

#endif