#ifndef COLLISION_LISTENER_H
#define COLLISION_LISTENER_H

#include "collision_manifold.h"
#include <memory>

namespace PhysicsEngine {

    // Value snapshot: safe to retain after either body leaves the world.
    struct CollisionEvent {
        std::uint64_t bodyAId = 0;
        std::uint64_t bodyBId = 0;
        Vector2 normal;
        float penetration = 0.0f;
        std::array<ContactPoint, 2> contacts{};
        std::uint8_t contactCount = 0;
        // True when one body of the pair is a sensor: an overlap report, not
        // a contact. Its geometry is the overlap; no impulse was applied.
        bool sensor = false;
        // Which part of each body touches (0 unless its shape is a Compound).
        // A pair of bodies has one contact, with its own Begin, Persist and
        // End, for each pair of parts that touch.
        std::uint16_t partA = 0;
        std::uint16_t partB = 0;
        // How hard they hit, for sounds and damage: the speed (m/s) at which
        // the surfaces closed at the start of the step, and the summed normal
        // impulse (kg m/s) of the step. A resting contact has an approach
        // speed near 0 and an impulse of weight * step. Both are 0 for
        // sensors and End events.
        float approachSpeed = 0.0f;
        float impulse = 0.0f;
    };

    class IJoint;
    // A joint whose load passed its break limits (IJoint::setBreakLimits).
    // The world has already removed it.
    struct JointBreakEvent {
        std::shared_ptr<IJoint> joint;
        float force = 0.0f;  // N, at the moment it broke
        float torque = 0.0f; // N m
    };

    // Interface for receiving collision events.
    // Subclass this and register with World::addCollisionListener().
    // onCollision() is called once per collision pair per step(), after resolution.
    // Sensor overlaps (CollisionEvent::sensor) use the same callbacks.
    class ICollisionListener {
    public:
        virtual ~ICollisionListener() = default;

        virtual void onCollision(const CollisionManifold&) {}
        virtual void onCollisionBegin(const CollisionEvent&) {}
        virtual void onCollisionPersist(const CollisionEvent&) {}
        // End carries the last observed contact geometry.
        virtual void onCollisionEnd(const CollisionEvent&) {}
        virtual void onJointBreak(const JointBreakEvent&) {}
    };

}

#endif // COLLISION_LISTENER_H
