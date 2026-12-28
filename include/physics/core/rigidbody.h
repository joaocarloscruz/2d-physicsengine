#ifndef RIGIDBODY_H
#define RIGIDBODY_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "shape.h"
#include "material.h"
#include "simulation_config.h"
#include "../math/vector2.h"
#include "../core/collisions/broad_phase/aabb.h"

namespace PhysicsEngine {
    class RigidBody;
    namespace Detail {
        RigidBody* PartBody(const RigidBody& body, std::size_t index);
        const std::vector<AABB>& PartBounds(const RigidBody& body);
        void PartsNear(const RigidBody& body, const AABB& box, std::vector<std::size_t>& parts);
        double Reach(const RigidBody& body);
    }

    class RigidBody {
    public:
        Vector2 position; // world position
        float orientation; // rotation 
        Vector2 velocity; // linear velocity
        float angularVelocity;

        // Pose at the start of the last step.
        Vector2 previousPosition;
        float previousOrientation;

        // Owned immutable copy; source shapes may be destroyed immediately.
        const std::unique_ptr<const Shape> shape;
        Material material;

        Vector2 force; // Accumulated force
        float torque; // Accumulated torque

        float mass;
        float inverseMass; // 1/mass, used for calculations
        float inertia;
        float inverseInertia; //1/inertia, used for calculations

        RigidBody(const Shape* s, const Material& mat, const Vector2& pos = {0, 0}, bool isStatic = false);
        RigidBody(const Shape& s, const Material& mat, const Vector2& pos = {0, 0}, bool isStatic = false)
            : RigidBody(&s, mat, pos, isStatic) {}
        ~RigidBody();

        void ApplyForce(const Vector2& f);
        void ApplyTorque(float t);
        // contactVector goes from the centre of mass to where the impulse acts.
        void ApplyImpulse(const Vector2& impulse, const Vector2& contactVector);
        // The same at a world point, so an off-centre push also turns the body.
        void ApplyForceAt(const Vector2& f, const Vector2& worldPoint);
        void ApplyImpulseAt(const Vector2& impulse, const Vector2& worldPoint);
        void ApplyAngularImpulse(float impulse);
        void Integrate(float deltaTime);

        // getters

        float GetMass() const { return mass; }
        float GetInertia() const { return inertia; }
        float GetInverseMass() const { return inverseMass; }
        float GetInverseInertia() const { return inverseInertia; }
        Vector2 GetPosition() const { return position; }
        float GetOrientation() const { return orientation; }
        Vector2 GetVelocity() const { return velocity; }
        float GetAngularVelocity() const { return angularVelocity; }
        Vector2 GetVelocityAtPoint(const Vector2& worldPoint) const;
        // Between the body's frame (origin at its centre) and the world.
        Vector2 GetWorldPoint(const Vector2& localPoint) const;
        Vector2 GetLocalPoint(const Vector2& worldPoint) const;
        Vector2 GetWorldVector(const Vector2& localVector) const;
        Vector2 GetLocalVector(const Vector2& worldVector) const;
        // The pose between the last two steps, for drawing at a frame rate
        // that differs from the step rate: pass
        // FixedStepResult::interpolationAlpha.
        Vector2 GetInterpolatedPosition(double alpha) const;
        float GetInterpolatedOrientation(double alpha) const;
        Vector2 GetForce() const { return force; }
        float GetTorque() const { return torque; }
        Vector2 GetAcceleration() const;
        AABB GetAABB() const;
        std::uint64_t GetId() const { return id; }
        std::uint32_t GetCollisionCategoryBits() const { return collisionCategoryBits; }
        std::uint32_t GetCollisionMaskBits() const { return collisionMaskBits; }
        // Bodies in the same nonzero group collide always (positive group) or
        // never (negative: the limbs of one ragdoll) whatever their category
        // and mask bits say. Default 0: the bits decide.
        int GetCollisionGroup() const { return collisionGroup; }
        void SetCollisionGroup(int group);
        bool CanCollideWith(const RigidBody& other) const;

        // Number of convex parts: 1 unless the shape is a Compound.
        bool IsCompound() const { return compound; }
        std::size_t GetPartCount() const;

        bool IsStatic() const { return isStatic; }
        // Freezes a dynamic body in place or sets a static one free (a
        // platform that falls once stepped on). A body built static gets its
        // mass from its material when it is first freed; one that was dynamic
        // gets its old mass back. Stops the body, and freeing one ends its
        // being kinematic. Not from inside a step.
        void SetStatic(bool enabled);
        // A kinematic body is a static body (IsStatic() stays true: infinite
        // mass, no response to forces or contacts) that World::step moves by
        // its velocity and angular velocity. It pushes and carries dynamic
        // bodies and keeps those it touches awake while it moves. Only a body
        // built as static can be kinematic; others throw std::logic_error.
        // See docs/kinematic-bodies.md.
        bool IsKinematic() const { return kinematic; }
        void SetKinematic(bool enabled);
        // A dynamic body with fixed rotation never turns: its inverse inertia is
        // zero, so torques, contacts and joints only move it. Turning it on
        // stops the current spin and keeps the orientation; SetOrientation
        // still works. No effect on static or kinematic bodies.
        bool HasFixedRotation() const { return fixedRotation; }
        void SetFixedRotation(bool enabled);
        bool IsAwake() const { return !isStatic && awake; }
        void Wake() { if (!isStatic) { awake = true; sleepTime = 0; } }
        // Stops the body and puts it to sleep at once (a level's crates that
        // should not settle on screen). Whatever wakes a sleeping body wakes
        // it. No effect while SimulationConfig::enableSleeping is off.
        void Sleep();
        // Multiplies Gravity on this body: 0 floats, negative rises. Default 1.
        float GetGravityScale() const { return gravityScale; }
        void SetGravityScale(float scale);
        // Velocity lost per second, as dv/dt = -damping * v: a body with
        // damping 1 keeps 37% of its speed after a second. Default 0.
        float GetLinearDamping() const { return linearDamping; }
        float GetAngularDamping() const { return angularDamping; }
        void SetLinearDamping(float damping);
        void SetAngularDamping(float damping);
        // A conveyor belt: friction drives bodies along this body's surface
        // at this speed (m/s), clockwise around it, so a positive speed moves
        // what lies on top towards +x. The body itself does not move.
        float GetSurfaceSpeed() const { return surfaceSpeed; }
        void SetSurfaceSpeed(float speed);
        // A one-way platform: solid only for bodies that come from the side
        // `localNormal` (in the body's frame) points to. Others pass through
        // until they are wholly on that side.
        bool IsOneWay() const { return oneWay; }
        Vector2 GetOneWayNormal() const { return oneWayNormal; }
        void SetOneWay(bool enabled, const Vector2& localNormal = {0, 1});
        // Lets this body fall through one-way platforms while set.
        bool IgnoresOneWay() const { return ignoresOneWay; }
        void SetIgnoresOneWay(bool ignores);
        bool IsCcdEnabled() const { return ccdEnabled; }
        void SetCcdEnabled(bool enabled) { ccdEnabled = enabled; }
        // A sensor reports overlaps through the collision events (with
        // CollisionEvent::sensor set) but never gets contact impulses, CCD
        // sweeps or island links. Two sensors never report each other.
        // See docs/sensors.md.
        bool IsSensor() const { return sensor; }
        void SetSensor(bool enabled);
        // Opaque application value (an index, a handle or a pointer cast to
        // an integer). The engine never reads it. Defaults to 0.
        std::uintptr_t GetUserData() const { return userData; }
        void SetUserData(std::uintptr_t data) { userData = data; }

        // setters

        void SetVelocity(const Vector2& v);
        void SetAngularVelocity(float w);
        void SetPosition(const Vector2& p);
        void SetMass(float m);
        void SetOrientation(float o);
        void SetCollisionCategoryBits(std::uint32_t bits);
        void SetCollisionMaskBits(std::uint32_t bits);
        

    private:
        friend class World;
        friend RigidBody* Detail::PartBody(const RigidBody& body, std::size_t index);
        friend const std::vector<AABB>& Detail::PartBounds(const RigidBody& body);
        friend double Detail::Reach(const RigidBody& body);
        friend void Detail::PartsNear(const RigidBody& body, const AABB& box, std::vector<std::size_t>& parts);

        void Integrate(float deltaTime, const SimulationConfig& config);

        // Split form of Integrate for the speculative-contact step, which solves
        // contacts between the velocity and position updates.
        struct StepStart {
            Vector2 velocity; float angularVelocity = 0;
            double ax = 0, ay = 0, alpha = 0;   // applied-load accelerations
            Vector2 predictedVelocity; float predictedAngularVelocity = 0;
        };
        StepStart IntegrateVelocity(float deltaTime, const SimulationConfig& config);
        // Moves along the constant-load trajectory of `start`, plus
        // contactVelocity * deltaTime for the solver's velocity change.
        void IntegratePosition(float deltaTime, const StepStart& start,
                               double contactVx, double contactVy, double contactOmega);

        bool MovesKinematically() const {
            return kinematic && (velocity.x != 0 || velocity.y != 0 || angularVelocity != 0);
        }
        // Pose of a kinematic body `time` after the given one.
        void AdvanceKinematic(const Vector2& fromPosition, float fromOrientation, double time);

        static std::atomic<std::uint64_t> nextId;
        const std::uint64_t id;
        // The step reads what comes first, for every body. What few bodies
        // use is at the end or behind `parts`, so that it costs no cache.
        // Scratch for World::step: this body's index in the stepping world's
        // body list. Only a hint; World verifies it before use.
        std::size_t worldIndex = 0;
        bool isStatic;
        bool compound = false;
        bool kinematic = false;
        bool awake = true;
        bool sensor = false;
        bool ccdEnabled = false;
        bool fixedRotation = false;
        bool oneWay = false, ignoresOneWay = false;
        bool applyingAutomaticForces = false;
        bool contactWakeRequested = false;
        std::uint32_t collisionCategoryBits = 0x00000001u;
        std::uint32_t collisionMaskBits = 0xFFFFFFFFu;
        int collisionGroup = 0;
        float gravityScale = 1, linearDamping = 0, angularDamping = 0, surfaceSpeed = 0;
        float sleepTime = 0;
        // No point of the shape is further from the origin of the body.
        double reach = 0;
        // Stand-ins for the parts of a Compound and where they are; null for
        // other shapes until something asks for their bounds as a list.
        struct Parts;
        mutable std::unique_ptr<Parts> parts;
        Vector2 oneWayNormal{0, 1};
        float dynamicMass = 0; // mass to return to after SetStatic(true)
        std::uintptr_t userData = 0;
    };
}

#endif // RIGIDBODY_H
