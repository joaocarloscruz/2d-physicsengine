#ifndef CHARACTER_CONTROLLER_H
#define CHARACTER_CONTROLLER_H

#include "types.h"
#include "../math/vector2.h"
#include <functional>

namespace PhysicsEngine {
    class World;
    class RigidBody;

    // Metres, seconds and radians. The defaults feel like a brisk platformer.
    struct CharacterSettings {
        float width = 0.6f;               // of the upright capsule
        float height = 1.4f;              // from sole to crown, at least the width
        float maxSlope = 0.87f;           // steepest slope it can stand on (50 degrees)
        float stepHeight = 0.3f;          // ledges it walks up, and down without leaving the ground
        float walkSpeed = 6.0f;
        float groundAcceleration = 60.0f;
        float groundDeceleration = 70.0f; // with no input, or against it
        float airAcceleration = 30.0f;    // also stops it in the air with no input
        float gravity = 25.0f;
        float maxFallSpeed = 20.0f;
        float jumpHeight = 2.0f;
        float jumpCut = 0.45f;            // upward speed kept when the jump is released early
        int airJumps = 0;
        float coyoteTime = 0.08f;         // grace to jump after running off a ledge
        float jumpBuffer = 0.1f;          // a jump pressed this early happens on landing
        float mass = 1.0f;                // weight on what it stands on
        float pushForce = 20.0f;          // on dynamic bodies in its way (N)
    };

    // A player or enemy that walks, jumps, climbs steps and slopes, rides
    // moving platforms, drops through one-way ones and pushes crates. Its
    // motion comes from these rules instead of forces, so it answers at once
    // and never tips, slides off or sticks to a wall. Up is +y.
    //
    // It is a kinematic capsule in the world: dynamic bodies collide with it,
    // sensors see it and collision filters apply to it. Each step, in order:
    // set platform velocities, then the inputs, then update(dt), then
    // world.step(dt) with the same dt (Engine::setBeforeStep does that under
    // Engine::advance). The world must outlive the controller. Copying one
    // copies its state but shares the body, which with World::saveState makes
    // a rollback.
    class CharacterController {
    public:
        // Adds the body to the world, centred at `position`.
        CharacterController(World& world, const Vector2& position, const CharacterSettings& settings = {});

        // Inputs. move keeps its value: -1 left to 1 right.
        void move(float direction);
        void jump();         // when pressed
        void releaseJump();  // when let go: cuts the jump short
        void dropThrough();  // leave the one-way platform it stands on

        void update(float deltaTime);

        const RigidBodyPtr& getBody() const { return body; }
        Vector2 getPosition() const;
        // Where the sole is: the bottom of the capsule.
        Vector2 getFeet() const;
        // Moves it there at once, stopped and airborne.
        void teleport(const Vector2& position);
        // In the world, with what it rides. As it was asked for: a wall in the
        // way has already been taken off.
        Vector2 getVelocity() const { return velocity + groundVelocity; }
        // Launch pads, knock-back, wall jumps, dashes. A velocity away from
        // the ground takes it off.
        void setVelocity(const Vector2& next);

        bool isGrounded() const { return grounded; }
        Vector2 getGroundNormal() const { return groundNormal; }
        // What it stands on, null in the air.
        const RigidBodyPtr& getGround() const { return ground; }
        // -1 or 1 when a wall it cannot push is against its left or right, else 0.
        int getWall() const { return wall; }
        bool justJumped() const { return jumped; }
        // Downward speed at which the last update landed, else 0.
        float getLandingSpeed() const { return landingSpeed; }

        const CharacterSettings& getSettings() const { return settings; }
        // Everything but width and height may change at any time.
        void setSettings(const CharacterSettings& next);
        // Bodies it returns false for are not there for the character, on top
        // of the collision filters.
        void setFilter(std::function<bool(const RigidBody&)> next) { filter = std::move(next); }

    private:
        struct Hit;
        struct Sweep;
        void takeOff();
        void land(const Hit& hit, bool impact);
        World* world;
        CharacterSettings settings;
        RigidBodyPtr body, ground, dropping;
        std::function<bool(const RigidBody&)> filter;
        Vector2 velocity;       // relative to the ground while on it
        Vector2 groundVelocity; // zero in the air
        Vector2 groundNormal;
        float direction = 0, drift = 0, coyote = 0, buffered = 0, dropTimer = 0, landingSpeed = 0;
        int wall = 0, airJumpsLeft = 0;
        bool grounded = false, jumped = false, rising = false, held = false;
    };
}

#endif // CHARACTER_CONTROLLER_H
