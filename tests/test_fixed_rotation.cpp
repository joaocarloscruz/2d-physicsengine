// Dynamic bodies that move but never turn.
#include "catch_amalgamated.hpp"
#include "physics/physics.h"

#include <algorithm>
#include <cmath>
#include <memory>

using namespace PhysicsEngine;

namespace {
constexpr float dt = 1.0f / 60.0f;
const Material Rough{1, 0, 0.6f, 0.5f};
RigidBodyPtr Box(World& world, float width, float height, Vector2 at, bool isStatic = false) {
    auto body = std::make_shared<RigidBody>(Polygon::MakeBox(width, height), Rough, at, isStatic);
    world.addBody(body);
    return body;
}
RigidBodyPtr Upright(World& world, float width, float height, Vector2 at) {
    auto body = Box(world, width, height, at);
    body->SetFixedRotation(true);
    return body;
}
SimulationConfig Order(bool speculative, bool substepJoints = false) {
    SimulationConfig config;
    config.enableSpeculativeContacts = speculative;
    config.enableJointSubsteps = substepJoints;
    return config;
}
void AddGravity(World& world) { world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f})); }
}

TEST_CASE("Fixed rotation is a reversible property of a dynamic body", "[fixed-rotation]") {
    RigidBody body(Polygon::MakeBox(1, 2), Material{}, Vector2{0, 0});
    const float inverse = body.GetInverseInertia();
    body.SetOrientation(0.3f);
    body.SetAngularVelocity(4);
    body.SetFixedRotation(true);
    REQUIRE(body.HasFixedRotation());
    REQUIRE(body.GetInverseInertia() == 0);
    REQUIRE(body.angularVelocity == 0);
    REQUIRE(body.orientation == 0.3f);
    body.SetAngularVelocity(4);
    body.ApplyImpulse({1, 0}, {0, 1});
    REQUIRE(body.angularVelocity == 0);
    REQUIRE(body.velocity.x > 0);
    body.SetMass(7);
    REQUIRE(body.GetInverseInertia() == 0);
    body.SetFixedRotation(false);
    REQUIRE(body.GetInverseInertia() == 1.0f / body.GetInertia());
    body.SetMass(2);
    REQUIRE(body.GetInverseInertia() == Catch::Approx(inverse));

    // A kinematic platform keeps the spin it is given.
    RigidBody platform(Polygon::MakeBox(1, 1), Material{}, Vector2{0, 0}, true);
    platform.SetKinematic(true);
    platform.SetFixedRotation(true);
    platform.SetAngularVelocity(2);
    REQUIRE(platform.angularVelocity == 2);
}

TEST_CASE("A body with fixed rotation stays upright through hits and ledges", "[fixed-rotation]") {
    for (const bool speculative : {true, false})
    for (const bool ccd : {false, true}) {
        CAPTURE(speculative, ccd);
        World world(Order(speculative));
        AddGravity(world);
        Box(world, 20, 1, {0, -0.5f}, true);
        auto character = Upright(world, 0.5f, 1.8f, {0, 0.9f});
        // Centre of mass past the edge: any other body would tip off.
        auto ledge = Upright(world, 0.5f, 1.8f, {10.2f, 0.9f});
        character->SetCcdEnabled(ccd);
        ledge->SetCcdEnabled(ccd);
        auto ball = std::make_shared<RigidBody>(Circle(0.2f), Rough, Vector2{-4, 1.6f});
        ball->SetCcdEnabled(ccd);
        ball->SetVelocity({15, 0});
        world.addBody(ball);
        float pushed = 0;
        for (int i = 0; i < 300; ++i) {
            character->ApplyTorque(50);
            world.step(dt);
            pushed = std::max(pushed, character->position.x);
            REQUIRE(character->orientation == 0);
            REQUIRE(character->angularVelocity == 0);
            REQUIRE(ledge->orientation == 0);
        }
        REQUIRE(pushed > 0.05f);
        REQUIRE(std::abs(character->position.y - 0.9f) < 0.01f);
        REQUIRE(std::abs(ledge->position.y - 0.9f) < 0.01f);
    }
}

TEST_CASE("Other bodies still turn against a fixed one", "[fixed-rotation]") {
    for (const bool speculative : {true, false}) {
        World world(Order(speculative));
        AddGravity(world);
        Box(world, 20, 1, {0, -0.5f}, true);
        auto post = Upright(world, 0.4f, 1, {0, 0.5f});
        auto plank = Box(world, 3, 0.1f, {0.8f, 1.05f});
        for (int i = 0; i < 60; ++i) world.step(dt);
        REQUIRE(post->orientation == 0);
        REQUIRE(plank->orientation < -0.2f);
    }
}

TEST_CASE("Every joint accepts bodies that cannot turn", "[fixed-rotation][joints]") {
    for (const bool speculative : {true, false})
    for (const bool substeps : {false, true})
    for (const bool bothFixed : {false, true})
    for (int kind = 0; kind < 8; ++kind) {
        CAPTURE(speculative, substeps, bothFixed, kind);
        World world(Order(speculative, substeps));
        AddGravity(world);
        // Hung from a static body: with bothFixed the joint has no angular
        // mass at all.
        auto anchor = Box(world, 1, 0.2f, {0, 0}, true);
        auto top = Box(world, 0.5f, 0.5f, {0, -1}), low = Box(world, 0.5f, 0.5f, {0.1f, -2});
        top->SetFixedRotation(true);
        low->SetFixedRotation(bothFixed);
        world.addJoint(std::make_shared<DistanceJoint>(anchor, top, 1.0f));
        JointPtr joint;
        if (kind == 0) joint = std::make_shared<DistanceJoint>(top, low, 1.0f);
        if (kind == 1 || kind == 2) {
            auto hinge = std::make_shared<RevoluteJoint>(top, low, Vector2{0, -0.5f}, Vector2{-0.1f, 0.5f});
            if (kind == 2) {
                hinge->setMotor(true, 2, 5);
                hinge->setLimits(true, -0.5f, 0.5f);
            }
            joint = hinge;
        }
        if (kind == 3 || kind == 4) {
            auto weld = std::make_shared<WeldJoint>(top, low, Vector2{0, -0.5f}, Vector2{-0.1f, 0.5f});
            if (kind == 4) weld->setAngularSpring(3, 0.5f);
            joint = weld;
        }
        if (kind == 5 || kind == 6) {
            auto slider = std::make_shared<PrismaticJoint>(top, low, Vector2{0, 1}, Vector2{0, 0}, Vector2{-0.1f, 0});
            slider->setLimits(true, -1.2f, -0.8f);
            if (kind == 6) slider->setMotor(true, 1, 20);
            joint = slider;
        }
        if (kind == 7) {
            auto wheel = std::make_shared<WheelJoint>(top, low, Vector2{0, 1}, Vector2{0, -1}, Vector2{-0.1f, 0});
            wheel->setSpring(4, 0.7f);
            wheel->setMotor(true, 3, 5);
            joint = wheel;
        }
        world.addJoint(joint);
        for (int i = 0; i < 300; ++i) REQUIRE_NOTHROW(world.step(dt));
        REQUIRE(top->orientation == 0);
        if (bothFixed) REQUIRE(low->orientation == 0);
        REQUIRE(std::abs((top->position - anchor->position).magnitude() - 1) < 0.02f);
        REQUIRE((low->position - top->position).magnitude() < 1.4f);
        REQUIRE((low->position - top->position).magnitude() > 0.6f);
        REQUIRE(low->velocity.magnitude() < 5);
    }
}
