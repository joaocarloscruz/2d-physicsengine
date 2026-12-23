// Bodies that follow their velocity, and what they push, carry and wake.
#include "catch_amalgamated.hpp"
#include "physics/physics.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>

using namespace PhysicsEngine;

namespace {
constexpr float dt = 1.0f / 60.0f;
SimulationConfig Order(bool speculative, bool sleeping = false) {
    SimulationConfig config;
    config.enableSpeculativeContacts = speculative;
    config.enableSleeping = sleeping;
    return config;
}
RigidBodyPtr Box(World& world, float width, float height, Vector2 at, bool isStatic = false) {
    auto body = std::make_shared<RigidBody>(Polygon::MakeBox(width, height), Material{1, 0, 0.6f, 0.4f}, at, isStatic);
    world.addBody(body);
    return body;
}
RigidBodyPtr Platform(World& world, float width, float height, Vector2 at) {
    auto body = Box(world, width, height, at, true);
    body->SetKinematic(true);
    return body;
}
void AddGravity(World& world) { world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f})); }
}

TEST_CASE("Only static bodies can be kinematic", "[kinematic]") {
    RigidBody dynamic(Circle(1), Material{}, Vector2{0, 0});
    REQUIRE_THROWS_AS(dynamic.SetKinematic(true), std::logic_error);
    REQUIRE_FALSE(dynamic.IsKinematic());
    REQUIRE_NOTHROW(dynamic.SetKinematic(false));
    RigidBody fixed(Circle(1), Material{}, Vector2{0, 0}, true);
    REQUIRE_FALSE(fixed.IsKinematic());
    fixed.SetKinematic(true);
    REQUIRE(fixed.IsKinematic());
    REQUIRE(fixed.IsStatic());
    REQUIRE(fixed.GetInverseMass() == 0);
}

TEST_CASE("A kinematic body follows its velocity and nothing else", "[kinematic]") {
    for (const bool speculative : {true, false}) {
        World world(Order(speculative));
        AddGravity(world);
        auto body = Platform(world, 1, 1, {0, 0});
        auto plain = Box(world, 1, 1, {50, 0}, true);
        plain->SetVelocity({1, 0}); // a static body with a velocity is a conveyor belt
        auto hit = Box(world, 1, 1, {2, 0});
        hit->SetVelocity({-20, 0});
        body->SetVelocity({1, 0.5f});
        body->SetAngularVelocity(0.5f);
        body->ApplyForce({1000, 1000});
        for (int i = 0; i < 120; ++i) world.step(dt);
        REQUIRE(std::abs(body->position.x - 2) < 1e-4f);
        REQUIRE(std::abs(body->position.y - 1) < 1e-4f);
        REQUIRE(std::abs(body->orientation - 1) < 1e-4f);
        REQUIRE(body->velocity == Vector2{1, 0.5f});
        REQUIRE(plain->position == Vector2{50, 0});
        world.step(0);
        REQUIRE(std::abs(body->position.x - 2) < 1e-4f);
    }
}

TEST_CASE("A moving platform carries a stack", "[kinematic]") {
    for (const bool speculative : {true, false})
    for (const bool ccd : {false, true})
    for (const bool sleeping : {false, true})
    for (const bool vertical : {false, true}) {
        // The legacy order lets CCD bodies creep on each other; see
        // docs/kinematic-bodies.md.
        if (!speculative && ccd) continue;
        CAPTURE(speculative, ccd, sleeping, vertical);
        World world(Order(speculative, sleeping));
        AddGravity(world);
        auto platform = Platform(world, 6, 0.5f, {0, 0});
        auto lower = Box(world, 1, 1, {0, 0.75f}), upper = Box(world, 1, 1, {0, 1.75f});
        lower->SetCcdEnabled(ccd);
        upper->SetCcdEnabled(ccd);
        float gap = 0;
        for (int i = 0; i < 600; ++i) {
            const float speed = 1.5f * std::sin(i * dt);
            platform->SetVelocity(vertical ? Vector2{0, speed} : Vector2{speed, 0});
            world.step(dt);
            gap = std::max(gap, std::abs(lower->position.y - platform->position.y - 0.75f));
        }
        REQUIRE(std::abs(lower->position.x - platform->position.x) < 0.02f);
        REQUIRE(std::abs(upper->position.x - platform->position.x) < 0.02f);
        REQUIRE(gap < (speculative ? 0.001f : 0.012f));
    }
}

TEST_CASE("A kinematic body wakes and pushes a sleeping one", "[kinematic][sleeping]") {
    for (const bool speculative : {true, false}) {
        World world(Order(speculative, true));
        auto pusher = Platform(world, 1, 1, {0, 0});
        auto box = Box(world, 1, 1, {3, 0});
        for (int i = 0; i < 120; ++i) world.step(dt);
        REQUIRE_FALSE(box->IsAwake());
        pusher->SetVelocity({5, 0});
        for (int i = 0; i < 120; ++i) world.step(dt);
        REQUIRE(box->IsAwake());
        REQUIRE(std::abs(box->position.x - pusher->position.x - 1) < 0.012f);
        REQUIRE(std::abs(box->velocity.x - 5) < 1e-3f);
    }
}

TEST_CASE("Joints follow a kinematic anchor out of sleep", "[kinematic][joints]") {
    for (const bool speculative : {true, false}) {
        World world(Order(speculative, true));
        AddGravity(world);
        auto anchor = Platform(world, 1, 0.2f, {0, 0});
        auto load = Box(world, 0.5f, 0.5f, {0, -1});
        world.addJoint(std::make_shared<DistanceJoint>(anchor, load, 1.0f));
        for (int i = 0; i < 200; ++i) world.step(dt);
        REQUIRE_FALSE(load->IsAwake());
        anchor->SetVelocity({1, 0.5f});
        for (int i = 0; i < 180; ++i) {
            world.step(dt);
            REQUIRE(std::abs((load->position - anchor->position).magnitude() - 1) < 1e-4f);
        }
        REQUIRE(load->position.x > 2);
    }
}

TEST_CASE("A fast bullet does not cross an oncoming kinematic wall", "[kinematic][ccd]") {
    for (const bool speculative : {true, false})
    for (const int shape : {0, 1}) {
        World world(Order(speculative));
        auto wall = Platform(world, 0.05f, 4, {5, 0});
        wall->SetVelocity({-30, 0});
        auto bullet = shape ? Box(world, 0.1f, 0.1f, {0, 0})
                            : std::make_shared<RigidBody>(Circle(0.05f), Material{1, 0, 0, 0}, Vector2{0, 0});
        if (!shape) world.addBody(bullet);
        bullet->SetCcdEnabled(true);
        bullet->SetVelocity({200, 0});
        for (int i = 0; i < 10; ++i) {
            world.step(dt);
            REQUIRE(bullet->position.x < wall->position.x);
        }
        REQUIRE(std::abs(wall->position.x) < 1e-4f);
        REQUIRE(std::abs(bullet->velocity.x + 30) < 0.1f);
    }
}
