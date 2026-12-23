// Floors built from flush static bodies act as one surface.
#include "catch_amalgamated.hpp"
#include "physics/physics.h"

#include <algorithm>
#include <cmath>
#include <memory>

using namespace PhysicsEngine;

namespace {
constexpr float dt = 1.0f / 60.0f;
const Material Smooth{1, 0, 0, 0};
// Kind 0: box, 1: circle, 2: capsule; its lowest point at the origin.
RigidBodyPtr Slider(int kind, Vector2 at, float& height) {
    height = kind == 2 ? 0.2f : 0.4f;
    if (kind == 0) return std::make_shared<RigidBody>(Polygon::MakeBox(0.8f, 0.8f), Smooth, at);
    if (kind == 1) return std::make_shared<RigidBody>(Circle(0.4f), Smooth, at);
    return std::make_shared<RigidBody>(Capsule(0.3f, 0.2f), Smooth, at);
}
void Tile(World& world, float x, float top) {
    world.addBody(std::make_shared<RigidBody>(Polygon::MakeBox(1, 1), Smooth, Vector2{x, top - 0.5f}, true));
}
}

TEST_CASE("A frictionless body keeps its speed across tile seams", "[seams]") {
    for (const bool speculative : {true, false})
    for (const bool ccd : {false, true})
    for (const int kind : {0, 1, 2})
    for (const float speed : {2.f, 12.f, 30.f}) {
        CAPTURE(speculative, ccd, kind, speed);
        SimulationConfig config;
        config.enableSpeculativeContacts = speculative;
        World world(config);
        world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f}));
        for (int i = 0; i < 80; ++i) Tile(world, static_cast<float>(i), 0);
        float height = 0;
        auto body = Slider(kind, {1, 0}, height);
        body->SetPosition({1, height});
        body->SetCcdEnabled(ccd);
        body->SetVelocity({speed, 0});
        world.addBody(body);
        float lift = 0;
        for (int i = 0; i < 120; ++i) {
            world.step(dt);
            lift = std::max(lift, std::abs(body->position.y - height));
        }
        REQUIRE(std::abs(body->velocity.x - speed) < 0.02f * speed);
        REQUIRE(lift < (speculative ? 0.003f : 0.008f));
    }
}

TEST_CASE("Tiles that rise above the floor still block", "[seams]") {
    for (const bool speculative : {true, false})
    for (const bool ccd : {false, true})
    for (const int kind : {0, 1, 2}) {
        CAPTURE(speculative, ccd, kind);
        SimulationConfig config;
        config.enableSpeculativeContacts = speculative;
        World world(config);
        world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f}));
        for (int i = -10; i < 20; ++i) Tile(world, static_cast<float>(i), i < 10 ? 0.f : 1.f);
        float height = 0;
        auto body = Slider(kind, {1, 0}, height);
        body->SetPosition({1, height});
        body->SetCcdEnabled(ccd);
        body->SetVelocity({5, 0});
        world.addBody(body);
        float farthest = 0;
        for (int i = 0; i < 240; ++i) {
            world.step(dt);
            farthest = std::max(farthest, body->position.x);
        }
        const float reach = kind == 2 ? 0.5f : 0.4f;
        REQUIRE(farthest < 9.5f - reach + 0.02f);
        REQUIRE(farthest > 9.5f - reach - 0.05f);
        REQUIRE(std::abs(body->position.y - height) < 0.01f);
    }
}

TEST_CASE("A body falling onto a seam lands on it", "[seams]") {
    for (const bool ccd : {false, true})
    for (const int kind : {0, 1, 2})
    for (const float speed : {0.f, 40.f}) {
        CAPTURE(ccd, kind, speed);
        World world;
        world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f}));
        for (int i = -2; i < 3; ++i) Tile(world, static_cast<float>(i), 0);
        float height = 0;
        auto body = Slider(kind, {0.5f, 0}, height);
        body->SetPosition({0.5f, height + 1});
        body->SetCcdEnabled(ccd);
        body->SetVelocity({0, -speed});
        world.addBody(body);
        for (int i = 0; i < 120; ++i) world.step(dt);
        REQUIRE(std::abs(body->position.y - height) < 0.01f);
        REQUIRE(std::abs(body->position.x - 0.5f) < 0.01f);
    }
}
