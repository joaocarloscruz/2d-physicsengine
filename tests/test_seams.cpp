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

TEST_CASE("A light body squeezed by a fast one stays out of the floor", "[seams][mass-ratio]") {
    // The light body rests on the floor when a much heavier, faster one hits
    // it. The contact solve does not converge at this mass ratio, and the
    // speed left over would carry the light body through the floor in a step.
    for (const float ratio : {20.f, 200.f, 2000.f})
    for (const float speed : {30.f, 60.f, 120.f})
    for (const float offset : {0.f, 0.1f, 0.3f}) {
        CAPTURE(ratio, speed, offset);
        World world;
        world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f}));
        world.addBody(std::make_shared<RigidBody>(Polygon::MakeBox(20, 0.5f), Material{}, Vector2{0, -0.25f}, true));
        auto light = std::make_shared<RigidBody>(Polygon::MakeBox(0.8f, 0.1f), Material{1, 0.3f, 0.5f, 0.4f}, Vector2{0, 0.05f});
        auto heavy = std::make_shared<RigidBody>(Circle(0.3f), Material{1, 0.3f, 0.5f, 0.4f}, Vector2{offset, 1.2f});
        world.addBody(light);
        world.addBody(heavy);
        heavy->SetMass(light->GetMass() * ratio);
        heavy->SetVelocity({0, -speed});
        for (int i = 0; i < 60; ++i) {
            world.step(dt);
            REQUIRE(light->position.y > 0);
            REQUIRE(heavy->position.y > 0);
        }
    }
}

TEST_CASE("A bounce never adds energy", "[restitution]") {
    // Restitution sets the speed at the contact point. On an oblique hit with
    // friction, giving that speed back can take more energy than the impact
    // absorbed; the bounce is then cut to what is available.
    for (const bool ccd : {false, true})
    for (const int kind : {0, 1, 2})
    for (int seed = 0; seed < 200; ++seed) {
        CAPTURE(ccd, kind, seed);
        const auto pick = [&](int k, float low, float high) {
            const double x = std::sin(seed * 12.9898 + k * 78.233) * 43758.5453;
            return low + (high - low) * static_cast<float>(x - std::floor(x));
        };
        World world;
        const Material material{1, pick(0, 0.3f, 0.9f), pick(1, 0, 1.5f), pick(1, 0, 1.5f)};
        world.addBody(std::make_shared<RigidBody>(Polygon::MakeBox(200, 1), material, Vector2{0, -1.6f}, true));
        std::shared_ptr<RigidBody> body;
        if (kind == 0) body = std::make_shared<RigidBody>(Polygon::MakeBox(1, 0.3f), material, Vector2{0, 0});
        if (kind == 1) body = std::make_shared<RigidBody>(Circle(0.3f), material, Vector2{0, 0});
        if (kind == 2) body = std::make_shared<RigidBody>(Capsule(0.4f, 0.15f), material, Vector2{0, 0});
        body->SetOrientation(pick(2, 0, 6));
        body->SetAngularVelocity(pick(3, -20, 20));
        body->SetVelocity({pick(4, -10, 10), -10});
        body->SetCcdEnabled(ccd);
        world.addBody(body);
        const auto energy = [&] {
            return 0.5 * body->GetMass() * body->velocity.magnitudeSquared()
                + 0.5 * body->GetInertia() * body->angularVelocity * body->angularVelocity;
        };
        const double start = energy();
        double before = start;
        for (int i = 0; i < 40; ++i) {
            world.step(dt);
            REQUIRE(energy() <= before * 1.01 + 1e-3 * start);
            before = energy();
        }
    }
}
