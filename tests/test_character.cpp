#include "catch_amalgamated.hpp"
#include "physics/physics.h"
#include <cmath>

using namespace PhysicsEngine;
using Catch::Approx;

namespace {
constexpr float Dt = 1.0f / 60;
struct Level {
    World world;
    Level() { world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -25})); }
    RigidBodyPtr box(float w, float h, float x, float y, bool fixed = true, float density = 1) {
        auto body = std::make_shared<RigidBody>(Polygon::MakeBox(w, h), Material{density, 0, 0.6f, 0.5f}, Vector2{x, y}, fixed);
        world.addBody(body);
        return body;
    }
    RigidBodyPtr terrain(const std::vector<Vector2>& points) {
        auto body = std::make_shared<RigidBody>(Compound::Terrain(points), Material{1, 0, 0.6f, 0.5f}, Vector2{}, true);
        world.addBody(body);
        return body;
    }
    void run(CharacterController& c, int steps) { for (int i = 0; i < steps; ++i) { c.update(Dt); world.step(Dt); } }
};
}

TEST_CASE("A character lands, walks and stops", "[game][character]") {
    Level level;
    level.box(100, 1, 0, -0.5f);
    CharacterController hero(level.world, {0, 2});
    level.run(hero, 60);
    REQUIRE(hero.isGrounded());
    REQUIRE(hero.getFeet().y == Approx(0).margin(0.01));
    hero.move(1);
    level.run(hero, 60);
    REQUIRE(hero.getVelocity().x == Approx(6));
    const float x = hero.getPosition().x;
    level.run(hero, 60);
    REQUIRE(hero.getPosition().x - x == Approx(6).epsilon(1e-3));
    REQUIRE(hero.getFeet().y == Approx(0).margin(0.01));
    hero.move(0);
    level.run(hero, 10);
    REQUIRE(hero.getVelocity().x == 0);
}

TEST_CASE("Jumps reach the set height, short ones less", "[game][character]") {
    for (const float dt : {1.0f / 30, 1.0f / 60, 1.0f / 144}) {
        Level level;
        level.box(100, 1, 0, -0.5f);
        CharacterController hero(level.world, {0, 0.71f});
        const auto apex = [&](bool tap) {
            for (float t = 0; t < 0.5f; t += dt) { hero.update(dt); level.world.step(dt); }
            REQUIRE(hero.isGrounded());
            hero.jump();
            if (tap) hero.releaseJump();
            float top = 0;
            for (float t = 0; t < 0.6f; t += dt) {
                hero.update(dt);
                if (t == 0) REQUIRE(hero.justJumped());
                level.world.step(dt);
                top = std::max(top, hero.getFeet().y);
            }
            for (float t = 0; t < 0.6f; t += dt) { hero.update(dt); level.world.step(dt); }
            return top;
        };
        REQUIRE(apex(false) == Approx(2).margin(0.025));
        REQUIRE(apex(true) == Approx(2 * 0.45 * 0.45).margin(0.03));
    }
}

TEST_CASE("Coyote time, jump buffering and air jumps", "[game][character]") {
    Level level;
    level.box(4, 1, 0, -0.5f);
    level.box(100, 1, 0, -10.5f);
    CharacterSettings settings;
    CharacterController hero(level.world, {1, 0.71f}, settings);
    level.run(hero, 10);
    hero.move(1);
    while (hero.isGrounded()) level.run(hero, 1);
    hero.jump(); // one step late
    level.run(hero, 1);
    REQUIRE(hero.justJumped());
    hero.move(0);
    while (hero.getFeet().y > -9.6f) level.run(hero, 1);
    REQUIRE_FALSE(hero.isGrounded());
    hero.jump(); // just before landing
    bool again = false;
    for (int i = 0; i < 8; ++i) { level.run(hero, 1); again = again || hero.justJumped(); }
    REQUIRE(again);
    hero.jump(); // no air jumps
    level.run(hero, 1);
    REQUIRE_FALSE(hero.justJumped());
    settings.airJumps = 1;
    hero.setSettings(settings);
    level.run(hero, 90);
    hero.jump();
    level.run(hero, 12);
    hero.jump();
    level.run(hero, 1);
    REQUIRE(hero.justJumped());
    hero.jump();
    level.run(hero, 1);
    REQUIRE_FALSE(hero.justJumped());
}

TEST_CASE("Walls stop it and low steps do not", "[game][character]") {
    Level level;
    level.box(100, 1, 0, -0.5f);
    level.box(1, 5, 5, 2.5f);
    for (int i = 0; i < 6; ++i) level.box(1, 0.25f * (i + 1), -3.5f - i, 0.125f * (i + 1)); // stairs down to x = -3
    CharacterController hero(level.world, {0, 0.71f});
    hero.move(1);
    level.run(hero, 120);
    REQUIRE(hero.getPosition().x == Approx(4.2).margin(0.02));
    REQUIRE(hero.getWall() == 1);
    REQUIRE(hero.getVelocity().x == Approx(0).margin(1e-4));
    REQUIRE(hero.isGrounded());
    hero.jump();
    level.run(hero, 15); // sliding up along it
    REQUIRE(hero.getFeet().y > 1.4f);
    REQUIRE(hero.getPosition().x == Approx(4.2).margin(0.02));
    level.run(hero, 60);
    hero.move(-1);
    bool always = true;
    int steps = 0;
    while (hero.getPosition().x > -8.5f && ++steps < 300) { level.run(hero, 1); always = always && hero.isGrounded(); }
    REQUIRE(always);
    REQUIRE(steps < 150); // 12.7 m at 6 m/s is 127
    REQUIRE(hero.getFeet().y == Approx(1.5).margin(0.02));
    hero.move(1);
    steps = 0;
    while (hero.getPosition().x < 0 && ++steps < 300) { level.run(hero, 1); always = always && hero.isGrounded(); }
    REQUIRE(always); // and down again without a hop
    REQUIRE(hero.getFeet().y == Approx(0).margin(0.02));
}

TEST_CASE("It walks gentle slopes at full speed and slides off steep ones", "[game][character]") {
    Level level;
    const float rise = 5 * std::tan(0.7f);
    level.terrain({{-20, 0}, {0, 0}, {5, rise}, {10, rise}, {15, 0}, {20, 0}, {22, 6}, {30, 6}});
    CharacterController hero(level.world, {-2, 0.71f});
    level.run(hero, 20);
    hero.move(1);
    bool always = true;
    int climbing = 0, steps = 0;
    while (hero.getPosition().x < 17 && ++steps < 600) {
        level.run(hero, 1);
        always = always && hero.isGrounded();
        const float x = hero.getPosition().x;
        climbing += x > 1 && x < 4;
    }
    REQUIRE(always);
    REQUIRE(climbing == Approx(3 / std::cos(0.7) / 6 * 60).margin(2));
    // tan^-1(3) is too steep.
    level.run(hero, 180);
    REQUIRE(hero.getPosition().x < 20.5f);
    REQUIRE(hero.getFeet().y < 0.3f);
    hero.move(0);
    const float still = hero.getPosition().x;
    level.run(hero, 60);
    REQUIRE(hero.getPosition().x == Approx(still).margin(0.02));
    hero.teleport({21, 5});
    level.run(hero, 120);
    REQUIRE(hero.getFeet().y < 0.3f);
    // Resting on a slope it does not creep.
    hero.teleport({2.5f, 6});
    level.run(hero, 60);
    const Vector2 rest = hero.getPosition();
    level.run(hero, 300);
    REQUIRE(hero.getPosition().x == Approx(rest.x).margin(1e-3));
    REQUIRE(hero.isGrounded());
}

TEST_CASE("It rides moving platforms and keeps their speed when jumping", "[game][character]") {
    Level level;
    auto lift = level.box(4, 0.5f, 0, 0);
    lift->SetKinematic(true);
    CharacterController hero(level.world, {1, 1.2f});
    level.run(hero, 20);
    float t = 0;
    for (int i = 0; i < 400; ++i, t += Dt) {
        lift->SetVelocity({3 * std::cos(t), 2 * std::sin(2 * t)});
        hero.update(Dt);
        level.world.step(Dt);
        INFO("step " << i);
        REQUIRE(hero.isGrounded());
        REQUIRE(hero.getPosition().x - lift->GetPosition().x == Approx(1).margin(0.01));
        REQUIRE(hero.getFeet().y - lift->GetPosition().y == Approx(0.25).margin(0.03));
    }
    lift->SetVelocity({3, 0});
    level.run(hero, 5);
    hero.jump();
    level.run(hero, 30);
    REQUIRE_FALSE(hero.isGrounded());
    REQUIRE(hero.getPosition().x - lift->GetPosition().x == Approx(1).margin(0.02));
    level.run(hero, 40);
    REQUIRE(hero.getGround() == lift);

    auto belt = level.box(100, 1, 0, 19.5f);
    belt->SetSurfaceSpeed(-2);
    hero.teleport({0, 20.8f});
    level.run(hero, 30);
    REQUIRE(hero.getVelocity().x == Approx(-2));
    REQUIRE(hero.getPosition().x < -0.8f);
}

TEST_CASE("One-way platforms: up through, stand, drop", "[game][character]") {
    Level level;
    level.box(100, 1, 0, -0.5f);
    auto ledge = level.box(4, 0.2f, 0, 1.6f);
    ledge->SetOneWay(true);
    CharacterController hero(level.world, {0, 0.71f});
    level.run(hero, 10);
    hero.jump();
    level.run(hero, 90);
    REQUIRE(hero.getGround() == ledge);
    REQUIRE(hero.getFeet().y == Approx(1.7).margin(0.01));
    hero.dropThrough();
    level.run(hero, 60);
    REQUIRE(hero.getFeet().y == Approx(0).margin(0.01));
    hero.dropThrough(); // the floor is not one-way
    level.run(hero, 10);
    REQUIRE(hero.isGrounded());
    hero.teleport({-5, 0.71f});
    hero.move(1); // walking under it
    level.run(hero, 80);
    REQUIRE(hero.getPosition().x > 1);
    REQUIRE(hero.getFeet().y == Approx(0).margin(0.01));
}

TEST_CASE("It pushes crates within its strength and stands on them", "[game][character]") {
    Level level;
    level.box(100, 1, 0, -0.5f);
    auto crate = level.box(1, 1, 2, 0.5f, false, 0.5f);
    auto safe = level.box(1, 1, -4, 0.5f, false, 50);
    CharacterController hero(level.world, {0, 0.71f});
    hero.move(1);
    level.run(hero, 120);
    REQUIRE(crate->GetPosition().x > 6);
    REQUIRE(hero.getPosition().x < crate->GetPosition().x - 0.79f);
    REQUIRE(std::abs(crate->GetOrientation()) < 0.1f);
    hero.move(-1);
    level.run(hero, 240);
    REQUIRE(safe->GetPosition().x == Approx(-4).margin(0.02));
    REQUIRE(hero.getPosition().x == Approx(-3.2).margin(0.03));
    hero.jump();
    level.run(hero, 13);
    hero.move(-0.5f);
    level.run(hero, 12);
    hero.move(0);
    level.run(hero, 40);
    REQUIRE(hero.getGround() == safe);
    REQUIRE(hero.getFeet().y == Approx(1).margin(0.03));
}

TEST_CASE("Its weight tips a seesaw", "[game][character]") {
    Level level;
    auto post = level.box(0.2f, 1, 0, 0);
    auto plank = level.box(6, 0.2f, 0, 1, false, 0.5f);
    auto hinge = std::make_shared<RevoluteJoint>(post, plank, Vector2{0, 1}, Vector2{});
    level.world.addJoint(hinge);
    CharacterController hero(level.world, {2, 2.5f});
    level.run(hero, 45);
    REQUIRE(plank->GetOrientation() < -0.1f);
}

TEST_CASE("Closing walls and launches", "[game][character]") {
    Level level;
    level.box(100, 1, 0, -0.5f);
    auto wall = level.box(1, 4, 5, 2);
    wall->SetKinematic(true);
    wall->SetVelocity({-2, 0});
    CharacterController hero(level.world, {2, 0.71f});
    level.run(hero, 120);
    REQUIRE(hero.getPosition().x == Approx(wall->GetPosition().x - 0.8).margin(0.05)); // shoved along
    wall->SetVelocity({});
    hero.setVelocity({-8, 15});
    level.run(hero, 2);
    REQUIRE_FALSE(hero.isGrounded());
    level.run(hero, 10);
    REQUIRE(hero.getFeet().y > 1);
    level.run(hero, 1);
    float landing = 0;
    for (int i = 0; i < 120; ++i) { level.run(hero, 1); landing = std::max(landing, hero.getLandingSpeed()); }
    REQUIRE(landing == Approx(15).epsilon(0.05));
}

TEST_CASE("Characters can be rolled back", "[game][character]") {
    Level level;
    level.box(100, 1, 0, -0.5f);
    auto crate = level.box(1, 1, 2, 0.5f, false);
    CharacterController hero(level.world, {0, 0.71f});
    hero.move(1);
    level.run(hero, 25);
    const WorldState state = level.world.saveState();
    const CharacterController saved = hero;
    const auto play = [&] { level.run(hero, 20); hero.jump(); level.run(hero, 40); return std::make_pair(hero.getPosition(), crate->GetPosition()); };
    const auto first = play();
    level.world.restoreState(state);
    hero = saved;
    const auto second = play();
    REQUIRE(first.first == second.first);
    REQUIRE(first.second == second.second);
}

TEST_CASE("Character settings are checked", "[game][character]") {
    World world;
    CharacterSettings bad;
    bad.height = 0.2f;
    REQUIRE_THROWS_AS(CharacterController(world, {}, bad), std::invalid_argument);
    CharacterController hero(world, {});
    REQUIRE_THROWS_AS(hero.update(0), std::invalid_argument);
    REQUIRE_THROWS_AS(hero.move(NAN), std::invalid_argument);
}
