#include "catch_amalgamated.hpp"
#include "physics/physics.h"
#include <cmath>
#include <vector>

using namespace PhysicsEngine;
using Catch::Approx;

namespace {
constexpr float Dt = 1.0f / 60;
RigidBodyPtr Add(World& world, const Shape& shape, Vector2 at, bool fixed = false, float density = 1) {
    auto body = std::make_shared<RigidBody>(shape, Material{density, 0, 0.6f, 0.5f}, at, fixed);
    world.addBody(body);
    return body;
}
void Gravitate(World& world, float g = 10) { world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -g})); }
void Run(World& world, int steps) { for (int i = 0; i < steps; ++i) world.step(Dt); }
}

TEST_CASE("A pulley is an Atwood machine", "[game][joints]") {
    World world;
    Gravitate(world);
    auto a = Add(world, Polygon::MakeBox(1, 1), {-2, 0}, false, 3), b = Add(world, Polygon::MakeBox(1, 1), {2, 0}, false, 1);
    auto rope = std::make_shared<PulleyJoint>(a, b, Vector2{-2, 10}, Vector2{2, 10});
    world.addJoint(rope);
    Run(world, 60);
    // a = g (m1 - m2) / (m1 + m2) = 5, T = 2 m1 m2 g / (m1 + m2) = 15.
    REQUIRE(a->GetVelocity().y == Approx(-5).epsilon(0.01));
    REQUIRE(b->GetVelocity().y == Approx(5).epsilon(0.01));
    REQUIRE(a->GetPosition().y == Approx(-2.5).epsilon(0.03));
    REQUIRE(rope->getTension() == Approx(15).epsilon(0.01));
    REQUIRE(rope->getLengthA() + rope->getLengthB() == Approx(20).margin(0.01));
    REQUIRE(rope->getReactionForce().y == Approx(15).epsilon(0.01));
}

TEST_CASE("A 2:1 pulley balances half the weight", "[game][joints]") {
    World world;
    Gravitate(world);
    auto a = Add(world, Polygon::MakeBox(1, 1), {-2, 0}, false, 1), b = Add(world, Polygon::MakeBox(1, 1), {2, 0}, false, 2);
    auto rope = std::make_shared<PulleyJoint>(a, b, Vector2{-2, 10}, Vector2{2, 10}, Vector2{}, Vector2{}, 2.0f);
    world.addJoint(rope);
    Run(world, 120);
    REQUIRE(a->GetPosition().y == Approx(0).margin(0.02));
    REQUIRE(rope->getTension() == Approx(10).epsilon(0.01));
    // It only pulls: lift an end and the rope hangs slack.
    a->SetVelocity({0, 5});
    b->SetVelocity({0, 5});
    Run(world, 5);
    REQUIRE(rope->getTension() == 0);
    REQUIRE_THROWS_AS(PulleyJoint(a, b, {}, {}, {}, {}, 0.0f), std::invalid_argument);
}

TEST_CASE("Gears keep their ratio over many turns", "[game][joints]") {
    World world;
    auto frame = Add(world, Circle(0.1f), {}, true);
    auto big = Add(world, Circle(2), {0, 0}), small = Add(world, Circle(1), {3, 0});
    big->SetCollisionMaskBits(0);
    small->SetCollisionMaskBits(0);
    auto motor = std::make_shared<RevoluteJoint>(frame, big, Vector2{}, Vector2{});
    motor->setMotor(true, 6, 1000);
    world.addJoint(motor);
    world.addJoint(std::make_shared<RevoluteJoint>(frame, small, Vector2{3, 0}, Vector2{}));
    auto gear = std::make_shared<GearJoint>(big, small, 0.5f); // radius(B) / radius(A)
    world.addJoint(gear);
    Run(world, 600);
    REQUIRE(big->GetAngularVelocity() == Approx(6).epsilon(1e-3));
    REQUIRE(small->GetAngularVelocity() == Approx(-12).epsilon(1e-3));
    REQUIRE(std::abs(gear->getError()) < 1e-3);
    REQUIRE_THROWS_AS(GearJoint(big, small, 0), std::invalid_argument);
}

TEST_CASE("Gears trade torque for speed", "[game][joints]") {
    World world;
    auto a = Add(world, Circle(1), {0, 0}), b = Add(world, Circle(1), {5, 0});
    world.addJoint(std::make_shared<GearJoint>(a, b, -2.0f)); // a belt: a = 2 b
    for (int i = 0; i < 60; ++i) { a->ApplyTorque(1); world.step(Dt); }
    // Effective inertia at A: I + I / 4.
    const double inertia = a->GetInertia();
    REQUIRE(a->GetAngularVelocity() == Approx(1 / (inertia * 1.25)).epsilon(0.01));
    REQUIRE(b->GetAngularVelocity() == Approx(0.5 / (inertia * 1.25)).epsilon(0.01));
}

TEST_CASE("A motor joint moves to its offset with limited force", "[game][joints]") {
    World world;
    Gravitate(world);
    auto ground = Add(world, Circle(0.1f), {}, true);
    auto box = Add(world, Polygon::MakeBox(1, 1), {0, 0});
    auto motor = std::make_shared<MotorJoint>(ground, box, 100.0f, 50.0f);
    world.addJoint(motor);
    motor->setLinearOffset({2, 3});
    motor->setAngularOffset(1);
    Run(world, 240);
    REQUIRE(box->GetPosition().x == Approx(2).margin(0.01));
    REQUIRE(box->GetPosition().y == Approx(3).margin(0.02));
    REQUIRE(box->GetOrientation() == Approx(1).margin(0.01));
    REQUIRE(motor->getReactionForce().y == Approx(10).epsilon(0.02)); // the weight
    motor->setMaxForce(4); // too weak to carry it: falls at g - 4
    Run(world, 60);
    REQUIRE(box->GetVelocity().y == Approx(-6).epsilon(0.05));
}

TEST_CASE("A motor joint without correction is top-down friction", "[game][joints]") {
    World world;
    auto ground = Add(world, Circle(0.1f), {-50, 0}, true);
    auto puck = Add(world, Polygon::MakeBox(1, 1), {0, 0});
    world.addJoint(std::make_shared<MotorJoint>(ground, puck, 2.0f, 1.0f, 0.0f));
    puck->SetVelocity({3, 4});
    Run(world, 60);
    REQUIRE(puck->GetVelocity().x == Approx(3 * 0.6).epsilon(0.02)); // 5 - 2 m/s
    REQUIRE(puck->GetVelocity().y == Approx(4 * 0.6).epsilon(0.02));
    Run(world, 120);
    REQUIRE(std::hypot(puck->GetVelocity().x, puck->GetVelocity().y) < 1e-3);
}

TEST_CASE("Reaction forces carry the load of every joint", "[game][joints]") {
    const auto check = [](auto make, const char* name) {
        INFO(name);
        World world;
        Gravitate(world);
        auto top = Add(world, Circle(0.1f), {0, 5}, true);
        auto load = Add(world, Polygon::MakeBox(1, 1), {0, 4});
        JointPtr joint = make(top, load);
        world.addJoint(joint);
        Run(world, 400);
        load->Wake();
        world.step(Dt);
        REQUIRE(joint->getReactionForce().y == Approx(10).epsilon(0.03));
        REQUIRE(joint->getReactionForce().x == Approx(0).margin(0.1));
    };
    check([](auto a, auto b) { return std::make_shared<DistanceJoint>(a, b, 1.0f); }, "rod");
    check([](auto a, auto b) { auto j = std::make_shared<DistanceJoint>(a, b, 1.0f); j->setSpring(2, 1); return j; }, "spring");
    check([](auto a, auto b) { return std::make_shared<RevoluteJoint>(a, b, Vector2{}, Vector2{0, 1}); }, "hinge");
    check([](auto a, auto b) { return std::make_shared<WeldJoint>(a, b, Vector2{0, -1}, Vector2{}); }, "weld");
    check([](auto a, auto b) { return std::make_shared<PrismaticJoint>(a, b, Vector2{1, 0}, Vector2{0, -1}, Vector2{}); }, "slider");
    check([](auto a, auto b) { auto j = std::make_shared<WheelJoint>(a, b, Vector2{0, -1}, Vector2{}, Vector2{0, 1}); j->setSpring(3, 1); return j; }, "wheel");
}

TEST_CASE("Overloaded joints break and say so", "[game][joints]") {
    struct Log : ICollisionListener {
        std::vector<JointBreakEvent> breaks;
        void onJointBreak(const JointBreakEvent& e) override { breaks.push_back(e); }
    } log;
    World world;
    Gravitate(world);
    world.addCollisionListener(&log);
    auto top = Add(world, Circle(0.1f), {0, 5}, true);
    auto load = Add(world, Polygon::MakeBox(1, 1), {0, 4});
    auto rope = std::make_shared<DistanceJoint>(top, load, 1.0f);
    rope->setBreakLimits(25);
    world.addJoint(rope);
    Run(world, 60);
    REQUIRE(log.breaks.empty());
    auto extra = Add(world, Polygon::MakeBox(1, 1), {0, 3});
    world.addJoint(std::make_shared<WeldJoint>(load, extra, Vector2{0, -0.5f}, Vector2{0, 0.5f}));
    Run(world, 60);
    REQUIRE(log.breaks.empty()); // 20 N holds
    auto more = Add(world, Polygon::MakeBox(1, 1), {0, 2});
    world.addJoint(std::make_shared<WeldJoint>(extra, more, Vector2{0, -0.5f}, Vector2{0, 0.5f}));
    Run(world, 60);
    REQUIRE(log.breaks.size() == 1);
    REQUIRE(log.breaks[0].joint == rope);
    REQUIRE(log.breaks[0].force > 25);
    REQUIRE(world.getJoints().size() == 2);
    REQUIRE(load->GetPosition().y < 3);
    REQUIRE_THROWS_AS(rope->setBreakLimits(-1), std::invalid_argument);
    REQUIRE_THROWS_AS(rope->setBreakLimits(NAN), std::invalid_argument);
}
