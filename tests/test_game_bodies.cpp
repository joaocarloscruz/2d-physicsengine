#include "catch_amalgamated.hpp"
#include "physics/physics.h"
#include <cmath>
#include <vector>

using namespace PhysicsEngine;
using Catch::Approx;

namespace {
constexpr float Dt = 1.0f / 60;
const Material Dull{1.0f, 0.0f, 0.6f, 0.5f};
RigidBodyPtr Add(World& world, const Shape& shape, Vector2 at, bool fixed = false, Material m = Dull) {
    auto body = std::make_shared<RigidBody>(shape, m, at, fixed);
    world.addBody(body);
    return body;
}
void Gravitate(World& world, float g = 9.81f) { world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -g})); }
void AllowSleep(World& world) {
    SimulationConfig config = world.getSimulationConfig();
    config.enableSleeping = true;
    world.setSimulationConfig(config);
}
void Run(World& world, int steps) { for (int i = 0; i < steps; ++i) world.step(Dt); }
}

TEST_CASE("Damping decays motion at its rate, stably", "[game][body]") {
    for (const bool speculative : {true, false}) {
        World world;
        SimulationConfig config = world.getSimulationConfig();
        config.enableSpeculativeContacts = speculative;
        config.enableSleeping = false;
        world.setSimulationConfig(config);
        auto body = Add(world, Circle(1), {});
        body->SetVelocity({10, 0});
        body->SetAngularVelocity(4);
        body->SetLinearDamping(1);
        body->SetAngularDamping(2);
        Run(world, 60);
        // v' = v / (1 + c h) each step: e^-c in the limit.
        REQUIRE(body->GetVelocity().x == Approx(10 * std::exp(-1)).epsilon(0.01));
        REQUIRE(body->GetAngularVelocity() == Approx(4 * std::exp(-2)).epsilon(0.04));
        body->SetVelocity({10, 0});
        body->SetLinearDamping(1e6f);
        Run(world, 1);
        REQUIRE(body->GetVelocity().x >= 0);
        REQUIRE(body->GetVelocity().x < 0.01f);
    }
    RigidBody body(Circle(1), Dull, {});
    REQUIRE_THROWS_AS(body.SetLinearDamping(-1), std::invalid_argument);
}

TEST_CASE("Damped falling reaches terminal speed", "[game][body]") {
    World world;
    Gravitate(world);
    auto body = Add(world, Circle(1), {});
    body->SetLinearDamping(2);
    Run(world, 600);
    REQUIRE(body->GetVelocity().y == Approx(-9.81 / 2).epsilon(1e-3));
}

TEST_CASE("Gravity scale applies per body", "[game][body]") {
    World world;
    Gravitate(world);
    auto normal = Add(world, Circle(0.5f), {0, 0}), floating = Add(world, Circle(0.5f), {5, 0}), rising = Add(world, Circle(0.5f), {10, 0});
    floating->SetGravityScale(0);
    rising->SetGravityScale(-0.5f);
    Run(world, 60);
    REQUIRE(normal->GetPosition().y < -4.5f);
    REQUIRE(floating->GetPosition().y == 0);
    REQUIRE(rising->GetPosition().y == Approx(-0.5 * normal->GetPosition().y).epsilon(1e-4));
}

TEST_CASE("Forces and impulses at a point turn the body", "[game][body]") {
    RigidBody body(Polygon::MakeBox(2, 1), Dull, {3, 4});
    body.SetOrientation(0.7f);
    REQUIRE(body.GetLocalPoint(body.GetWorldPoint({0.3f, -0.2f})).x == Approx(0.3f));
    REQUIRE(body.GetLocalVector(body.GetWorldVector({0, 1})).y == Approx(1));
    body.ApplyImpulseAt({0, 2}, {4, 4});
    REQUIRE(body.GetVelocity().y == Approx(1)); // mass 2
    REQUIRE(body.GetAngularVelocity() == Approx(2 / body.GetInertia()));
    body.ApplyAngularImpulse(-2);
    REQUIRE(body.GetAngularVelocity() == Approx(0).margin(1e-6));
    body.ApplyForceAt({5, 0}, {3, 6});
    REQUIRE(body.torque == Approx(-10));
}

TEST_CASE("Conveyor belts carry bodies at their speed", "[game][body]") {
    for (const float speed : {2.0f, -3.0f}) {
        World world;
        Gravitate(world);
        auto belt = Add(world, Polygon::MakeBox(60, 1), {0, -0.5f}, true);
        auto crate = Add(world, Polygon::MakeBox(1, 1), {0, 0.5f});
        belt->SetSurfaceSpeed(speed);
        Run(world, 120);
        REQUIRE(crate->GetVelocity().x == Approx(speed).epsilon(1e-3));
        REQUIRE(belt->GetPosition().x == 0);
        belt->SetSurfaceSpeed(0);
        Run(world, 120);
        REQUIRE(crate->GetVelocity().x == Approx(0).margin(1e-3));
    }
    // It starts under a sleeping crate, and reaches it by friction alone.
    World world;
    AllowSleep(world);
    Gravitate(world);
    auto belt = Add(world, Polygon::MakeBox(60, 1), {0, -0.5f}, true);
    auto crate = Add(world, Polygon::MakeBox(1, 1), {0, 0.5f});
    Run(world, 120);
    REQUIRE_FALSE(crate->IsAwake());
    belt->SetSurfaceSpeed(5);
    Run(world, 30);
    REQUIRE(crate->GetVelocity().x == Approx(0.5 * 9.81 * 0.5).epsilon(0.03));
}

TEST_CASE("Bodies turn static and dynamic", "[game][body]") {
    World world;
    AllowSleep(world);
    Gravitate(world);
    auto ledge = Add(world, Polygon::MakeBox(4, 0.5f), {0, 5}, true);
    auto crate = Add(world, Polygon::MakeBox(1, 1), {0, 5.75f});
    Run(world, 90);
    REQUIRE_FALSE(crate->IsAwake());
    ledge->SetStatic(false);
    REQUIRE(ledge->GetMass() == Approx(2));
    Run(world, 30);
    REQUIRE(ledge->GetPosition().y < 4.5f);
    REQUIRE(crate->GetPosition().y < 5.2f);
    ledge->SetMass(7);
    const Vector2 at = ledge->GetPosition();
    ledge->SetStatic(true);
    Run(world, 10);
    REQUIRE(ledge->GetPosition().y == at.y);
    ledge->SetStatic(false);
    REQUIRE(ledge->GetMass() == Approx(7));

    // A joint between two bodies that both became static is left alone.
    auto a = Add(world, Circle(0.3f), {20, 0}), b = Add(world, Circle(0.3f), {21, 0});
    world.addJoint(std::make_shared<DistanceJoint>(a, b, 1.0f));
    a->SetStatic(true);
    b->SetStatic(true);
    Run(world, 5);
    REQUIRE(b->GetPosition().x == 21);
}

TEST_CASE("Sleep puts a body to rest until something wakes it", "[game][body]") {
    World world;
    AllowSleep(world);
    Gravitate(world);
    auto body = Add(world, Circle(0.5f), {0, 10});
    body->Sleep();
    Run(world, 30);
    REQUIRE(body->GetPosition().y == 10);
    auto hitter = Add(world, Circle(0.5f), {0, 12});
    Run(world, 60);
    REQUIRE(body->GetPosition().y < 10);
    REQUIRE(hitter->GetPosition().y < 12);
}

TEST_CASE("Collision groups override categories", "[game][filter]") {
    RigidBody a(Circle(1), Dull, {}), b(Circle(1), Dull, {});
    a.SetCollisionGroup(-1);
    b.SetCollisionGroup(-1);
    REQUIRE_FALSE(a.CanCollideWith(b));
    a.SetCollisionGroup(3);
    b.SetCollisionGroup(3);
    a.SetCollisionMaskBits(0);
    REQUIRE(a.CanCollideWith(b));
    b.SetCollisionGroup(4);
    REQUIRE_FALSE(a.CanCollideWith(b));
}

TEST_CASE("A contact filter decides pair by pair", "[game][filter]") {
    World world;
    Gravitate(world);
    auto floor = Add(world, Polygon::MakeBox(20, 1), {0, -0.5f}, true);
    auto ghost = Add(world, Circle(0.5f), {0, 1}), solid = Add(world, Circle(0.5f), {3, 1});
    ghost->SetCcdEnabled(true);
    world.setContactFilter([&](const RigidBody& x, const RigidBody& y) { return &x != ghost.get() && &y != ghost.get(); });
    Run(world, 60);
    REQUIRE(ghost->GetPosition().y < -2);
    REQUIRE(solid->GetPosition().y == Approx(0.5).margin(0.01));
}

TEST_CASE("The pre-solve callback changes one contact", "[game][presolve]") {
    for (const bool speculative : {true, false}) {
        for (const bool ccd : {false, true}) {
            World world;
            SimulationConfig config = world.getSimulationConfig();
            config.enableSpeculativeContacts = speculative;
            world.setSimulationConfig(config);
            Gravitate(world);
            Add(world, Polygon::MakeBox(40, 1), {0, -0.5f}, true);
            auto bouncy = Add(world, Circle(0.5f), {0, 3}), ghost = Add(world, Circle(0.5f), {5, 3}), plain = Add(world, Circle(0.5f), {10, 3});
            for (auto& b : {bouncy, ghost, plain}) b->SetCcdEnabled(ccd);
            world.setPreSolve([&](const CollisionManifold& m, ContactSettings& s) {
                for (const RigidBody* body : {m.A, m.B}) {
                    if (body == bouncy.get()) s.restitution = 1;
                    if (body == ghost.get()) s.enabled = false;
                }
            });
            float top = 0;
            for (int i = 0; i < 100; ++i) {
                world.step(Dt);
                if (i > 60) top = std::max(top, bouncy->GetPosition().y);
            }
            INFO("speculative " << speculative << ", ccd " << ccd);
            REQUIRE(top == Approx(3).epsilon(0.05));
            REQUIRE(ghost->GetPosition().y < -3);
            REQUIRE(plain->GetPosition().y == Approx(0.5).margin(0.02));
        }
    }
    World world;
    Add(world, Circle(1), {}, true);
    Add(world, Circle(1), {1, 0});
    world.setPreSolve([](const CollisionManifold&, ContactSettings& s) { s.restitution = NAN; });
    REQUIRE_THROWS_AS(world.step(Dt), std::invalid_argument);
}

TEST_CASE("One-way platforms hold from above only", "[game][oneway]") {
    for (const bool speculative : {true, false}) {
        for (const bool ccd : {false, true}) {
            INFO("speculative " << speculative << ", ccd " << ccd);
            World world;
            SimulationConfig config = world.getSimulationConfig();
            config.enableSpeculativeContacts = speculative;
            world.setSimulationConfig(config);
            Gravitate(world);
            auto platform = Add(world, Polygon::MakeBox(6, 0.3f), {0, 3}, true);
            platform->SetOneWay(true);
            // Thrown up through it, lands on top.
            auto box = Add(world, Polygon::MakeBox(0.8f, 0.8f), {0, 1});
            box->SetCcdEnabled(ccd);
            box->SetVelocity({0, 9});
            float top = 0;
            for (int i = 0; i < 40; ++i) { world.step(Dt); top = std::max(top, box->GetPosition().y); }
            REQUIRE(top > 4.5f); // barely slowed: 1 + 81 / 19.62 = 5.1
            Run(world, 150);
            REQUIRE(box->GetPosition().y == Approx(3.55).margin(0.015));
            // A second one stacks, and presses without pushing the first through.
            auto heavy = Add(world, Polygon::MakeBox(0.8f, 0.8f), {0, 5}, false, {30, 0, 0.6f, 0.5f});
            heavy->SetCcdEnabled(ccd);
            Run(world, 150);
            REQUIRE(box->GetPosition().y == Approx(3.55).margin(0.03));
            box->SetIgnoresOneWay(true);
            Run(world, 40);
            REQUIRE(box->GetPosition().y < 2.5f);
        }
    }
}

TEST_CASE("Moving through a one-way platform sideways does not catch", "[game][oneway]") {
    World world;
    auto platform = Add(world, Polygon::MakeBox(4, 1), {5, 0}, true);
    platform->SetOneWay(true);
    auto ball = Add(world, Circle(0.3f), {0, 0});
    ball->SetVelocity({8, 0});
    Run(world, 60);
    REQUIRE(ball->GetVelocity().x == Approx(8));
    REQUIRE(world.getContacts().empty());
}

TEST_CASE("Events say how hard things hit", "[game][events]") {
    struct Log : ICollisionListener {
        float speed = -1, impulse = 0;
        void onCollisionBegin(const CollisionEvent& e) override { speed = e.approachSpeed; impulse = e.impulse; }
    };
    for (const bool speculative : {true, false}) {
        for (const bool ccd : {false, true}) {
            for (const float restitution : {0.0f, 0.5f}) {
                INFO("speculative " << speculative << ", ccd " << ccd << ", restitution " << restitution);
                Log log;
                World world;
                SimulationConfig config = world.getSimulationConfig();
                config.enableSpeculativeContacts = speculative;
                world.setSimulationConfig(config);
                world.addCollisionListener(&log);
                Add(world, Polygon::MakeBox(10, 1), {0, -0.5f}, true, {1, 0, 0, 0});
                auto ball = Add(world, Circle(0.5f), {0, 1.03f}, false, {1, restitution, 0, 0});
                ball->SetCcdEnabled(ccd);
                ball->SetVelocity({0, -8});
                Run(world, 20);
                REQUIRE(log.speed == Approx(8).epsilon(1e-3));
                REQUIRE(log.impulse == Approx(ball->GetMass() * 8 * (1 + restitution)).epsilon(0.03));
            }
        }
    }
}

TEST_CASE("Static sensors report kinematic bodies", "[game][sensor]") {
    World world;
    auto zone = Add(world, Polygon::MakeBox(1, 4), {3, 0}, true);
    zone->SetSensor(true);
    auto lift = Add(world, Polygon::MakeBox(1, 1), {0, 0}, true);
    lift->SetKinematic(true);
    lift->SetVelocity({3, 0});
    auto wall = Add(world, Polygon::MakeBox(1, 1), {3, 0}, true);
    Run(world, 60);
    REQUIRE(world.getContacts(*zone).size() == 1);
    REQUIRE(world.getContacts(*lift).size() == 1);
    REQUIRE(world.getContacts(*lift)[0].sensor);
    Run(world, 60);
    REQUIRE(world.getContacts().empty());
}

TEST_CASE("Restored states replay exactly", "[game][snapshot]") {
    World world;
    Gravitate(world);
    Add(world, Polygon::MakeBox(40, 1), {0, -0.5f}, true);
    auto platform = Add(world, Polygon::MakeBox(4, 0.2f), {8, 2}, true);
    platform->SetOneWay(true);
    std::vector<RigidBodyPtr> bodies;
    for (int i = 0; i < 24; ++i) {
        bodies.push_back(Add(world, Polygon::MakeBox(0.8f, 0.8f), {float(i % 4) * 0.9f, 0.5f + float(i / 4) * 0.9f}, false, {1, 0.2f, 0.5f, 0.4f}));
        if (i % 5 == 1) bodies.back()->SetCcdEnabled(true);
    }
    bodies.push_back(Add(world, Circle(0.3f), {8, 3}));
    auto anchor = Add(world, Circle(0.2f), {-6, 8}, true);
    std::shared_ptr<RigidBody> last = anchor;
    for (int i = 0; i < 6; ++i) {
        auto link = Add(world, Capsule(0.3f, 0.1f), {-5.6f + 0.8f * i, 8});
        world.addJoint(std::make_shared<RevoluteJoint>(last, link, Vector2{i ? 0.4f : 0.0f, 0}, Vector2{-0.4f, 0}));
        bodies.push_back(link);
        last = link;
    }
    auto spring = std::make_shared<DistanceJoint>(bodies[0], bodies[1], 0.9f);
    spring->setSpring(4, 0.3f);
    world.addJoint(spring);
    Run(world, 45);
    const WorldState saved = world.saveState();
    const auto play = [&] {
        std::vector<float> trace;
        bodies[3]->ApplyImpulse({3, 2}, {});
        for (int i = 0; i < 90; ++i) {
            world.step(Dt);
            for (auto& b : bodies) { trace.push_back(b->position.x); trace.push_back(b->position.y); trace.push_back(b->angularVelocity); }
        }
        return trace;
    };
    const auto first = play();
    auto stray = Add(world, Circle(1), {0, 10});
    world.removeBody(bodies[5]);
    world.restoreState(saved);
    REQUIRE(world.getBodies().size() == bodies.size() + 3);
    REQUIRE(play() == first);

    World other;
    REQUIRE_THROWS_AS(other.restoreState(saved), std::invalid_argument);
    REQUIRE_THROWS_AS(world.restoreState({}), std::invalid_argument);
}

TEST_CASE("Interpolated poses lie between the last two steps", "[game][body]") {
    World world;
    auto body = Add(world, Circle(1), {});
    body->SetVelocity({6, 0});
    body->SetOrientation(3.1f);
    body->SetAngularVelocity(6);
    world.step(Dt);
    REQUIRE(body->GetInterpolatedPosition(0.5).x == Approx(0.05));
    REQUIRE(body->GetInterpolatedOrientation(0) == Approx(3.1f));
    REQUIRE(std::abs(std::remainder(body->GetInterpolatedOrientation(0.5) - 3.15, 6.2831853)) < 1e-4);
    body->SetPosition({100, 0});
    REQUIRE(body->GetInterpolatedPosition(0.5).x == 100);
}

TEST_CASE("The engine calls back before each fixed step", "[game]") {
    Engine engine;
    int calls = 0;
    engine.setBeforeStep([&](float dt) { ++calls; REQUIRE(dt == engine.getSimulationConfig().fixedTimeStep); });
    const auto result = engine.advance(0.05);
    REQUIRE(calls == static_cast<int>(result.stepsPerformed));
    engine.stepFixed();
    REQUIRE(calls == static_cast<int>(result.stepsPerformed) + 1);
}
