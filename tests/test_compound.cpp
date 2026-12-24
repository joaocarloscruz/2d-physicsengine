#include "catch_amalgamated.hpp"
#include "physics/physics.h"
#include <cmath>
#include <set>

using namespace PhysicsEngine;
using Catch::Approx;

namespace {
const Material Dull{1.0f, 0.0f, 0.6f, 0.5f};
RigidBodyPtr Add(World& world, const Shape& shape, Vector2 at, bool fixed = false, Material m = Dull) {
    auto body = std::make_shared<RigidBody>(shape, m, at, fixed);
    world.addBody(body);
    return body;
}
void Gravitate(World& world, float g = 9.81f) { world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -g})); }
void Run(World& world, int steps) { for (int i = 0; i < steps; ++i) world.step(1.0f / 60); }
double TotalArea(const std::vector<std::vector<Vector2>>& pieces) {
    double sum = 0;
    for (const auto& p : pieces) sum += Polygon(p).GetArea();
    return sum;
}
}

TEST_CASE("A compound has the mass properties of its parts", "[compound]") {
    // Two halves of a 2x1 box, off centre, are that box.
    const Compound two({CompoundPart::Of(Polygon::MakeBox(1, 1), {4.5f, 3}), CompoundPart::Of(Polygon::MakeBox(1, 1), {5.5f, 3})});
    const Polygon whole = Polygon::MakeBox(2, 1);
    REQUIRE(two.GetArea() == Approx(2));
    REQUIRE(two.GetInertia(3) == Approx(whole.GetInertia(3)));
    REQUIRE(two.GetOffset().x == Approx(5));
    REQUIRE(two.GetOffset().y == Approx(3));

    // A dumbbell by the parallel-axis theorem.
    const float r = 0.5f, d = 2;
    const Compound bell({CompoundPart::Of(Circle(r), {-d, 0}), CompoundPart::Of(Circle(r), {d, 0})});
    REQUIRE(bell.GetInertia(4) == Approx(4 * (0.5 * r * r + d * d)));

    REQUIRE_THROWS_AS(Compound(std::vector<CompoundPart>{}), std::invalid_argument);
    REQUIRE_THROWS_AS(Compound({CompoundPart::Of(bell)}), std::invalid_argument);
}

TEST_CASE("Concave outlines split into convex pieces of the same area", "[compound]") {
    std::vector<Vector2> star, comb{{0, 0}, {7, 0}, {7, 3}, {6, 3}, {6, 1}, {5, 1}, {5, 3}, {4, 3}, {4, 1}, {3, 1}, {3, 3}, {2, 3}, {2, 1}, {1, 1}, {1, 3}, {0, 3}};
    double starArea = 0;
    for (int i = 0; i < 10; ++i) {
        const float a = i * 0.62831853f, r = i % 2 ? 0.4f : 1.0f;
        star.push_back({r * std::cos(a), r * std::sin(a)});
    }
    for (int i = 0; i < 10; ++i) starArea += 0.5 * star[i].cross(star[(i + 1) % 10]);
    for (const bool reversed : {false, true}) {
        if (reversed) { std::reverse(star.begin(), star.end()); std::reverse(comb.begin(), comb.end()); }
        const auto pieces = Compound::Decompose(star);
        REQUIRE(pieces.size() >= 4); // five inner corners, two at most per cut
        REQUIRE(pieces.size() <= 8);
        REQUIRE(TotalArea(pieces) == Approx(starArea).epsilon(1e-5));
        REQUIRE(TotalArea(Compound::Decompose(comb)) == Approx(7 + 4 * 2));
    }
    REQUIRE(Compound::Decompose({{0, 0}, {1, 0}, {1, 1}, {0, 1}}).size() == 1);
    REQUIRE_THROWS_AS(Compound::Decompose({{0, 0}, {1, 1}, {1, 0}, {0, 1}}), std::invalid_argument); // bow tie
    REQUIRE_THROWS_AS(Compound::Decompose({{0, 0}, {1, 0}}), std::invalid_argument);
}

TEST_CASE("Random simple outlines decompose exactly", "[compound]") {
    std::uint32_t seed = 7;
    const auto random = [&] { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 16777216.0f; };
    for (int round = 0; round < 300; ++round) {
        const int n = 4 + static_cast<int>(random() * 24);
        std::vector<Vector2> outline;
        double area = 0;
        for (int i = 0; i < n; ++i) {
            const float a = 6.2831853f * (i + 0.8f * random()) / n, r = 0.3f + 2 * random();
            outline.push_back({r * std::cos(a), r * std::sin(a)});
        }
        for (int i = 0; i < n; ++i) area += 0.5 * outline[i].cross(outline[(i + 1) % n]);
        INFO("round " << round << ", corners " << n);
        // A gap of over half a turn can make a star-shaped outline that does
        // not hold the origin; its signed area still matches.
        REQUIRE(TotalArea(Compound::Decompose(outline)) == Approx(std::abs(area)).epsilon(1e-4));
    }
}

TEST_CASE("A compound box behaves as the box", "[compound]") {
    const auto drop = [](const Shape& shape) {
        World world;
        SimulationConfig config = world.getSimulationConfig();
        config.enableSleeping = true;
        world.setSimulationConfig(config);
        Gravitate(world);
        Add(world, Polygon::MakeBox(20, 1), {0, -0.5f}, true);
        auto body = Add(world, shape, {0, 2});
        body->SetOrientation(0.3f);
        Run(world, 240);
        return body;
    };
    const auto single = drop(Polygon::MakeBox(2, 1));
    const auto split = drop(Compound({CompoundPart::Of(Polygon::MakeBox(1, 1), {-0.5f, 0}), CompoundPart::Of(Polygon::MakeBox(1, 1), {0.5f, 0})}));
    REQUIRE(split->GetPosition().y == Approx(0.5).margin(0.012));
    REQUIRE(std::abs(std::remainder(split->GetOrientation(), 3.14159265)) < 0.01);
    REQUIRE(split->GetPosition().x == Approx(single->GetPosition().x).margin(0.2));
    REQUIRE_FALSE(split->IsAwake());
}

TEST_CASE("Concave bodies hold things in their hollow", "[compound]") {
    World world;
    Gravitate(world);
    Add(world, Polygon::MakeBox(20, 1), {0, -0.5f}, true);
    const Compound cup = Compound::FromOutline({{-1, 0}, {1, 0}, {1, 2}, {0.8f, 2}, {0.8f, 0.2f}, {-0.8f, 0.2f}, {-0.8f, 2}, {-1, 2}});
    auto body = Add(world, cup, Vector2{0, 0} + cup.GetOffset());
    auto ball = Add(world, Circle(0.3f), {0.2f, 3});
    Run(world, 300);
    REQUIRE(ball->GetPosition().y == Approx(0.5).margin(0.02)); // 0.2 of floor + radius
    REQUIRE(std::abs(ball->GetPosition().x - body->GetPosition().x) < 0.55);
    REQUIRE(std::abs(body->GetOrientation()) < 0.02);
}

TEST_CASE("Events name the parts that touch", "[compound]") {
    struct Log : ICollisionListener {
        std::set<std::pair<int, int>> begun;
        int ends = 0;
        void onCollisionBegin(const CollisionEvent& e) override { begun.insert({e.partA, e.partB}); }
        void onCollisionEnd(const CollisionEvent&) override { ++ends; }
    } log;
    World world;
    world.addCollisionListener(&log);
    Gravitate(world);
    Add(world, Polygon::MakeBox(20, 1), {0, -0.5f}, true);
    // A table: only its two legs reach the floor.
    const Compound table({CompoundPart::Of(Polygon::MakeBox(3, 0.2f), {0, 1.1f}), CompoundPart::Of(Polygon::MakeBox(0.2f, 1), {-1.2f, 0.5f}),
                          CompoundPart::Of(Polygon::MakeBox(0.2f, 1), {1.2f, 0.5f})});
    auto body = Add(world, table, Vector2{0, 0.05f} + table.GetOffset());
    Run(world, 120);
    REQUIRE(log.begun == std::set<std::pair<int, int>>{{0, 1}, {0, 2}});
    REQUIRE(world.getContacts(*body).size() == 2);
    double impulse = 0;
    body->Wake();
    world.step(1.0f / 60);
    for (const auto& c : world.getContacts()) impulse += c.impulse;
    REQUIRE(impulse == Approx(body->GetMass() * 9.81 / 60).epsilon(0.02));
    world.removeBody(body);
    REQUIRE(log.ends == 2);
}

TEST_CASE("Bodies slide over terrain joints without catching", "[compound]") {
    std::vector<Vector2> flat;
    for (int i = 0; i <= 40; ++i) flat.push_back({float(i) - 10, 0});
    for (const bool ccd : {false, true}) {
        World world;
        Gravitate(world);
        Add(world, Compound::Terrain(flat), {}, true, {1, 0, 0, 0});
        auto box = Add(world, Polygon::MakeBox(1, 1), {-8, 0.5f}, false, {1, 0, 0, 0});
        auto ball = Add(world, Circle(0.4f), {-5, 0.4f}, false, {1, 0, 0, 0});
        box->SetVelocity({6, 0});
        ball->SetVelocity({7, 0});
        box->SetCcdEnabled(ccd);
        ball->SetCcdEnabled(ccd);
        Run(world, 180);
        REQUIRE(box->GetPosition().x == Approx(-8 + 18).margin(0.05));
        REQUIRE(ball->GetPosition().x == Approx(-5 + 21).margin(0.05));
        REQUIRE(box->GetPosition().y == Approx(0.5).margin(0.015));
        REQUIRE(std::abs(box->GetOrientation()) < 1e-3);
    }
}

TEST_CASE("CCD stops a bullet at a thin part of a compound", "[compound][ccd]") {
    World world;
    const Compound gate({CompoundPart::Of(Polygon::MakeBox(0.05f, 4), {5, 0}), CompoundPart::Of(Circle(0.5f), {5, 4}),
                         CompoundPart::Of(Capsule(1, 0.05f), {-5, 0}, 1.5707963f)}, false);
    Add(world, gate, {}, true);
    auto right = Add(world, Circle(0.05f), {0, 0.5f});
    auto left = Add(world, Polygon::MakeBox(0.1f, 0.1f), {0, 0.3f});
    for (auto& b : {right, left}) b->SetCcdEnabled(true);
    right->SetVelocity({900, 0});
    left->SetVelocity({-900, 0});
    Run(world, 3);
    REQUIRE(right->GetPosition().x == Approx(4.925).margin(0.02));
    REQUIRE(left->GetPosition().x == Approx(-4.9).margin(0.02));

    // And a fast compound at a thin wall.
    World other;
    Add(other, Polygon::MakeBox(0.05f, 10), {3, 0}, true);
    const Compound hammer({CompoundPart::Of(Polygon::MakeBox(1, 0.1f), {0, 0}), CompoundPart::Of(Circle(0.2f), {0.6f, 0})});
    auto thrown = Add(other, hammer, {0, 0});
    thrown->SetCcdEnabled(true);
    thrown->SetVelocity({600, 0});
    Run(other, 3);
    REQUIRE(thrown->GetAABB().max.x < 3.0f);
}

TEST_CASE("Queries see every part of a compound", "[compound][queries]") {
    World world;
    const Compound u({CompoundPart::Of(Polygon::MakeBox(3, 0.5f), {0, 0}), CompoundPart::Of(Polygon::MakeBox(0.5f, 2), {-1.25f, 1}),
                      CompoundPart::Of(Capsule(0.75f, 0.25f), {1.25f, 1}, 1.5707963f)}, false);
    auto body = Add(world, u, {10, 0}, true);
    REQUIRE(ContainsPoint(*body, {8.75f, 1.5f}));
    REQUIRE_FALSE(ContainsPoint(*body, {10, 1}));
    REQUIRE(QueryPoint(world, {11.25f, 1.5f}).size() == 1);
    REQUIRE(QueryCircle(world, {10, 1}, 0.9f).size() == 1);
    REQUIRE(QueryCircle(world, {10, 1.5f}, 0.9f).empty());
    const auto hit = RayCastNearest(world, {10, 1}, {20, 1});
    REQUIRE(hit);
    REQUIRE(hit->hit.point.x == Approx(11));
    REQUIRE(hit->hit.normal.x == Approx(-1));
    const auto sweep = SweepCircleNearest(world, {10, 5}, {10, -5}, 0.5f);
    REQUIRE(sweep);
    REQUIRE(sweep->hit.center.y == Approx(0.75));
}

TEST_CASE("Compound scenes conserve momentum and repeat exactly", "[compound]") {
    const auto run = [](std::vector<RigidBodyPtr>& bodies) {
        World world;
        SimulationConfig config = world.getSimulationConfig();
        config.enableSleeping = false;
        world.setSimulationConfig(config);
        const Compound ell({CompoundPart::Of(Polygon::MakeBox(1, 0.3f), {0, 0}), CompoundPart::Of(Polygon::MakeBox(0.3f, 1), {-0.35f, 0.65f})});
        for (int i = 0; i < 20; ++i) {
            auto b = Add(world, ell, {float(i % 5) * 1.3f, float(i / 5) * 1.3f});
            b->SetOrientation(i * 0.7f);
            b->SetVelocity({float((i * 7) % 5) - 2, float((i * 3) % 5) - 2});
            b->SetAngularVelocity(float(i % 3) - 1);
            bodies.push_back(b);
        }
        double px = 0, py = 0;
        for (auto& b : bodies) { px += double(b->mass) * b->velocity.x; py += double(b->mass) * b->velocity.y; }
        Run(world, 200);
        for (auto& b : bodies) { px -= double(b->mass) * b->velocity.x; py -= double(b->mass) * b->velocity.y; }
        REQUIRE(std::hypot(px, py) < 1e-3);
    };
    std::vector<RigidBodyPtr> first, second;
    run(first);
    run(second);
    for (std::size_t i = 0; i < first.size(); ++i) {
        REQUIRE(first[i]->position.x == second[i]->position.x);
        REQUIRE(first[i]->orientation == second[i]->orientation);
    }
}

TEST_CASE("The neighbours of a box in long terrain are those a scan finds", "[compound]") {
    std::vector<Vector2> line;
    for (int i = 0; i <= 200; ++i) line.push_back({i * 0.5f, 2.0f * std::sin(0.4f * i)});
    // A loop as well: its parts overlap in x.
    std::vector<Vector2> loop;
    for (int i = 0; i < 60; ++i) loop.push_back({10 * std::cos(0.1047f * i), -10 * std::sin(0.1047f * i)});
    for (const Compound& shape : {Compound::Terrain(line, 1.5f), Compound::Terrain(loop, 1.0f, true)}) {
        RigidBody body(shape, Material{}, {3, -2}, true);
        for (int turn = 0; turn < 2; ++turn) { // the index follows the pose
            body.SetOrientation(0.7f * turn);
            const auto& bounds = Detail::PartBounds(body);
            std::vector<std::size_t> found, expected;
            for (int k = 0; k < 400; ++k) {
                const Vector2 low{-20 + 0.37f * (k % 330), -20 + 1.13f * (k % 37)};
                const AABB box{low, low + Vector2{0.1f + 0.05f * (k % 50), 0.1f + 0.3f * (k % 11)}};
                expected.clear();
                for (std::size_t i = 0; i < bounds.size(); ++i) if (box.IsOverlapping(bounds[i])) expected.push_back(i);
                Detail::PartsNear(body, box, found);
                REQUIRE(found == expected);
            }
        }
    }
}
