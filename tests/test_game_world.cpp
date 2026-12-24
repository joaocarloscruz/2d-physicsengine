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
void Run(World& world, int steps) { for (int i = 0; i < steps; ++i) world.step(Dt); }
}

TEST_CASE("Buoyancy measures the submerged area", "[game][forces]") {
    const Buoyancy water({-10, -10}, {10, 0}, 1);
    RigidBody box(Polygon::MakeBox(2, 1), {}, {0, 0.25f});
    auto in = water.measure(box);
    REQUIRE(in.area == Approx(0.5));
    REQUIRE(in.center.y == Approx(-0.125));
    RigidBody ball(Circle(1), {}, {3, 0});
    in = water.measure(ball);
    REQUIRE(in.area == Approx(3.14159265 / 2).epsilon(1e-4));
    REQUIRE(in.center.y == Approx(-4 / (3 * 3.14159265)).epsilon(2e-3));
    RigidBody log(Capsule(1, 0.5f), {}, {0, -5});
    log.SetOrientation(0.4f);
    in = water.measure(log);
    REQUIRE(in.area == Approx(log.shape->GetArea()).epsilon(1e-5));
    REQUIRE(in.center.x == Approx(0).margin(1e-5));
    RigidBody half(Polygon::MakeBox(1, 1), {}, {10, -5});
    REQUIRE(water.measure(half).area == Approx(0.5));
    RigidBody dry(Circle(1), {}, {0, 5});
    REQUIRE(water.measure(dry).area == 0);
}

TEST_CASE("Bodies float at the depth of Archimedes", "[game][forces]") {
    World world;
    world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f}));
    world.addUniversalForce(std::make_unique<Buoyancy>(Vector2{-50, -20}, Vector2{50, 0}, 1.0f));
    auto raft = Add(world, Polygon::MakeBox(4, 1), {0, 1}, false, 0.25f);
    auto stone = Add(world, Circle(0.5f), {20, 0}, false, 3);
    const Compound hull({CompoundPart::Of(Polygon::MakeBox(3, 0.5f)), CompoundPart::Of(Polygon::MakeBox(0.5f, 0.5f), {0, 0.5f})});
    auto boat = Add(world, hull, {-20, 1}, false, 0.5f);
    boat->SetOrientation(0.4f);
    Run(world, 900);
    REQUIRE(raft->GetPosition().y == Approx(0.25).margin(0.01)); // a quarter under
    REQUIRE(std::abs(raft->GetOrientation()) < 0.01);
    REQUIRE(stone->GetPosition().y < -10);
    REQUIRE(std::abs(boat->GetOrientation()) < 0.02); // rights itself
}

TEST_CASE("A flowing river carries what floats in it", "[game][forces]") {
    World world;
    world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f}));
    auto water = std::make_unique<Buoyancy>(Vector2{-500, -20}, Vector2{500, 0}, 1.0f);
    water->setFlow({2, 0});
    world.addUniversalForce(std::move(water));
    auto log = Add(world, Capsule(1, 0.3f), {0, 0}, false, 0.6f);
    Run(world, 600);
    REQUIRE(log->GetVelocity().x == Approx(2).epsilon(0.01));
}

TEST_CASE("Point gravity keeps a circular orbit", "[game][forces]") {
    World world;
    auto planet = std::make_unique<PointGravity>(Vector2{}, 2.0f, 10.0f);
    REQUIRE(planet->getOrbitSpeed(5) == Approx(std::sqrt(10 * 4.0 / 5)));
    auto moon = Add(world, Circle(0.2f), {5, 0});
    moon->SetVelocity({0, static_cast<float>(planet->getOrbitSpeed(5))});
    world.addUniversalForce(std::move(planet));
    double low = 9, high = 0;
    for (int i = 0; i < 1200; ++i) {
        world.step(Dt);
        const double r = std::hypot(moon->position.x, moon->position.y);
        low = std::min(low, r);
        high = std::max(high, r);
    }
    REQUIRE(low > 4.99);
    REQUIRE(high < 5.01);
    // Linear inside: half the surface pull at half the radius.
    PointGravity g({}, 2, 10);
    RigidBody inside(Circle(0.1f), Material{}, {1, 0});
    g.applyForce(&inside);
    REQUIRE(inside.GetForce().x == Approx(-5 * inside.GetMass()));
}

TEST_CASE("Wind pushes by width and relative speed", "[game][forces]") {
    Wind wind({10, 0}, 1.2f, 1.0f, {-5, -5}, {5, 5});
    RigidBody tall(Polygon::MakeBox(1, 3), Material{}, {});
    wind.applyForce(&tall);
    REQUIRE(tall.GetForce().x == Approx(0.5 * 1.2 * 3 * 100));
    RigidBody outside(Circle(1), Material{}, {6, 0});
    wind.applyForce(&outside);
    REQUIRE(outside.GetForce().x == 0);
    RigidBody drifting(Circle(1), Material{}, {});
    drifting.SetVelocity({10, 0});
    wind.applyForce(&drifting);
    REQUIRE(drifting.GetForce().x == 0);
}

TEST_CASE("Explosions push outward, weaken with distance and stop at walls", "[game][explosion]") {
    World world;
    auto near = Add(world, Polygon::MakeBox(1, 1), {2, 0}), far = Add(world, Polygon::MakeBox(1, 1), {0, 4});
    auto hidden = Add(world, Polygon::MakeBox(1, 1), {-4, 0}), out = Add(world, Polygon::MakeBox(1, 1), {20, 0});
    Add(world, Polygon::MakeBox(0.2f, 6), {-2, 0}, true);
    Explosion blast;
    blast.radius = 5;
    blast.impulse = 10;
    auto hits = Explode(world, blast);
    REQUIRE(hits.size() == 2);
    REQUIRE(hits[0].body == near);
    REQUIRE(hits[0].distance == Approx(1.5));
    REQUIRE(near->GetVelocity().x == Approx(10 * 0.7));
    REQUIRE(far->GetVelocity().y == Approx(10 * 0.3));
    REQUIRE(hidden->GetVelocity().x == 0);
    REQUIRE(out->GetVelocity().x == 0);
    blast.blockedByStatics = false;
    REQUIRE(Explode(world, blast).size() == 3);
    REQUIRE(hidden->GetVelocity().x < 0);
    blast.radius = 0;
    REQUIRE_THROWS_AS(Explode(world, blast), std::invalid_argument);
}

TEST_CASE("Shape casts find first contact", "[game][queries]") {
    World world;
    auto wall = Add(world, Polygon::MakeBox(1, 10), {5, 0}, true);
    auto ball = Add(world, Circle(1), {0, 6}, true);
    auto hit = ShapeCastNearest(world, Polygon::MakeBox(2, 1), {0, 0}, 0, {10, 0});
    REQUIRE(hit);
    REQUIRE(hit->body == wall);
    REQUIRE(hit->hit.position.x == Approx(3.5).margin(1e-3));
    REQUIRE(hit->hit.normal.x == Approx(-1));
    hit = ShapeCastNearest(world, Capsule(0.5f, 0.25f), {0, 0}, 1.5707963f, {0, 10});
    REQUIRE(hit);
    REQUIRE(hit->body == ball);
    REQUIRE(hit->hit.position.y == Approx(6 - 1 - 0.75).margin(1e-3));
    REQUIRE_FALSE(ShapeCastNearest(world, Circle(0.5f), {0, 0}, 0, {4, 0}));
    // A turned box is wider.
    hit = ShapeCastNearest(world, Polygon::MakeBox(2, 2), {0, 0}, 0.78539816f, {10, 0});
    REQUIRE(hit->hit.position.x == Approx(4.5 - std::sqrt(2)).margin(1e-3));
    // Starting in touch and leaving, and starting inside.
    REQUIRE(ShapeCast(*wall, Circle(1), {5, 0}, 0, {1, 0})->fraction == 0);
    REQUIRE_FALSE(ShapeCast(*wall, Circle(1), {3.4999f, 0}, 0, {-1, 0}));
    // Compound against compound.
    const Compound fork({CompoundPart::Of(Polygon::MakeBox(0.2f, 1), {0, 0}), CompoundPart::Of(Polygon::MakeBox(1, 0.2f), {0.6f, 0.4f})}, false);
    REQUIRE(ShapeCast(*wall, fork, {0, 0}, 0, {10, 0})->position.x == Approx(4.5 - 1.1).margin(1e-3));
}

TEST_CASE("Shape casts agree with circle sweeps", "[game][queries]") {
    std::uint32_t seed = 99;
    const auto random = [&](float low, float high) { seed = seed * 1664525u + 1013904223u; return low + (high - low) * ((seed >> 8) / 16777216.0f); };
    int hits = 0;
    for (int i = 0; i < 400; ++i) {
        RigidBody target(i % 3 == 0 ? static_cast<const Shape&>(Circle(0.8f)) : i % 3 == 1 ? static_cast<const Shape&>(Polygon::MakeBox(2, 0.6f))
                                                                          : static_cast<const Shape&>(Capsule(0.7f, 0.3f)), Material{}, {}, true);
        target.SetOrientation(random(-3, 3));
        const Vector2 from{random(-5, 5), random(-5, 5)}, path{random(-9, 9), random(-9, 9)};
        const float radius = random(0.1f, 1);
        const auto exact = SweepCircle(target, from, from + path, radius);
        const auto cast = ShapeCast(target, Circle(radius), from, 0, path);
        if (exact && exact->fraction == 0) { REQUIRE(cast); REQUIRE(cast->fraction < 1e-3); continue; }
        if (static_cast<bool>(exact) != static_cast<bool>(cast)) {
            // Only a graze may differ.
            const auto wider = SweepCircle(target, from, from + path, radius * 1.001f);
            REQUIRE(static_cast<bool>(wider));
            continue;
        }
        if (!exact) continue;
        ++hits;
        const double length = std::hypot(path.x, path.y);
        // The tolerance is normal to the surface; a grazing path stretches it.
        const double facing = std::max(0.02, std::abs(exact->normal.x * path.x + exact->normal.y * path.y) / length);
        REQUIRE(std::abs(cast->fraction - exact->fraction) * length * facing < 1e-3);
    }
    REQUIRE(hits > 40);
}

TEST_CASE("Area queries and filters", "[game][queries]") {
    World world;
    auto a = Add(world, Circle(0.5f), {0, 0}), b = Add(world, Polygon::MakeBox(1, 1), {3, 0}), sensor = Add(world, Circle(1), {3, 0}, true);
    sensor->SetSensor(true);
    REQUIRE(QueryAABB(world, {-1, -1}, {1, 1}).size() == 1);
    REQUIRE(QueryAABB(world, {-1, -1}, {5, 1}).size() == 3);
    REQUIRE(QueryShape(world, Polygon::MakeBox(4, 0.2f), {1, 0}).size() == 3);
    QueryFilter filter;
    filter.includeSensors = false;
    REQUIRE(QueryAABB(world, {-1, -1}, {5, 1}, filter).size() == 2);
    filter.ignore = a.get();
    REQUIRE(QueryAABB(world, {-1, -1}, {5, 1}, filter) == std::vector<RigidBodyPtr>{b});
    filter.accept = [&](const RigidBody& body) { return &body != b.get(); };
    REQUIRE_FALSE(RayCastNearest(world, {-3, 0}, {9, 0}, filter));
    REQUIRE(ClosestPoint(*b, {10, 0.2f}).x == Approx(3.5));
    REQUIRE(ClosestPoint(*b, {10, 0.2f}).y == Approx(0.2));
    REQUIRE(ClosestPoint(*b, {3.1f, 0.2f}).x == Approx(3.1f));
    REQUIRE(Overlaps(Circle(1), {}, 0, Circle(1), {1.9f, 0}, 0));
    REQUIRE_FALSE(Overlaps(Circle(1), {}, 0, Circle(1), {2.1f, 0}, 0));
}

TEST_CASE("Debug drawing reports the world", "[game][debug]") {
    struct Counter : DebugDraw {
        int polygons = 0, circles = 0, segments = 0;
        void drawPolygon(const std::vector<Vector2>&, DebugColor) override { ++polygons; }
        void drawCircle(const Vector2&, float, const Vector2&, DebugColor) override { ++circles; }
        void drawSegment(const Vector2&, const Vector2&, DebugColor) override { ++segments; }
    } draw;
    World world;
    world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -10}));
    Add(world, Polygon::MakeBox(10, 1), {0, -0.5f}, true);
    auto ball = Add(world, Circle(0.5f), {0, 0.5f});
    auto pill = Add(world, Capsule(0.5f, 0.2f), {3, 3});
    auto pair = Add(world, Compound({CompoundPart::Of(Circle(0.2f)), CompoundPart::Of(Polygon::MakeBox(1, 0.1f))}), {-3, 3});
    world.addJoint(std::make_shared<DistanceJoint>(pill, pair, 6.0f));
    world.step(Dt);
    DrawWorld(world, draw);
    REQUIRE(draw.polygons == 2);
    REQUIRE(draw.circles == 4);
    REQUIRE(draw.segments == 2 + 3 + 1);
}

TEST_CASE("Compound bodies export their parts", "[game][export]") {
    World world;
    Add(world, Compound({CompoundPart::Of(Circle(0.25f), {1, 0}), CompoundPart::Of(Polygon::MakeBox(1, 1))}, false), {}, true);
    const std::string json = ExportWorldJson(world);
    REQUIRE(json.find("\"type\":\"compound\",\"parts\":[{\"position\":[1,0],\"angle\":0,\"shape\":{\"type\":\"circle\",\"radius\":0.25}}") != std::string::npos);
}
