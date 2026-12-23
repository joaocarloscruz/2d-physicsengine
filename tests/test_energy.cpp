// Rigid-body motion against closed-form answers: swings, springs, impacts.
#include "catch_amalgamated.hpp"
#include "physics/physics.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

using namespace PhysicsEngine;

namespace {
constexpr double Pi = 3.14159265358979323846;
constexpr double g = 9.81;
constexpr double dt = 1.0 / 60.0;

RigidBodyPtr Ball(World& world, float radius, Vector2 at, bool isStatic = false) {
    auto body = std::make_shared<RigidBody>(Circle(radius), Material{1, 0, 0.4f, 0.4f}, at, isStatic);
    world.addBody(body);
    return body;
}
void AddGravity(World& world) { world.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -float(g)})); }
double Energy(const std::vector<RigidBodyPtr>& bodies, double floor) {
    double energy = 0;
    for (const auto& body : bodies) {
        const double x = body->velocity.x, y = body->velocity.y, w = body->angularVelocity;
        energy += 0.5 * body->GetMass() * (x * x + y * y) + 0.5 * body->GetInertia() * w * w
            + body->GetMass() * g * (body->position.y - floor);
    }
    return energy;
}
// Exact period of a point pendulum: 2 pi sqrt(L/g) / agm(1, cos(amplitude/2)).
double Period(double length, double amplitude) {
    double a = 1, b = std::cos(amplitude / 2);
    for (int i = 0; i < 40; ++i) {
        const double mean = (a + b) / 2;
        b = std::sqrt(a * b);
        a = mean;
    }
    return 2 * Pi * std::sqrt(length / g) / a;
}
}

TEST_CASE("A pendulum of any amplitude has the elliptic-integral period", "[energy][oracle][joint]") {
    const float length = 2.6f;
    for (const double degrees : {20.0, 80.0, 140.0, 170.0}) {
        World world;
        AddGravity(world);
        const double amplitude = degrees * Pi / 180;
        auto pivot = Ball(world, 0.1f, {0, 0}, true);
        auto bob = Ball(world, 0.4f, {float(length * std::sin(amplitude)), float(-length * std::cos(amplitude))});
        world.addJoint(std::make_shared<DistanceJoint>(pivot, bob, length));
        double before = bob->position.x, first = -1, last = 0;
        int halves = 0;
        for (int i = 1; i <= 3600; ++i) {
            world.step(float(dt));
            const double x = bob->position.x;
            if (x * before < 0) {
                const double when = (i - std::abs(x) / (std::abs(x) + std::abs(before))) * dt;
                if (first < 0) first = when;
                else { last = when; ++halves; }
            }
            before = x;
        }
        REQUIRE(halves > 10);
        const double exact = Period(length, amplitude);
        INFO(degrees << " degrees: " << 2 * (last - first) / halves << " s, exact " << exact);
        CHECK(2 * (last - first) / halves == Catch::Approx(exact).epsilon(0.004));
    }
}

TEST_CASE("Swinging bodies keep their energy for minutes", "[energy][joint]") {
    // One and two links, distance and revolute; the double pendulum is chaotic.
    for (int kind = 0; kind < 4; ++kind)
    for (const double degrees : {20.0, 80.0, 140.0, 170.0}) {
        World world;
        AddGravity(world);
        const float length = 2.6f, angle = float(degrees * Pi / 180);
        auto pivot = Ball(world, 0.1f, {0, 0}, true);
        auto bob = Ball(world, 0.4f, {length * std::sin(angle), -length * std::cos(angle)});
        std::vector<RigidBodyPtr> bodies{bob};
        if (kind % 2 == 0) world.addJoint(std::make_shared<DistanceJoint>(pivot, bob, length));
        else {
            bob->SetOrientation(angle);
            world.addJoint(std::make_shared<RevoluteJoint>(pivot, bob, Vector2{}, Vector2{0, length}));
        }
        if (kind >= 2) {
            auto second = Ball(world, 0.3f, {bob->position.x + 1.5f, bob->position.y});
            bodies.push_back(second);
            world.addJoint(std::make_shared<DistanceJoint>(bob, second, 1.5f));
        }
        const double start = Energy(bodies, -5);
        double low = start, high = start;
        for (int i = 0; i < 2 * 3600; ++i) {
            world.step(float(dt));
            const double now = Energy(bodies, -5);
            low = std::min(low, now);
            high = std::max(high, now);
        }
        INFO("kind " << kind << ", " << degrees << " degrees: energy from " << low / start << " to " << high / start);
        CHECK(low > 0.98 * start);
        CHECK(high < 1.001 * start);
    }
}

TEST_CASE("A spring has the frequency, damping and sag asked for", "[energy][oracle][distance-spring]") {
    for (const double zeta : {0.0, 0.1, 0.5}) {
        World world;
        AddGravity(world);
        const double omega = 2 * Pi * 0.5, pull = 1.5, sag = g / (omega * omega);
        auto pivot = Ball(world, 0.1f, {0, 0}, true);
        const double middle = -2.4 - sag;
        auto bob = Ball(world, 0.4f, {0, float(middle - pull)});
        auto joint = std::make_shared<DistanceJoint>(pivot, bob, 2.4f);
        joint->setSpring(0.5f, float(zeta));
        world.addJoint(joint);
        const double damped = omega * std::sqrt(1 - zeta * zeta);
        double worst = 0;
        for (int i = 1; i <= 600; ++i) {
            world.step(float(dt));
            const double t = i * dt;
            const double exact = middle - pull * std::exp(-zeta * omega * t)
                * (std::cos(damped * t) + zeta * omega / damped * std::sin(damped * t));
            worst = std::max(worst, std::abs(bob->position.y - exact));
        }
        INFO("zeta " << zeta << ": furthest off " << worst << " m");
        CHECK(worst < 0.015);
    }
}

TEST_CASE("Flat faces bounce with the restitution asked for", "[energy][oracle][restitution]") {
    // Two boxes meeting face on share two contact points.
    for (const float e : {0.0f, 0.5f, 1.0f})
    for (const bool speculative : {true, false}) {
        SimulationConfig config;
        config.enableSpeculativeContacts = speculative;
        World world(config);
        const Material slick{1, e, 0, 0};
        auto heavy = std::make_shared<RigidBody>(Polygon::MakeBox(1.8f, 0.9f), slick, Vector2{0, 0});
        auto light = std::make_shared<RigidBody>(Polygon::MakeBox(0.9f, 0.9f), slick, Vector2{4, 0});
        heavy->SetVelocity({4, 0});
        world.addBody(heavy);
        world.addBody(light);
        for (int i = 0; i < 90; ++i) world.step(float(dt));
        const double mean = 4.0 * 2 / 3;
        INFO("e " << e << ", speculative " << speculative);
        CHECK(heavy->velocity.x == Catch::Approx(mean - e * 4.0 / 3).margin(0.002));
        CHECK(light->velocity.x == Catch::Approx(mean + e * 8.0 / 3).margin(0.002));
        CHECK(std::abs(light->angularVelocity) < 1e-3f);
    }
}

TEST_CASE("Rolling and sliding down a slope follow Coulomb's law", "[energy][oracle][friction]") {
    const double angle = 10 * Pi / 180;
    struct Lane { float mu; bool ball; double acceleration; };
    for (const Lane& lane : {Lane{0, false, g * std::sin(angle)},
                             Lane{0.1f, false, g * (std::sin(angle) - 0.1 * std::cos(angle))},
                             Lane{0.3f, false, 0}, Lane{0.6f, true, g * std::sin(angle) / 1.5}}) {
        World world;
        AddGravity(world);
        const Material grip{1, 0, lane.mu, lane.mu};
        auto slope = std::make_shared<RigidBody>(Polygon::MakeBox(60, 1), grip, Vector2{0, 0}, true);
        slope->SetOrientation(-float(angle));
        world.addBody(slope);
        const Vector2 start{float(0.85 * std::sin(angle)), float(0.85 * std::cos(angle))};
        auto body = lane.ball ? std::make_shared<RigidBody>(Circle(0.35f), grip, start)
                              : std::make_shared<RigidBody>(Polygon::MakeBox(1.1f, 0.7f), grip, start);
        if (!lane.ball) body->SetOrientation(-float(angle));
        world.addBody(body);
        for (int i = 0; i < 180; ++i) world.step(float(dt));
        const double moved = std::hypot(double(body->position.x) - start.x, double(body->position.y) - start.y);
        INFO("mu " << lane.mu << ", ball " << lane.ball);
        CHECK(2 * moved / 9.0 == Catch::Approx(lane.acceleration).margin(0.003));
    }
}

TEST_CASE("A hanging chain settles on the catenary", "[energy][oracle][joint]") {
    // 24 links of 0.7 m between pivots 12 m apart, hung as a V, in light drag.
    SimulationConfig config;
    config.solverIterations = 60;
    World world(config);
    AddGravity(world);
    const int links = 24;
    const double link = 0.7, half = 6, side = links * link / 2, depth = std::sqrt(side * side - half * half);
    double low = 1e-6, high = 10; // sinh(z)/z = length/span
    for (int i = 0; i < 100; ++i) {
        const double z = (low + high) / 2;
        (std::sinh(z) / z < side / half ? low : high) = z;
    }
    const double a = half / low;
    std::vector<RigidBodyPtr> chain;
    std::vector<JointPtr> joints;
    RigidBodyPtr previous = Ball(world, 0.1f, {-float(half), 0}, true);
    Vector2 tip{};
    for (int i = 0; i < links; ++i) {
        const double along = (i + 0.5) * link;
        const bool down = along < side;
        const double d = (down ? along : 2 * side - along) / side, sign = down ? -1 : 1;
        auto body = std::make_shared<RigidBody>(Capsule(0.3f, 0.1f), Material{4, 0, 0.4f, 0.4f},
                                                Vector2{float(sign * half * (1 - d)), -float(depth * d)});
        body->SetOrientation(float(sign * std::atan2(depth, half)));
        body->SetCollisionMaskBits(0);
        world.addBody(body);
        joints.push_back(std::make_shared<RevoluteJoint>(previous, body, tip, Vector2{-float(link / 2), 0}));
        world.addJoint(joints.back());
        chain.push_back(body);
        previous = body;
        tip = {float(link / 2), 0};
    }
    joints.push_back(std::make_shared<RevoluteJoint>(previous, Ball(world, 0.1f, {float(half), 0}, true), tip, Vector2{}));
    world.addJoint(joints.back());
    for (int i = 0; i < 1800; ++i) {
        for (const auto& body : chain) body->ApplyForce(body->velocity * (-1.2f * body->GetMass()));
        world.step(float(dt));
    }
    double worst = 0;
    for (const auto& joint : joints) {
        const Vector2 p = joint->getAnchorA();
        worst = std::max(worst, std::abs(p.y - a * (std::cosh(p.x / a) - std::cosh(half / a))));
    }
    INFO("furthest off the curve " << worst << " m");
    CHECK(worst < 0.02);
}
