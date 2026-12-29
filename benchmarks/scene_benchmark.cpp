// Time per step of the kinds of scene a game has, with a hash of every body's
// motion: two builds whose hashes agree simulate the same thing bit for bit, so
// a faster one is only faster.
//   scene_benchmark [repeats, 5] [scene name]
#include "engine.h"
#include "physics/physics.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

using namespace PhysicsEngine;

namespace {
const Material Wood{1.0f, 0.1f, 0.6f, 0.5f};

struct Scene {
    Engine engine;
    std::vector<CharacterController> characters;
    std::function<void(int)> beforeStep;

    Scene() { engine.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f})); }
    RigidBodyPtr add(const Shape& shape, Vector2 at, bool isStatic = false) {
        auto body = std::make_shared<RigidBody>(shape, Wood, at, isStatic);
        engine.addBody(body);
        return body;
    }
    void bin(float width) {
        add(Polygon::MakeBox(width + 2, 1), {0, -0.5f}, true);
        add(Polygon::MakeBox(1, 60), {-width / 2 - 0.5f, 30}, true);
        add(Polygon::MakeBox(1, 60), {width / 2 + 0.5f, 30}, true);
    }
};

void Pile(Scene& s) { // boxes, circles and capsules in a bin
    s.bin(24);
    for (int i = 0; i < 1000; ++i) {
        const Vector2 at{(i % 40 - 19.5f) * 0.58f + (i / 40 % 2) * 0.1f, 0.5f + (i / 40) * 0.6f};
        if (i % 3 == 0) s.add(Circle(0.25f), at);
        else if (i % 3 == 1) s.add(Polygon::MakeBox(0.5f, 0.5f), at);
        else s.add(Capsule(0.12f, 0.15f), at);
    }
}
void Pyramid(Scene& s) {
    s.add(Polygon::MakeBox(60, 1), {0, -0.5f}, true);
    for (int row = 0; row < 30; ++row)
        for (int i = 0; i < 30 - row; ++i)
            s.add(Polygon::MakeBox(0.5f, 0.5f), {(i - (30 - row) * 0.5f) * 0.52f, 0.25f + row * 0.5f});
}
void Flying(Scene& s) { // nothing touches
    for (int i = 0; i < 2000; ++i)
        s.add(Circle(0.2f), {(i % 100 - 50) * 1.0f, 500 + (i / 100) * 2.0f})->SetVelocity({(i % 7) * 0.01f, 0});
}
void Asleep(Scene& s) { // a settled level with one thing moving in it
    auto config = s.engine.getSimulationConfig();
    config.enableSleeping = true;
    s.engine.setSimulationConfig(config);
    s.add(Polygon::MakeBox(700, 1), {0, -0.5f}, true);
    for (int i = 0; i < 1000; ++i) s.add(Polygon::MakeBox(0.6f, 0.6f), {(i / 2 - 250) * 1.3f, 0.3f + (i % 2) * 0.6f});
    s.add(Circle(0.3f), {0, 30});
}
void Chains(Scene& s) { // 40 hanging chains of 12 links
    for (int c = 0; c < 40; ++c) {
        RigidBodyPtr last = s.add(Circle(0.1f), {c * 2.0f, 20}, true);
        for (int i = 0; i < 12; ++i) {
            auto link = s.add(Capsule(0.2f, 0.06f), {c * 2.0f + 0.25f + i * 0.5f, 20});
            link->SetCollisionMaskBits(0);
            s.engine.addJoint(std::make_shared<RevoluteJoint>(last, link, i ? Vector2{0.25f, 0} : Vector2{}, Vector2{-0.25f, 0}));
            last = link;
        }
    }
}
void Level(Scene& s) { // terrain, platforms, crates, 20 characters that each look around
    auto config = s.engine.getSimulationConfig();
    config.enableSleeping = true;
    s.engine.setSimulationConfig(config);
    std::vector<Vector2> ground;
    for (int i = 0; i <= 300; ++i) ground.push_back({i * 2.0f, std::floor(8 * std::fabs(std::fmod(i * 0.13f, 2.0f) - 1)) * 0.25f});
    s.add(Compound::Terrain(ground, 2), {}, true);
    for (int i = 0; i < 100; ++i) s.add(Polygon::MakeBox(3, 0.4f), {5 + i * 5.8f, 5.0f + i % 3}, true);
    for (int i = 0; i < 300; ++i) s.add(Polygon::MakeBox(0.8f, 0.8f), {3 + i * 1.96f, 9.0f});
    for (int i = 0; i < 20; ++i) s.characters.emplace_back(s.engine.getWorld(), Vector2{10 + i * 28.5f, 12});
    s.beforeStep = [&s](int k) {
        for (std::size_t i = 0; i < s.characters.size(); ++i) {
            auto& c = s.characters[i];
            c.move(k / 60 % 2 ? 1.0f : -1.0f);
            if (k % 50 == 0) c.jump();
            c.update(1 / 60.0f);
            QueryFilter filter;
            filter.ignore = c.getBody().get();
            RayCastNearest(s.engine, c.getPosition(), s.characters[0].getPosition(), filter);
        }
    };
}
void Bullets(Scene& s) { // fast bodies with CCD through a field of posts
    s.bin(40);
    for (int i = 0; i < 200; ++i) s.add(Polygon::MakeBox(0.2f, 0.8f), {(i % 20 - 9.5f) * 1.9f, 2.0f + (i / 20) * 2}, true);
    for (int i = 0; i < 200; ++i) {
        auto bullet = s.add(Circle(0.08f), {(i % 20 - 9.5f) * 1.9f + 0.7f, 3.0f + (i / 20) * 2});
        bullet->SetCcdEnabled(true);
        bullet->SetVelocity({60.0f * (i % 2 ? 1 : -1), 10.0f * (i % 5 - 2)});
        bullet->SetGravityScale(0);
        bullet->material.restitution = 1;
    }
}

struct Case { const char* name; void (*build)(Scene&); int settle, steps; };
const Case Cases[] = {
    {"pile", Pile, 90, 90}, {"pyramid", Pyramid, 30, 90}, {"flying", Flying, 10, 90}, {"asleep", Asleep, 120, 90},
    {"chains", Chains, 30, 90}, {"level", Level, 60, 120}, {"bullets", Bullets, 10, 60},
};
}

int main(int argc, char** argv) {
    const int repeats = argc > 1 ? std::max(1, std::atoi(argv[1])) : 5;
    for (const Case& c : Cases) {
        if (argc > 2 && std::string(argv[2]) != c.name) continue;
        double best = 1e300;
        std::uint64_t hash = 0;
        for (int r = 0; r < repeats; ++r) {
            Scene scene;
            c.build(scene);
            hash = 1469598103934665603ull;
            double total = 0;
            for (int k = 0; k < c.settle + c.steps; ++k) {
                const auto begin = std::chrono::steady_clock::now();
                if (scene.beforeStep) scene.beforeStep(k);
                scene.engine.step(1 / 60.0f);
                const std::chrono::duration<double, std::milli> time = std::chrono::steady_clock::now() - begin;
                if (k >= c.settle) total += time.count();
                for (const auto& body : scene.engine.getBodies()) {
                    const float state[] = {body->GetPosition().x, body->GetPosition().y, body->GetOrientation(),
                        body->GetVelocity().x, body->GetVelocity().y, body->GetAngularVelocity()};
                    for (const float value : state) {
                        std::uint32_t bits;
                        std::memcpy(&bits, &value, sizeof bits);
                        hash = (hash ^ bits) * 1099511628211ull;
                    }
                }
            }
            best = std::min(best, total / c.steps);
        }
        std::printf("%-8s %8.3f ms/step  %016llx\n", c.name, best, static_cast<unsigned long long>(hash));
    }
}
