#include "engine.h"
#include "physics/physics.h"
#include <cmath>
#include <cstdio>
#include <memory>
#include <set>
#include <vector>

// The parts of a small platform game, without a window: ground from a line of
// points, a character, a moving platform, coins, a hazard, a checkpoint and a
// loop that runs at any frame rate. docs/making-a-game.md goes through it.
// The buttons come from a script here, so it can check that the level works:
// it exits nonzero unless the player reaches the end with every coin.
using namespace PhysicsEngine;

namespace {
enum Tag : std::uintptr_t { CoinTag = 1, SpikesTag, GoalTag };

struct Buttons { float direction = 0; bool jump = false; };

class Game : public ICollisionListener {
public:
    Game() {
        const Material earth{1.0f, 0.0f, 0.8f, 0.6f};
        engine.addUniversalForce(std::make_unique<Gravity>(Vector2{0, -9.81f}));
        engine.addBody(std::make_shared<RigidBody>(
            Compound::Terrain({{-5, 8}, {-5, 0}, {4, 0}, {8, 1}, {12, 0}, {16, 0}}, 3), earth, Vector2{}, true));
        engine.addBody(std::make_shared<RigidBody>(
            Compound::Terrain({{26, 0}, {40, 0}, {40, 8}}, 3), earth, Vector2{}, true));

        platform = std::make_shared<RigidBody>(Polygon::MakeBox(3, 0.4f), earth, Vector2{18, -0.2f}, true);
        platform->SetKinematic(true);
        engine.addBody(platform);

        addSensor(Polygon::MakeBox(10, 1), {21, -6}, SpikesTag);
        addSensor(Polygon::MakeBox(1, 3), {38, 1.5f}, GoalTag);
        for (const Vector2 at : {Vector2{8, 2}, Vector2{21, 1.2f}, Vector2{31, 1}}) addSensor(Circle(0.3f), at, CoinTag);

        player = std::make_unique<CharacterController>(engine.getWorld(), Vector2{0, 1});
        engine.addCollisionListener(this);
        engine.setBeforeStep([this](float dt) { beforeStep(dt); });
    }
    ~Game() override { engine.removeCollisionListener(this); }

    // Once per frame, with the time since the last one.
    void frame(float seconds, const Buttons& buttons) {
        player->move(buttons.direction);
        if (buttons.jump && !held.jump) player->jump();
        if (!buttons.jump && held.jump) player->releaseJump();
        held = buttons;

        const FixedStepResult result = engine.advance(seconds);

        // Rules run after the steps: the world cannot change inside a callback.
        for (const RigidBodyPtr& coin : collected) engine.removeBody(coin);
        coins += static_cast<int>(collected.size());
        collected.clear();
        if (hurt) { player->teleport({0, 1}); ++deaths; hurt = false; }

        // Between the last two steps, where a renderer would draw the player.
        drawn = player->getBody()->GetInterpolatedPosition(result.interpolationAlpha);
    }

    Vector2 where() const { return player->getPosition(); }
    bool grounded() const { return player->isGrounded(); }
    Vector2 drawnAt() const { return drawn; }
    float platformX() const { return platform->position.x; }
    int coins = 0, deaths = 0;
    bool won = false;

    void onCollisionBegin(const CollisionEvent& event) override {
        const std::uint64_t me = player->getBody()->GetId();
        if (event.bodyAId != me && event.bodyBId != me) return;
        const std::uint64_t other = event.bodyAId == me ? event.bodyBId : event.bodyAId;
        for (const RigidBodyPtr& body : engine.getBodies()) {
            if (body->GetId() != other) continue;
            if (body->GetUserData() == CoinTag) collected.insert(body);
            if (body->GetUserData() == SpikesTag) hurt = true;
            if (body->GetUserData() == GoalTag) won = true;
        }
    }

private:
    void addSensor(const Shape& shape, Vector2 at, Tag tag) {
        auto body = std::make_shared<RigidBody>(shape, Material{}, at, true);
        body->SetSensor(true);
        body->SetUserData(tag);
        engine.addBody(body);
    }
    // Before every fixed step: platforms first, then whoever stands on them.
    void beforeStep(float dt) {
        clock += dt;
        platform->SetVelocity({3 * std::sin(static_cast<float>(clock)), 0});
        player->update(dt);
    }

    Engine engine;
    RigidBodyPtr platform;
    std::unique_ptr<CharacterController> player;
    Buttons held;
    std::set<RigidBodyPtr> collected;
    bool hurt = false;
    double clock = 0;
    Vector2 drawn;
};

// What a player does: run right, but wait for the platform and ride it.
Buttons play(const Game& game) {
    const Vector2 at = game.where();
    const float gap = game.platformX() - at.x;
    Buttons press;
    press.direction = 1;
    if (at.x > 5 && at.x < 8 && game.grounded()) press.jump = true; // the first coin
    if (at.x > 15 && at.x < 16.5f && gap > 2.8f) press.direction = 0;
    if (at.x >= 16.5f && at.x < 25.5f && game.platformX() < 23.2f) press.direction = std::fabs(gap) > 0.2f ? std::copysign(1.0f, gap) : 0.0f;
    if (at.x > 19 && at.x < 22 && game.grounded()) press.jump = true;
    if (at.x > 24.5f && at.x < 26 && game.grounded()) press.jump = true;
    return press;
}
}

int main() {
    // The same game at three frame rates: steps are fixed, frames are not.
    for (const float rate : {30.0f, 60.0f, 144.0f}) {
        Game game;
        double seconds = 0, jitter = 0;
        while (!game.won && seconds < 40) {
            game.frame(1 / rate, play(game));
            seconds += 1 / rate;
            jitter = std::max(jitter, double((game.drawnAt() - game.where()).magnitude()));
        }
        std::printf("%3.0f fps: %s after %.1f s, %d coins, %d deaths, drawn within %.2f m of the last step\n",
            rate, game.won ? "won" : "lost", seconds, game.coins, game.deaths, jitter);
        if (!game.won || game.coins != 3) return 1;
    }
    return 0;
}
