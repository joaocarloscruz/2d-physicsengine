#include <emscripten/bind.h>
#include "checked_indices.h"
#include "engine.h"
#include "physics/core/character_controller.h"
#include "physics/core/compound_shape.h"
#include "physics/core/explosion.h"
#include "physics/core/forces/buoyancy.h"
#include "physics/core/forces/point_gravity.h"
#include "physics/core/forces/wind.h"
#include "physics/core/gear_joint.h"
#include "physics/core/motor_joint.h"
#include "physics/core/pulley_joint.h"
#include <climits>
#include <memory>
#include <utility>
#include <vector>

namespace PhysicsEngine::Wasm {
namespace {
// Outlines are filled point by point: reading a JS array inside a native call
// could run user code in the middle of it (docs/wasm-exception-boundary.md).
struct PointList {
    std::vector<Vector2> points;
    void add(Vector2 p) { points.push_back(p); }
    void clear() { points.clear(); }
    std::size_t size() const { return points.size(); }
    Vector2 getPoint(double index) const { return points[Index(index, points.size())]; }
};
struct CompoundBuilder {
    std::vector<CompoundPart> parts;
    void add(const Shape& shape, Vector2 position, float angle) { parts.push_back(CompoundPart::Of(shape, position, angle)); }
    std::size_t size() const { return parts.size(); }
    Compound* build(bool recenter) const { return new Compound(parts, recenter); }
};

// The engine owns this; JS shares the generator to change it later.
template<class Force> class SharedForce final : public IForceGenerator {
public:
    explicit SharedForce(std::shared_ptr<Force> force) : force(std::move(force)) {}
    void applyForce(RigidBody* body) override { force->applyForce(body); }
    void prepareStep(float deltaTime) override { force->prepareStep(deltaTime); }
private:
    std::shared_ptr<Force> force;
};
template<class Force, class... Arguments> std::shared_ptr<Force> AddForce(Engine& engine, Arguments... arguments) {
    auto force = std::make_shared<Force>(arguments...);
    engine.addUniversalForce(std::make_unique<SharedForce<Force>>(force));
    return force;
}

struct CharacterSettingsInput : CharacterSettings { double jumpsInAir = 0; };
CharacterSettings Native(const CharacterSettingsInput& input) {
    CharacterSettings settings = input;
    settings.airJumps = static_cast<int>(std::min<std::size_t>(Count(input.jumpsInAir), INT_MAX));
    return settings;
}
CharacterSettingsInput Input(const CharacterSettings& settings) {
    CharacterSettingsInput input;
    static_cast<CharacterSettings&>(input) = settings;
    input.jumpsInAir = settings.airJumps;
    return input;
}
// Keeps the engine alive for as long as the controller.
struct Character {
    std::shared_ptr<Engine> engine;
    CharacterController controller;
    Character(std::shared_ptr<Engine> e, Vector2 position, const CharacterSettingsInput& settings)
        : engine(std::move(e)), controller(engine->getWorld(), position, Native(settings)) {}
};
std::shared_ptr<Character> CreateCharacter(std::shared_ptr<Engine> engine, Vector2 position, CharacterSettingsInput settings) {
    if (!engine) throw std::invalid_argument("A character needs an engine");
    return std::make_shared<Character>(std::move(engine), position, settings);
}

struct Blast {
    std::vector<BlastHit> hits;
    std::size_t size() const { return hits.size(); }
    const BlastHit& at(double index) const { return hits.at(Index(index, hits.size())); }
};
Blast* ExplodeAt(Engine& engine, Vector2 center, float radius, float impulse, bool blockedByStatics) {
    Explosion explosion;
    explosion.center = center;
    explosion.radius = radius;
    explosion.impulse = impulse;
    explosion.blockedByStatics = blockedByStatics;
    return new Blast{Explode(engine, explosion)};
}
}
}

EMSCRIPTEN_BINDINGS(game) {
    using namespace emscripten;
    using namespace PhysicsEngine;
    using namespace PhysicsEngine::Wasm;

    class_<PointList>("PointList").constructor<>()
        .function("add", &PointList::add).function("clear", &PointList::clear)
        .function("size", &PointList::size).function("getPoint", &PointList::getPoint);
    class_<Compound, base<Shape>>("Compound")
        .function("getArea", &Compound::GetArea).function("getPartCount", &Compound::GetPartCount)
        .function("getOffset", &Compound::GetOffset);
    class_<CompoundBuilder>("CompoundBuilder").constructor<>()
        .function("add", &CompoundBuilder::add).function("size", &CompoundBuilder::size)
        .function("build", &CompoundBuilder::build, allow_raw_pointers());
    // Convex outline, kept where it was given.
    function("createPolygon", optional_override([](const PointList& l) { return new Polygon(l.points); }), allow_raw_pointers());
    // Outline that may be concave; see Compound.getOffset when recentred.
    function("createConcave", optional_override([](const PointList& l, bool recenter) {
        return new Compound(Compound::FromOutline(l.points, recenter));
    }), allow_raw_pointers());
    function("createTerrain", optional_override([](const PointList& l, float thickness, bool closed) {
        return new Compound(Compound::Terrain(l.points, thickness, closed));
    }), allow_raw_pointers());

    class_<PointGravity>("PointGravity").smart_ptr<std::shared_ptr<PointGravity>>("PointGravityPtr")
        .function("getCenter", &PointGravity::getCenter).function("setCenter", &PointGravity::setCenter)
        .function("getOrbitSpeed", &PointGravity::getOrbitSpeed);
    class_<Buoyancy>("Buoyancy").smart_ptr<std::shared_ptr<Buoyancy>>("BuoyancyPtr")
        .function("setFlow", &Buoyancy::setFlow).function("getFlow", &Buoyancy::getFlow)
        .function("setSurface", &Buoyancy::setSurface).function("getSurface", &Buoyancy::getSurface)
        .function("getSubmergedArea", optional_override([](const Buoyancy& b, const RigidBody& body) { return b.measure(body).area; }));
    class_<Wind>("Wind").smart_ptr<std::shared_ptr<Wind>>("WindPtr")
        .function("setVelocity", &Wind::setVelocity).function("getVelocity", &Wind::getVelocity);
    function("addPointGravity", &AddForce<PointGravity, Vector2, float, float, float>);
    function("addBuoyancy", &AddForce<Buoyancy, Vector2, Vector2, float, Vector2, float, float>);
    function("addWind", &AddForce<Wind, Vector2, float, float>);
    function("addWindZone", &AddForce<Wind, Vector2, float, float, Vector2, Vector2>);

    class_<Blast>("BlastResults")
        .function("size", &Blast::size)
        .function("getBody", optional_override([](const Blast& b, double i) { return b.at(i).body; }))
        .function("getDistance", optional_override([](const Blast& b, double i) { return b.at(i).distance; }))
        .function("getImpulse", optional_override([](const Blast& b, double i) { return b.at(i).impulse; }));
    function("explode", &ExplodeAt, allow_raw_pointers());

    class_<PulleyJoint, base<IJoint>>("PulleyJoint").smart_ptr<std::shared_ptr<PulleyJoint>>("PulleyJointPtr")
        .function("getGroundA", &PulleyJoint::getGroundA).function("getGroundB", &PulleyJoint::getGroundB)
        .function("getRatio", &PulleyJoint::getRatio).function("getLengthA", &PulleyJoint::getLengthA)
        .function("getLengthB", &PulleyJoint::getLengthB).function("getTension", &PulleyJoint::getTension);
    class_<GearJoint, base<IJoint>>("GearJoint").smart_ptr<std::shared_ptr<GearJoint>>("GearJointPtr")
        .function("getRatio", &GearJoint::getRatio).function("getError", &GearJoint::getError);
    class_<MotorJoint, base<IJoint>>("MotorJoint").smart_ptr<std::shared_ptr<MotorJoint>>("MotorJointPtr")
        .function("setLinearOffset", &MotorJoint::setLinearOffset).function("getLinearOffset", &MotorJoint::getLinearOffset)
        .function("setAngularOffset", &MotorJoint::setAngularOffset).function("getAngularOffset", &MotorJoint::getAngularOffset)
        .function("setMaxForce", &MotorJoint::setMaxForce).function("getMaxForce", &MotorJoint::getMaxForce)
        .function("setMaxTorque", &MotorJoint::setMaxTorque).function("getMaxTorque", &MotorJoint::getMaxTorque)
        .function("setCorrection", &MotorJoint::setCorrection).function("getCorrection", &MotorJoint::getCorrection);
    function("createPulleyJoint", optional_override([](RigidBodyPtr a, RigidBodyPtr b, Vector2 groundA, Vector2 groundB,
                                                       Vector2 anchorA, Vector2 anchorB, float ratio) {
        return std::make_shared<PulleyJoint>(std::move(a), std::move(b), groundA, groundB, anchorA, anchorB, ratio);
    }));
    function("createGearJoint", optional_override([](RigidBodyPtr a, RigidBodyPtr b, float ratio) {
        return std::make_shared<GearJoint>(std::move(a), std::move(b), ratio);
    }));
    function("createMotorJoint", optional_override([](RigidBodyPtr a, RigidBodyPtr b, float maxForce, float maxTorque, float correction) {
        return std::make_shared<MotorJoint>(std::move(a), std::move(b), maxForce, maxTorque, correction);
    }));

    class_<WorldState>("WorldState");
    function("saveState", optional_override([](const Engine& e) { return e.getWorld().saveState(); }));
    function("restoreState", optional_override([](Engine& e, const WorldState& state) { e.getWorld().restoreState(state); }));

    value_object<CharacterSettingsInput>("CharacterSettings")
        .field("width", &CharacterSettings::width).field("height", &CharacterSettings::height)
        .field("maxSlope", &CharacterSettings::maxSlope).field("stepHeight", &CharacterSettings::stepHeight)
        .field("walkSpeed", &CharacterSettings::walkSpeed)
        .field("groundAcceleration", &CharacterSettings::groundAcceleration)
        .field("groundDeceleration", &CharacterSettings::groundDeceleration)
        .field("airAcceleration", &CharacterSettings::airAcceleration)
        .field("gravity", &CharacterSettings::gravity).field("maxFallSpeed", &CharacterSettings::maxFallSpeed)
        .field("jumpHeight", &CharacterSettings::jumpHeight).field("jumpCut", &CharacterSettings::jumpCut)
        .field("airJumps", &CharacterSettingsInput::jumpsInAir)
        .field("coyoteTime", &CharacterSettings::coyoteTime).field("jumpBuffer", &CharacterSettings::jumpBuffer)
        .field("mass", &CharacterSettings::mass).field("pushForce", &CharacterSettings::pushForce);
    function("defaultCharacterSettings", optional_override([] { return Input({}); }));
    function("createCharacter", &CreateCharacter);
    class_<Character>("CharacterController").smart_ptr<std::shared_ptr<Character>>("CharacterControllerPtr")
        .function("move", optional_override([](Character& c, float direction) { c.controller.move(direction); }))
        .function("jump", optional_override([](Character& c) { c.controller.jump(); }))
        .function("releaseJump", optional_override([](Character& c) { c.controller.releaseJump(); }))
        .function("dropThrough", optional_override([](Character& c) { c.controller.dropThrough(); }))
        .function("update", optional_override([](Character& c, float dt) { c.controller.update(dt); }))
        .function("getBody", optional_override([](const Character& c) { return c.controller.getBody(); }))
        .function("getPosition", optional_override([](const Character& c) { return c.controller.getPosition(); }))
        .function("getFeet", optional_override([](const Character& c) { return c.controller.getFeet(); }))
        .function("teleport", optional_override([](Character& c, Vector2 p) { c.controller.teleport(p); }))
        .function("getVelocity", optional_override([](const Character& c) { return c.controller.getVelocity(); }))
        .function("setVelocity", optional_override([](Character& c, Vector2 v) { c.controller.setVelocity(v); }))
        .function("isGrounded", optional_override([](const Character& c) { return c.controller.isGrounded(); }))
        .function("getGroundNormal", optional_override([](const Character& c) { return c.controller.getGroundNormal(); }))
        // null in the air
        .function("getGround", optional_override([](const Character& c) { return c.controller.getGround(); }))
        .function("getWall", optional_override([](const Character& c) { return c.controller.getWall(); }))
        .function("justJumped", optional_override([](const Character& c) { return c.controller.justJumped(); }))
        .function("getLandingSpeed", optional_override([](const Character& c) { return c.controller.getLandingSpeed(); }))
        .function("getSettings", optional_override([](const Character& c) { return Input(c.controller.getSettings()); }))
        .function("setSettings", optional_override([](Character& c, CharacterSettingsInput s) { c.controller.setSettings(Native(s)); }))
        // A copy of the controller's state, and back: with saveState, a
        // rollback.
        .function("saveState", optional_override([](const Character& c) { return std::make_shared<Character>(c); }))
        .function("restoreState", optional_override([](Character& c, const Character& saved) {
            if (saved.controller.getBody() != c.controller.getBody())
                throw std::invalid_argument("Character state must come from the same character");
            c.controller = saved.controller;
        }));
}
