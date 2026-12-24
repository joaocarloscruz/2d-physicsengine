#include <emscripten/bind.h>

#include <memory>
#include "checked_indices.h"
#include "collision_events.h"

#include "engine.h"
#include "physics/core/charged_particle.h"
#include "physics/core/prismatic_joint.h"
#include "physics/core/mouse_joint.h"
#include "physics/core/weld_joint.h"
#include "physics/core/wheel_joint.h"
#include "physics/core/material.h"
#include "physics/core/spatial_queries.h"
#include "physics/core/fixed_step_runner.h"
#include "physics/core/particles/particle_system.h"
#include "physics/core/rigidbody.h"
#include "physics/core/shape.h"
#include "physics/core/simulation_config.h"
#include "physics/core/simulation_statistics.h"
#include "physics/math/vector2.h"

namespace PhysicsEngine {
namespace {

// Keep integer input fields as JS doubles until the complete native call can
// validate them. Embind otherwise truncates/wraps before native validation.
struct SimulationConfigInput : SimulationConfig {
    double substepCount = 8, iterationCount = 10, ccdCount = 32, solverSubstepCount = 4;
};
int SignedCount(double value) {
    const auto count = Wasm::Count(value);
    if (count > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        throw std::invalid_argument("Simulation count exceeds native integer range");
    return static_cast<int>(count);
}
void SetSimulationConfig(Engine& engine, const SimulationConfigInput& input) {
    SimulationConfig native = input;
    native.maxSubstepsPerAdvance = SignedCount(input.substepCount);
    native.solverIterations = SignedCount(input.iterationCount);
    native.maximumCcdImpacts = SignedCount(input.ccdCount);
    native.solverSubsteps = SignedCount(input.solverSubstepCount);
    engine.setSimulationConfig(native);
}
SimulationConfigInput GetSimulationConfig(const Engine& engine) {
    SimulationConfigInput result;
    const auto& native = engine.getSimulationConfig();
    static_cast<SimulationConfig&>(result) = native;
    result.substepCount = native.maxSubstepsPerAdvance;
    result.iterationCount = native.solverIterations;
    result.ccdCount = native.maximumCcdImpacts;
    result.solverSubstepCount = native.solverSubsteps;
    return result;
}

RigidBodyPtr CreateRigidBody(
    Shape* shape,
    const Material& material,
    const Vector2& position,
    bool isStatic
) {
    return std::make_shared<RigidBody>(shape, material, position, isStatic);
}

Polygon* CreateBox(float width, float height) {
    return new Polygon(Polygon::MakeBox(width, height));
}

ParticleSystemPtr CreateParticleSystem() {
    return std::make_shared<ParticleSystem>();
}

std::shared_ptr<DistanceJoint> CreateDistanceJoint(RigidBodyPtr a, RigidBodyPtr b, float length, Vector2 anchorA, Vector2 anchorB) {
    return std::make_shared<DistanceJoint>(std::move(a), std::move(b), length, anchorA, anchorB);
}
std::shared_ptr<RevoluteJoint> CreateRevoluteJoint(RigidBodyPtr a, RigidBodyPtr b, Vector2 anchorA, Vector2 anchorB) {
    return std::make_shared<RevoluteJoint>(std::move(a), std::move(b), anchorA, anchorB);
}
std::shared_ptr<PrismaticJoint> CreatePrismaticJoint(RigidBodyPtr a, RigidBodyPtr b,
    Vector2 axis, Vector2 anchorA, Vector2 anchorB) {
    return std::make_shared<PrismaticJoint>(std::move(a), std::move(b), axis, anchorA, anchorB);
}
std::shared_ptr<MouseJoint> CreateMouseJoint(RigidBodyPtr ground, RigidBodyPtr body, Vector2 localAnchor,
    Vector2 target, float frequency, float dampingRatio, float maxForce) {
    return std::make_shared<MouseJoint>(std::move(ground), std::move(body), localAnchor, target,
        frequency, dampingRatio, maxForce);
}
std::shared_ptr<WeldJoint> CreateWeldJoint(RigidBodyPtr a, RigidBodyPtr b, Vector2 anchorA, Vector2 anchorB) {
    return std::make_shared<WeldJoint>(std::move(a), std::move(b), anchorA, anchorB);
}
std::shared_ptr<WheelJoint> CreateWheelJoint(RigidBodyPtr a, RigidBodyPtr b, Vector2 axis,
    Vector2 anchorA, Vector2 anchorB) {
    return std::make_shared<WheelJoint>(std::move(a), std::move(b), axis, anchorA, anchorB);
}

} // namespace
} // namespace PhysicsEngine

EMSCRIPTEN_BINDINGS(physics_engine) {
    using namespace emscripten;
    using namespace PhysicsEngine;

    value_object<Vector2>("Vector2")
        .field("x", &Vector2::x)
        .field("y", &Vector2::y);

    value_object<Vector2d>("Vector2d")
        .field("x", &Vector2d::x)
        .field("y", &Vector2d::y);
    value_object<UniformElectromagneticField>("UniformElectromagneticField")
        .field("electric", &UniformElectromagneticField::electric)
        .field("magnetic", &UniformElectromagneticField::magnetic);
    class_<ChargedParticle>("ChargedParticle")
        .constructor<>()
        .constructor<Vector2d, Vector2d, double, double>()
        .function("getPosition", optional_override([](const ChargedParticle& p) { return p.getPosition(); }))
        .function("getVelocity", optional_override([](const ChargedParticle& p) { return p.getVelocity(); }))
        .function("getMass", &ChargedParticle::getMass)
        .function("getCharge", &ChargedParticle::getCharge)
        .function("getKineticEnergy", &ChargedParticle::getKineticEnergy)
        .function("setState", &ChargedParticle::setState)
        .function("step", &ChargedParticle::step);

    value_object<Material>("Material")
        .field("density", &Material::density)
        .field("restitution", &Material::restitution)
        .field("staticFriction", &Material::staticFriction)
        .field("dynamicFriction", &Material::dynamicFriction);

    value_object<SimulationConfigInput>("SimulationConfig")
        .field("fixedTimeStep", &SimulationConfig::fixedTimeStep)
        .field("maxSubstepsPerAdvance", &SimulationConfigInput::substepCount)
        .field("solverIterations", &SimulationConfigInput::iterationCount)
        .field("positionCorrectionFactor", &SimulationConfig::positionCorrectionFactor)
        .field("penetrationSlop", &SimulationConfig::penetrationSlop)
        .field("warmStartFactor", &SimulationConfig::warmStartFactor)
        .field("restitutionVelocityThreshold", &SimulationConfig::restitutionVelocityThreshold)
        .field("velocityTolerance", &SimulationConfig::velocityTolerance)
        .field("maxPositionCorrection", &SimulationConfig::maxPositionCorrection)
        .field("enableLinearVelocityLimit", &SimulationConfig::enableLinearVelocityLimit)
        .field("maxLinearSpeed", &SimulationConfig::maxLinearSpeed)
        .field("enableAngularVelocityLimit", &SimulationConfig::enableAngularVelocityLimit)
        .field("maxAngularSpeed", &SimulationConfig::maxAngularSpeed)
        .field("enableSleeping", &SimulationConfig::enableSleeping)
        .field("sleepEnergyThreshold", &SimulationConfig::sleepEnergyThreshold)
        .field("sleepTimeThreshold", &SimulationConfig::sleepTimeThreshold)
        .field("maximumCcdImpacts", &SimulationConfigInput::ccdCount)
        .field("enableFrictionDisplacementCorrection", &SimulationConfig::enableFrictionDisplacementCorrection)
        .field("enableSpeculativeContacts", &SimulationConfig::enableSpeculativeContacts)
        .field("solverSubsteps", &SimulationConfigInput::solverSubstepCount)
        .field("contactHertz", &SimulationConfig::contactHertz)
        .field("contactDampingRatio", &SimulationConfig::contactDampingRatio)
        .field("contactPushSpeed", &SimulationConfig::contactPushSpeed)
        .field("enableJointSubsteps", &SimulationConfig::enableJointSubsteps)
        .field("jointHertz", &SimulationConfig::jointHertz)
        .field("jointDampingRatio", &SimulationConfig::jointDampingRatio);

    value_object<FixedStepResult>("FixedStepResult")
        .field("stepsPerformed", &FixedStepResult::stepsPerformed)
        .field("simulatedTime", &FixedStepResult::simulatedTime)
        .field("remainingTime", &FixedStepResult::remainingTime)
        .field("interpolationAlpha", &FixedStepResult::interpolationAlpha);

    value_object<SimulationStatistics>("SimulationStatistics")
        .field("integratedBodyCount", &SimulationStatistics::integratedBodyCount)
        .field("integratedParticleCount", &SimulationStatistics::integratedParticleCount)
        .field("broadPhaseCandidateCount", &SimulationStatistics::broadPhaseCandidateCount)
        .field("narrowPhaseCandidateCount", &SimulationStatistics::narrowPhaseCandidateCount)
        .field("resolvedContactCount", &SimulationStatistics::resolvedContactCount)
        .field("solverIterationCount", &SimulationStatistics::solverIterationCount)
        .field("activeContactCount", &SimulationStatistics::activeContactCount)
        .field("fluidIterationCount", &SimulationStatistics::fluidIterationCount)
        .field("ccdImpactCount", &SimulationStatistics::ccdImpactCount)
        .field("islandCount", &SimulationStatistics::islandCount)
        .field("solvedIslandCount", &SimulationStatistics::solvedIslandCount)
        .field("sleepingBodyCount", &SimulationStatistics::sleepingBodyCount)
        .field("solvedConstraintCount", &SimulationStatistics::solvedConstraintCount)
        .field("ccdIterationLimitReached", &SimulationStatistics::ccdIterationLimitReached);

    value_object<AABB>("AABB")
        .field("min", &AABB::min)
        .field("max", &AABB::max);

    class_<Shape>("Shape");

    class_<Circle, base<Shape>>("Circle")
        .constructor<float>()
        .function("getArea", &Circle::GetArea)
        .function("getRadius", &Circle::GetRadius);

    class_<Polygon, base<Shape>>("Polygon")
        .class_function("makeBox", &CreateBox, allow_raw_pointers())
        .function("getArea", &Polygon::GetArea);

    // halfLength is half the spine; bodies copy the shape at creation.
    class_<Capsule, base<Shape>>("Capsule")
        .constructor<float, float>()
        .function("getArea", &Capsule::GetArea)
        .function("getHalfLength", &Capsule::GetHalfLength)
        .function("getRadius", &Capsule::GetRadius);

    class_<RigidBody>("RigidBody")
        .smart_ptr<RigidBodyPtr>("RigidBodyPtr")
        .function("applyForce", &RigidBody::ApplyForce)
        .function("applyTorque", &RigidBody::ApplyTorque)
        // At an offset from the centre, and at a world point.
        .function("applyImpulse", &RigidBody::ApplyImpulse)
        .function("applyForceAt", &RigidBody::ApplyForceAt)
        .function("applyImpulseAt", &RigidBody::ApplyImpulseAt)
        .function("applyAngularImpulse", &RigidBody::ApplyAngularImpulse)
        .function("getWorldPoint", &RigidBody::GetWorldPoint)
        .function("getLocalPoint", &RigidBody::GetLocalPoint)
        .function("getWorldVector", &RigidBody::GetWorldVector)
        .function("getLocalVector", &RigidBody::GetLocalVector)
        .function("getInterpolatedPosition", &RigidBody::GetInterpolatedPosition)
        .function("getInterpolatedOrientation", &RigidBody::GetInterpolatedOrientation)
        .function("getAABB", &RigidBody::GetAABB)
        .function("getInertia", &RigidBody::GetInertia)
        .function("setStatic", &RigidBody::SetStatic)
        .function("sleep", &RigidBody::Sleep)
        .function("getGravityScale", &RigidBody::GetGravityScale)
        .function("setGravityScale", &RigidBody::SetGravityScale)
        .function("getLinearDamping", &RigidBody::GetLinearDamping)
        .function("setLinearDamping", &RigidBody::SetLinearDamping)
        .function("getAngularDamping", &RigidBody::GetAngularDamping)
        .function("setAngularDamping", &RigidBody::SetAngularDamping)
        .function("getSurfaceSpeed", &RigidBody::GetSurfaceSpeed)
        .function("setSurfaceSpeed", &RigidBody::SetSurfaceSpeed)
        .function("isOneWay", &RigidBody::IsOneWay)
        .function("setOneWay", optional_override([](RigidBody& body, bool enabled) { body.SetOneWay(enabled); }))
        .function("setOneWay", &RigidBody::SetOneWay)
        .function("ignoresOneWay", &RigidBody::IgnoresOneWay)
        .function("setIgnoresOneWay", &RigidBody::SetIgnoresOneWay)
        .function("getCollisionGroup", &RigidBody::GetCollisionGroup)
        .function("setCollisionGroup", &RigidBody::SetCollisionGroup)
        .function("getPosition", &RigidBody::GetPosition)
        .function("getOrientation", &RigidBody::GetOrientation)
        .function("getVelocity", &RigidBody::GetVelocity)
        .function("getAngularVelocity", &RigidBody::GetAngularVelocity)
        .function("getMass", &RigidBody::GetMass)
        .function("getId", &RigidBody::GetId)
        .function("getCollisionCategoryBits", &RigidBody::GetCollisionCategoryBits)
        .function("getCollisionMaskBits", &RigidBody::GetCollisionMaskBits)
        .function("isStatic", &RigidBody::IsStatic)
        .function("isKinematic", &RigidBody::IsKinematic)
        .function("setKinematic", &RigidBody::SetKinematic)
        .function("hasFixedRotation", &RigidBody::HasFixedRotation)
        .function("setFixedRotation", &RigidBody::SetFixedRotation)
        .function("isAwake", &RigidBody::IsAwake)
        .function("wake", &RigidBody::Wake)
        .function("isCcdEnabled", &RigidBody::IsCcdEnabled)
        .function("setCcdEnabled", &RigidBody::SetCcdEnabled)
        .function("setPosition", &RigidBody::SetPosition)
        .function("setOrientation", &RigidBody::SetOrientation)
        .function("setVelocity", &RigidBody::SetVelocity)
        .function("setAngularVelocity", &RigidBody::SetAngularVelocity)
        .function("setMass", &RigidBody::SetMass)
        .function("setCollisionCategoryBits", &RigidBody::SetCollisionCategoryBits)
        .function("setCollisionMaskBits", &RigidBody::SetCollisionMaskBits)
        .function("isSensor", &RigidBody::IsSensor)
        .function("setSensor", &RigidBody::SetSensor)
        // User data is a JS number: an exact integer in [0, UINTPTR_MAX]
        // (2^32 - 1 on wasm32), checked before Embind could wrap it.
        .function("getUserData", optional_override([](const RigidBody& body) {
            return static_cast<double>(body.GetUserData());
        }))
        .function("setUserData", optional_override([](RigidBody& body, double value) {
            if (!std::isfinite(value) || value < 0 || std::floor(value) != value ||
                value > static_cast<double>(std::numeric_limits<std::uintptr_t>::max()))
                throw std::invalid_argument("User data must be an integer from 0 to 2^32 - 1");
            body.SetUserData(static_cast<std::uintptr_t>(value));
        }));

    function("createRigidBody", &CreateRigidBody, allow_raw_pointers());
    class_<IJoint>("Joint")
        .smart_ptr<JointPtr>("JointPtr")
        .function("getAnchorA", &IJoint::getAnchorA)
        .function("getAnchorB", &IJoint::getAnchorB)
        .function("setCollideConnected", &IJoint::setCollideConnected)
        .function("getCollideConnected", &IJoint::getCollideConnected)
        .function("getBodyA", &IJoint::getBodyA)
        .function("getBodyB", &IJoint::getBodyB)
        .function("getReactionForce", &IJoint::getReactionForce)
        .function("getReactionTorque", &IJoint::getReactionTorque)
        .function("setBreakLimits", &IJoint::setBreakLimits)
        .function("getBreakForce", &IJoint::getBreakForce)
        .function("getBreakTorque", &IJoint::getBreakTorque);
    class_<PrismaticJoint, base<IJoint>>("PrismaticJoint")
        .smart_ptr<std::shared_ptr<PrismaticJoint>>("PrismaticJointPtr")
        .function("getAxis", &PrismaticJoint::getAxis)
        .function("getLocalAxis", &PrismaticJoint::getLocalAxis)
        .function("getTranslation", &PrismaticJoint::getTranslation)
        .function("getTranslationSpeed", &PrismaticJoint::getTranslationSpeed)
        .function("getTransverseError", &PrismaticJoint::getTransverseError)
        .function("getAngle", &PrismaticJoint::getAngle)
        .function("getReferenceAngle", &PrismaticJoint::getReferenceAngle)
        .function("setMotor", &PrismaticJoint::setMotor)
        .function("isMotorEnabled", &PrismaticJoint::isMotorEnabled)
        .function("getMotorSpeed", &PrismaticJoint::getMotorSpeed)
        .function("getMaxMotorForce", &PrismaticJoint::getMaxMotorForce)
        .function("getMotorForce", &PrismaticJoint::getMotorForce)
        .function("setLimits", &PrismaticJoint::setLimits)
        .function("areLimitsEnabled", &PrismaticJoint::areLimitsEnabled)
        .function("getLowerLimit", &PrismaticJoint::getLowerLimit)
        .function("getUpperLimit", &PrismaticJoint::getUpperLimit);
    function("createPrismaticJoint", &CreatePrismaticJoint);
    class_<RevoluteJoint, base<IJoint>>("RevoluteJoint")
        .smart_ptr<std::shared_ptr<RevoluteJoint>>("RevoluteJointPtr")
        .function("setMotor", &RevoluteJoint::setMotor)
        .function("isMotorEnabled", &RevoluteJoint::isMotorEnabled)
        .function("getMotorSpeed", &RevoluteJoint::getMotorSpeed)
        .function("getMaxMotorTorque", &RevoluteJoint::getMaxMotorTorque)
        .function("getMotorTorque", &RevoluteJoint::getMotorTorque)
        .function("setLimits", &RevoluteJoint::setLimits)
        .function("areLimitsEnabled", &RevoluteJoint::areLimitsEnabled)
        .function("getLowerLimit", &RevoluteJoint::getLowerLimit)
        .function("getUpperLimit", &RevoluteJoint::getUpperLimit)
        .function("getAngle", &RevoluteJoint::getAngle);
    class_<DistanceJoint, base<IJoint>>("DistanceJoint")
        .smart_ptr<std::shared_ptr<DistanceJoint>>("DistanceJointPtr")
        .function("getLength", &DistanceJoint::getLength)
        .function("setSpring", &DistanceJoint::setSpring)
        .function("getSpringFrequency", &DistanceJoint::getSpringFrequency)
        .function("getSpringDampingRatio", &DistanceJoint::getSpringDampingRatio)
        .function("setLengthRange", &DistanceJoint::setLengthRange)
        .function("getMinLength", &DistanceJoint::getMinLength)
        .function("getMaxLength", &DistanceJoint::getMaxLength)
        .function("getCurrentLength", &DistanceJoint::getCurrentLength);
    class_<MouseJoint, base<IJoint>>("MouseJoint")
        .smart_ptr<std::shared_ptr<MouseJoint>>("MouseJointPtr")
        .function("setTarget", &MouseJoint::setTarget)
        .function("getTarget", &MouseJoint::getTarget)
        .function("getLocalAnchor", &MouseJoint::getLocalAnchor)
        .function("setSpring", &MouseJoint::setSpring)
        .function("getFrequency", &MouseJoint::getFrequency)
        .function("getDampingRatio", &MouseJoint::getDampingRatio)
        .function("setMaxForce", &MouseJoint::setMaxForce)
        .function("getMaxForce", &MouseJoint::getMaxForce)
        .function("getReactionForce", &MouseJoint::getReactionForce);
    class_<WeldJoint, base<IJoint>>("WeldJoint")
        .smart_ptr<std::shared_ptr<WeldJoint>>("WeldJointPtr")
        .function("setLinearSpring", &WeldJoint::setLinearSpring)
        .function("setAngularSpring", &WeldJoint::setAngularSpring)
        .function("getLinearFrequency", &WeldJoint::getLinearFrequency)
        .function("getLinearDampingRatio", &WeldJoint::getLinearDampingRatio)
        .function("getAngularFrequency", &WeldJoint::getAngularFrequency)
        .function("getAngularDampingRatio", &WeldJoint::getAngularDampingRatio)
        .function("getAngle", &WeldJoint::getAngle)
        .function("getReferenceAngle", &WeldJoint::getReferenceAngle)
        .function("getSeparation", &WeldJoint::getSeparation);
    class_<WheelJoint, base<IJoint>>("WheelJoint")
        .smart_ptr<std::shared_ptr<WheelJoint>>("WheelJointPtr")
        .function("getAxis", &WheelJoint::getAxis)
        .function("getLocalAxis", &WheelJoint::getLocalAxis)
        .function("getTranslation", &WheelJoint::getTranslation)
        .function("getTranslationSpeed", &WheelJoint::getTranslationSpeed)
        .function("getTransverseError", &WheelJoint::getTransverseError)
        .function("getAngularSpeed", &WheelJoint::getAngularSpeed)
        .function("setSpring", &WheelJoint::setSpring)
        .function("getSpringFrequency", &WheelJoint::getSpringFrequency)
        .function("getSpringDampingRatio", &WheelJoint::getSpringDampingRatio)
        .function("getSpringForce", &WheelJoint::getSpringForce)
        .function("setMotor", &WheelJoint::setMotor)
        .function("isMotorEnabled", &WheelJoint::isMotorEnabled)
        .function("getMotorSpeed", &WheelJoint::getMotorSpeed)
        .function("getMaxMotorTorque", &WheelJoint::getMaxMotorTorque)
        .function("getMotorTorque", &WheelJoint::getMotorTorque)
        .function("setLimits", &WheelJoint::setLimits)
        .function("areLimitsEnabled", &WheelJoint::areLimitsEnabled)
        .function("getLowerLimit", &WheelJoint::getLowerLimit)
        .function("getUpperLimit", &WheelJoint::getUpperLimit);
    function("createDistanceJoint", &CreateDistanceJoint);
    function("createMouseJoint", &CreateMouseJoint);
    function("createWeldJoint", &CreateWeldJoint);
    function("createWheelJoint", &CreateWheelJoint);
    function("createRevoluteJoint", &CreateRevoluteJoint);

    class_<ParticleSystem>("ParticleSystem")
        .smart_ptr<ParticleSystemPtr>("ParticleSystemPtr")
        .function("reserve", optional_override([](ParticleSystem& s, double count) { s.reserve(Wasm::Count(count)); }))
        .function("addParticle", &ParticleSystem::addParticle)
        .function("removeParticle", optional_override([](ParticleSystem& s, double index) { s.removeParticle(Wasm::Index(index, s.size())); }))
        .function("applyForce", optional_override([](ParticleSystem& s, double index, Vector2 force) { s.applyForce(Wasm::Index(index, s.size()), force); }))
        .function("clear", &ParticleSystem::clear)
        .function("step", &ParticleSystem::step)
        .function("setUniformAcceleration", &ParticleSystem::setUniformAcceleration)
        .function("getUniformAcceleration", &ParticleSystem::getUniformAcceleration)
        .function("size", &ParticleSystem::size)
        .function("empty", &ParticleSystem::empty)
        .function("getParticlePosition", optional_override([](
            const ParticleSystem& system,
            double index
        ) {
            return system.getParticles().at(Wasm::Index(index, system.size())).position;
        }))
        .function("getParticleVelocity", optional_override([](
            const ParticleSystem& system,
            double index
        ) {
            return system.getParticles().at(Wasm::Index(index, system.size())).velocity;
        }));

    function("createParticleSystem", &CreateParticleSystem);

    class_<Engine> engineClass("Engine");
    engineClass
        .smart_ptr_constructor("shared_ptr<Engine>", &Wasm::CreateEngine)
        .function("step", &Engine::step)
        .function("stepFixed", &Engine::stepFixed)
        .function("advance", &Engine::advance)
        .function("resetTiming", &Engine::resetTiming)
        .function("getAccumulatedTime", &Engine::getAccumulatedTime)
        .function("getTotalStepCount", &Engine::getTotalStepCount)
        .function("setSimulationConfig", &SetSimulationConfig)
        .function("getSimulationConfig", &GetSimulationConfig)
        .function("getLastStepStatistics", &Engine::getLastStepStatistics)
        .function("addBody", &Engine::addBody)
        .function("removeBody", &Engine::removeBody)
        .function("clearBodies", &Engine::clearBodies)
        .function("addJoint", &Engine::addJoint)
        .function("removeJoint", &Engine::removeJoint)
        .function("getBodyCount", optional_override([](const Engine& e) { return e.getBodies().size(); }))
        .function("getBody", optional_override([](const Engine& e, double index) {
            return e.getBodies()[Wasm::Index(index, e.getBodies().size())];
        }))
        .function("exportJson", &Engine::exportJson)
        .function("exportCsv", &Engine::exportCsv)
        .function("addParticleSystem", &Engine::addParticleSystem)
        .function("removeParticleSystem", &Engine::removeParticleSystem)
        .function("getMaterial", &Engine::getMaterial);
    Wasm::AddCollisionEventMethods(engineClass);
}
