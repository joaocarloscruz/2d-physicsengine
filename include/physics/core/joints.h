#pragma once
#include "rigidbody.h"
#include "types.h"
#include <limits>
#include <vector>

namespace PhysicsEngine {
class IJoint {
public:
    virtual ~IJoint() = default;
    const RigidBodyPtr& getBodyA() const { return a; }
    const RigidBodyPtr& getBodyB() const { return b; }
    Vector2 getAnchorA() const;
    Vector2 getAnchorB() const;
    // Whether the two joined bodies still collide with each other. Off by
    // default: neighbors in a chain or ragdoll overlap at their shared anchor,
    // and those contacts would fight the joint.
    void setCollideConnected(bool enabled);
    bool getCollideConnected() const { return collideConnected; }
    // What the joint did to body B in the last step, as a force (N) and a
    // torque (N m) in the world frame; A felt the opposite.
    Vector2 getReactionForce() const;
    float getReactionTorque() const;
    // The world removes the joint after a step in which its reaction force or
    // torque passed these, and tells its listeners (onJointBreak). Infinite,
    // the default, never breaks.
    void setBreakLimits(float maxForce, float maxTorque = std::numeric_limits<float>::infinity());
    float getBreakForce() const { return breakForce; }
    float getBreakTorque() const { return breakTorque; }
    // The solver's memory between steps, for World::saveState.
    struct SolverState { std::vector<double> values; int substeps = 1; float duration = 0; };
protected:
    friend class World;
    IJoint(RigidBodyPtr a, RigidBodyPtr b, Vector2 localAnchorA, Vector2 localAnchorB);
    virtual void prepareStep(float deltaTime);
    // Impulse of the last solve on B at its anchor, and about it.
    struct Reaction { struct { double x = 0, y = 0; } linear; double angular = 0; };
    virtual Reaction reactionImpulse() const { return {}; }
    // Everything the next step's solve reads from the last one.
    virtual std::vector<double*> solverValues() { return {}; }
    SolverState saveSolverState();
    void restoreSolverState(const SolverState& state);
    virtual bool preventsSleeping() const { return false; }
    // Reapplies the previous step's accumulated impulses, scaled by factor,
    // before the velocity iterations. Without it every step rebuilds the
    // load a joint carries from zero and the iterations never catch up.
    virtual void warmStart(float factor) { (void)factor; }
    virtual void solveVelocity() = 0;
    virtual bool solvePosition(float tolerance, float maxCorrection) = 0;
    // Soft substep solve (SimulationConfig::enableJointSubsteps). Box2D v3's
    // soft row: lambda = -massScale * M * (Cdot + biasRate * C)
    // - impulseScale * accumulated.
    struct SubstepSoftness {
        double biasRate = 0, massScale = 1, impulseScale = 0;
    };
    virtual bool supportsSubsteps() const { return false; }
    // Puts the accumulated impulses on the scale of `substeps` solves per
    // step (1 is the rigid single solve) and, when substepping, makes the
    // motor caps, springs and stops use the substep duration.
    void matchSubsteps(int substeps, float substepDuration);
    // With useBias, soft rows toward the position error at the current poses;
    // without, the rigid relax (no push toward the error).
    virtual void solveSubstep(const SubstepSoftness &softness, bool useBias) {
        (void)softness;
        (void)useBias;
        solveVelocity();
    }
    // Position projection after a substepped step: separation within the
    // allowance is left to the soft rows.
    virtual bool solveSubstepPosition(float allowance, float tolerance, float maxCorrection) {
        (void)allowance;
        return solvePosition(tolerance, maxCorrection);
    }
    // RATTLE step for a group of joints that touches nothing: a half step of
    // the loads, impulses along the start pose's constraint directions that
    // put the end-of-step pose on the constraint (the drift), then the other
    // half of the loads and a velocity solve at the end pose (the kick). It is
    // symmetric in time and symplectic, so swinging bodies neither gain nor
    // lose energy over time, which the single solve does. False when the step
    // is too coarse for this joint or a row (motor, stop) needs that solve.
    virtual bool supportsSwing() const { return false; }
    virtual void warmStartDrift(float factor) { (void)factor; }
    virtual void solveDrift() {}
    virtual void warmStartKick(float factor) { warmStart(factor); }
    virtual void solveKick() { solveVelocity(); }
    virtual void finishSwing() {} // back to one impulse per step
    virtual void scaleImpulses(double factor) { (void)factor; }
    virtual void setSubstepDuration(float duration) { (void)duration; }
    RigidBodyPtr a, b;
    Vector2 localA, localB;
    bool collideConnected = false;
    int impulseSubsteps = 1;
    float reactionDuration = 0;
    float breakForce = std::numeric_limits<float>::infinity(), breakTorque = std::numeric_limits<float>::infinity();
    struct Motion { Vector2 velocityA, velocityB; double angularA = 0, angularB = 0; };
    Motion startMotion; // velocities at prepareStep, before the step's loads
};
using JointPtr = std::shared_ptr<IJoint>;

class DistanceJoint final : public IJoint {
public:
    DistanceJoint(RigidBodyPtr a, RigidBodyPtr b, float length,
        Vector2 localAnchorA = {}, Vector2 localAnchorB = {});
    float getLength() const { return length; }
    // Optional spring toward `length`: frequency in Hz (0, the default, keeps
    // the joint rigid) and damping ratio >= 0, on the axial effective mass.
    void setSpring(float frequency, float dampingRatio);
    float getSpringFrequency() const { return springFrequency; }
    float getSpringDampingRatio() const { return springDamping; }
    // Optional hard stops: 0 <= minLength <= length <= maxLength, finite.
    // With minLength < maxLength the distance is free between the stops (a
    // rope when minLength is 0) unless a spring is set. The default range
    // [length, length] keeps the rigid joint.
    void setLengthRange(float minLength, float maxLength);
    float getMinLength() const { return minLength; }
    float getMaxLength() const { return maxLength; }
    // Current anchor separation.
    double getCurrentLength() const;
protected:
    void prepareStep(float deltaTime) override;
    void warmStart(float factor) override;
    void solveVelocity() override;
    bool solvePosition(float tolerance, float maxCorrection) override;
    bool supportsSubsteps() const override { return true; }
    void solveSubstep(const SubstepSoftness &softness, bool useBias) override;
    void scaleImpulses(double factor) override;
    void setSubstepDuration(float duration) override { stepDuration = duration; }
    bool solveSubstepPosition(float allowance, float tolerance, float maxCorrection) override;
    bool supportsSwing() const override;
    void warmStartDrift(float factor) override;
    void solveDrift() override;
    void warmStartKick(float factor) override;
    void solveKick() override;
    void finishSwing() override;
    Reaction reactionImpulse() const override;
    std::vector<double*> solverValues() override {
        return {&impulse, &driftImpulse, &startSpeed, &springImpulse, &lowerImpulse, &upperImpulse, &warmStartable};
    }
private:
    bool projectPosition(float tolerance, float maxCorrection, float allowance);
    bool rigid() const { return springFrequency == 0 && minLength == maxLength; }
    float length;
    double warmStartable = 0; // 1 once there is an impulse to start from
    double impulse = 0; // along the A-to-B anchor direction
    double driftImpulse = 0; // first half of a RATTLE step
    double startSpeed = 0;   // anchor speed before the step's loads
    float springFrequency = 0, springDamping = 0;
    float minLength, maxLength;
    float stepDuration = 0;
    // Spring and stop accumulators along the A-to-B direction (lower pushes
    // apart, upper pulls together); used only when the joint is not rigid.
    double springImpulse = 0, lowerImpulse = 0, upperImpulse = 0;
};

class RevoluteJoint final : public IJoint {
public:
    RevoluteJoint(RigidBodyPtr a, RigidBodyPtr b,
        Vector2 localAnchorA = {}, Vector2 localAnchorB = {});
    // Speed is body B relative to A in radians/second; torque is non-negative.
    void setMotor(bool enabled, float speed, float maxTorque);
    bool isMotorEnabled() const { return motorEnabled; }
    float getMotorSpeed() const { return motorSpeed; }
    float getMaxMotorTorque() const { return maxMotorTorque; }
    double getMotorTorque() const;
    // Limits use the principal relative angle from the construction pose.
    void setLimits(bool enabled, float lowerAngle, float upperAngle);
    bool areLimitsEnabled() const { return limitsEnabled; }
    float getLowerLimit() const { return lowerLimit; }
    float getUpperLimit() const { return upperLimit; }
    double getAngle() const;
protected:
    void prepareStep(float deltaTime) override;
    bool preventsSleeping() const override;
    void warmStart(float factor) override;
    void solveVelocity() override;
    bool solvePosition(float tolerance, float maxCorrection) override;
    bool supportsSubsteps() const override { return true; }
    void solveSubstep(const SubstepSoftness &softness, bool useBias) override;
    void scaleImpulses(double factor) override;
    void setSubstepDuration(float duration) override { stepDuration = duration; }
    bool solveSubstepPosition(float allowance, float tolerance, float maxCorrection) override;
    bool supportsSwing() const override;
    void warmStartDrift(float factor) override;
    void solveDrift() override;
    void warmStartKick(float factor) override;
    void finishSwing() override;
    Reaction reactionImpulse() const override;
    std::vector<double*> solverValues() override {
        return {&motorImpulse, &lowerImpulse, &upperImpulse, &lockImpulse, &pointImpulseX, &pointImpulseY,
                &driftImpulseX, &driftImpulseY};
    }
private:
    bool projectPosition(float tolerance, float maxCorrection, float allowance);
    bool motorEnabled = false;
    float motorSpeed = 0;
    float maxMotorTorque = 0;
    float stepDuration = 0;
    double motorImpulse = 0;
    double referenceAngle = 0;
    bool limitsEnabled = false;
    float lowerLimit = 0;
    float upperLimit = 0;
    double lowerImpulse = 0;
    double upperImpulse = 0;
    double lockImpulse = 0;                      // equal limits: angular row
    double pointImpulseX = 0, pointImpulseY = 0; // on B at the anchor
    double driftImpulseX = 0, driftImpulseY = 0; // first half of a RATTLE step
};
}
