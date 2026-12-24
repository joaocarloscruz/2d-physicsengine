#pragma once
#include "joints.h"

namespace PhysicsEngine {
// Holds body B at an offset and angle relative to body A with a limited force
// and torque: a character or door that moves to a target but can be blocked,
// a lift that stalls under load. With correction 0 it has no target and only
// resists relative motion: friction with the floor in a top-down game, where
// A is a static body.
class MotorJoint final : public IJoint {
public:
    // Starts holding the bodies as they are placed now.
    MotorJoint(RigidBodyPtr a, RigidBodyPtr b, float maxForce, float maxTorque, float correction = 0.3f);
    // Position of B's centre in A's frame, and B's angle minus A's.
    void setLinearOffset(Vector2 offset);
    Vector2 getLinearOffset() const { return offset; }
    void setAngularOffset(float angle);
    float getAngularOffset() const { return angle; }
    void setMaxForce(float force);
    float getMaxForce() const { return maxForce; }
    void setMaxTorque(float torque);
    float getMaxTorque() const { return maxTorque; }
    // Share of the error to remove per step, in [0, 1].
    void setCorrection(float factor);
    float getCorrection() const { return correction; }
protected:
    void prepareStep(float deltaTime) override;
    void warmStart(float factor) override;
    void solveVelocity() override;
    bool solvePosition(float tolerance, float maxCorrection) override;
    Reaction reactionImpulse() const override { return {{impulseX, impulseY}, angularImpulse}; }
    std::vector<double*> solverValues() override { return {&impulseX, &impulseY, &angularImpulse}; }
private:
    Vector2 offset;
    float angle, maxForce, maxTorque, correction;
    float stepDuration = 0;
    double impulseX = 0, impulseY = 0, angularImpulse = 0; // on B
};
}
