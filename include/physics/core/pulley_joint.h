#pragma once
#include "joints.h"

namespace PhysicsEngine {
// A rope over two fixed pulleys: one end holds body A below (or beside)
// groundA, the other holds body B by groundB. The rope only pulls: the length
// on A's side plus `ratio` times the length on B's side never exceeds its
// value at construction, and a lifted end leaves it slack. A ratio of 2 is a
// block and tackle, B moving half as far as A with twice the force.
// Bodies that hang from it still collide with each other.
class PulleyJoint final : public IJoint {
public:
    PulleyJoint(RigidBodyPtr a, RigidBodyPtr b, Vector2 groundA, Vector2 groundB,
        Vector2 localAnchorA = {}, Vector2 localAnchorB = {}, float ratio = 1.0f);
    Vector2 getGroundA() const { return groundA; }
    Vector2 getGroundB() const { return groundB; }
    float getRatio() const { return ratio; }
    double getLengthA() const;
    double getLengthB() const;
    double getTotalLength() const { return total; }
    // Rope tension on A in the last step (N); B feels ratio times as much.
    double getTension() const;
protected:
    void prepareStep(float deltaTime) override;
    void warmStart(float factor) override;
    void solveVelocity() override;
    bool solvePosition(float tolerance, float maxCorrection) override;
    Reaction reactionImpulse() const override;
    std::vector<double*> solverValues() override { return {&impulse}; }
private:
    Vector2 groundA, groundB;
    float ratio;
    double total = 0, impulse = 0;
    float stepDuration = 0;
};
}
