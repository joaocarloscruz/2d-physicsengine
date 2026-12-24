#pragma once
#include "joints.h"

namespace PhysicsEngine {
// Meshes the rotation of two bodies, usually wheels that each turn on their
// own RevoluteJoint: turn(A) + ratio * turn(B) = 0, counted from
// construction over any number of revolutions. ratio is radius(B)/radius(A)
// for outer gears, which turn opposite ways; a negative ratio is a belt or a
// chain, turning both the same way. It only acts on rotation.
class GearJoint final : public IJoint {
public:
    GearJoint(RigidBodyPtr a, RigidBodyPtr b, float ratio);
    float getRatio() const { return ratio; }
    // Radians the gears are out of mesh by.
    double getError() const;
protected:
    void prepareStep(float deltaTime) override;
    void warmStart(float factor) override;
    void solveVelocity() override;
    bool solvePosition(float tolerance, float maxCorrection) override;
    Reaction reactionImpulse() const override { return {{}, ratio * impulse}; }
    std::vector<double*> solverValues() override { return {&impulse, &phase, &lastA, &lastB}; }
private:
    float ratio;
    double impulse = 0; // torque impulse on A
    double phase = 0, lastA = 0, lastB = 0; // error at the last angles read
};
}
