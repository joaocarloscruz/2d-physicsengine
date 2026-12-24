#include "physics/core/gear_joint.h"
#include "joint_solver_math.h"
#include <algorithm>
#include <utility>

namespace PhysicsEngine {
using namespace Detail::JointMath;
GearJoint::GearJoint(RigidBodyPtr a, RigidBodyPtr b, float ratio)
    : IJoint(std::move(a), std::move(b), {}, {}), ratio(ratio) {
    if (!std::isfinite(ratio) || ratio == 0) throw std::invalid_argument("Gear ratio must be finite and nonzero.");
    lastA = this->a->orientation;
    lastB = this->b->orientation;
    collideConnected = true;
}
double GearJoint::getError() const {
    ValidateBody(*a);
    ValidateBody(*b);
    // Orientations wrap; a step turns each body by less than half a circle.
    return phase + std::remainder(a->orientation - lastA, 2 * Pi) + ratio * std::remainder(b->orientation - lastB, 2 * Pi);
}
void GearJoint::prepareStep(float deltaTime) {
    IJoint::prepareStep(deltaTime);
    phase = Checked(getError());
    lastA = a->orientation;
    lastB = b->orientation;
    if (deltaTime <= 0) impulse = 0;
}
void GearJoint::warmStart(float factor) {
    impulse *= factor;
    if (impulse != 0) ApplyGeneral(*a, *b, {}, -impulse, ratio * impulse, false);
}
void GearJoint::solveVelocity() {
    const double inverse = double(a->inverseInertia) + double(ratio) * ratio * b->inverseInertia;
    if (inverse <= 0) return;
    const double lambda = -(a->angularVelocity + double(ratio) * b->angularVelocity) / inverse;
    ApplyGeneral(*a, *b, {}, -lambda, ratio * lambda, false);
    impulse = Checked(impulse + lambda);
}
bool GearJoint::solvePosition(float tolerance, float maxCorrection) {
    ValidateCorrection(tolerance, maxCorrection);
    const double inverse = double(a->inverseInertia) + double(ratio) * ratio * b->inverseInertia;
    if (inverse <= 0) return true;
    const double error = getError();
    const double lambda = -std::clamp(error, -MaxAngularCorrection, MaxAngularCorrection) / inverse;
    ApplyGeneral(*a, *b, {}, -lambda, ratio * lambda, true);
    return std::abs(error) <= AngularTolerance;
}
}
