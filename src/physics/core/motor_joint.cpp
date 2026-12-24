#include "physics/core/motor_joint.h"
#include "joint_solver_math.h"
#include <algorithm>
#include <utility>

namespace PhysicsEngine {
using namespace Detail::JointMath;
namespace {
void ValidateLimit(float value) {
    if (!std::isfinite(value) || value < 0)
        throw std::invalid_argument("Motor joint force and torque must be finite and non-negative.");
}
void ValidateFactor(float value) {
    if (!std::isfinite(value) || value < 0 || value > 1)
        throw std::invalid_argument("Motor joint correction must be between 0 and 1.");
}
}
MotorJoint::MotorJoint(RigidBodyPtr a, RigidBodyPtr b, float maxForce, float maxTorque, float correction)
    : IJoint(std::move(a), std::move(b), {}, {}), maxForce(maxForce), maxTorque(maxTorque), correction(correction) {
    ValidateLimit(maxForce);
    ValidateLimit(maxTorque);
    ValidateFactor(correction);
    offset = this->a->GetLocalPoint(this->b->position);
    angle = static_cast<float>(std::remainder(double(this->b->orientation) - this->a->orientation, 2 * Pi));
    collideConnected = true;
}
void MotorJoint::setLinearOffset(Vector2 next) {
    if (!Finite(next)) throw std::invalid_argument("Motor joint offset must be finite.");
    if (next == offset) return;
    offset = next;
    a->Wake();
    b->Wake();
}
void MotorJoint::setAngularOffset(float next) {
    if (!std::isfinite(next)) throw std::invalid_argument("Motor joint offset must be finite.");
    if (next == angle) return;
    angle = next;
    a->Wake();
    b->Wake();
}
void MotorJoint::setMaxForce(float force) {
    ValidateLimit(force);
    if (force == maxForce) return;
    maxForce = force;
    a->Wake();
    b->Wake();
}
void MotorJoint::setMaxTorque(float torque) {
    ValidateLimit(torque);
    if (torque == maxTorque) return;
    maxTorque = torque;
    a->Wake();
    b->Wake();
}
void MotorJoint::setCorrection(float factor) {
    ValidateFactor(factor);
    if (factor == correction) return;
    correction = factor;
    a->Wake();
    b->Wake();
}
void MotorJoint::prepareStep(float deltaTime) {
    IJoint::prepareStep(deltaTime);
    stepDuration = deltaTime;
    if (deltaTime <= 0) impulseX = impulseY = angularImpulse = 0;
}
void MotorJoint::warmStart(float factor) {
    // The caps apply to what is carried over too.
    const double cap = double(maxForce) * stepDuration, length = std::hypot(impulseX, impulseY) * factor;
    const double scale = length > cap ? cap / length * factor : factor;
    impulseX *= scale;
    impulseY *= scale;
    const double turn = double(maxTorque) * stepDuration;
    angularImpulse = std::clamp(angularImpulse * factor, -turn, turn);
    if (impulseX == 0 && impulseY == 0 && angularImpulse == 0) return;
    ApplyPoint(*a, *b, Frame(*a, *b, offset, {}), {impulseX, impulseY}, angularImpulse, false);
}
void MotorJoint::solveVelocity() {
    if (stepDuration <= 0) return;
    const double h = stepDuration, pull = correction / h;
    const double k = double(a->inverseInertia) + b->inverseInertia;
    if (k > 0) {
        const double error = std::remainder(double(b->orientation) - a->orientation - angle, 2 * Pi);
        const double rate = double(b->angularVelocity) - a->angularVelocity + pull * error, cap = double(maxTorque) * h;
        const double next = std::clamp(Checked(angularImpulse - rate / k), -cap, cap), change = next - angularImpulse;
        ApplyGeneral(*a, *b, {}, change, change, false);
        angularImpulse = next;
    }
    // B's centre against the point of A at the offset.
    const Frame f(*a, *b, offset, {});
    const D2 rate = RelativeVelocity(*a, *b, f) + f.delta * pull;
    const D2 lambda = SolvePointMass(*a, *b, f.ra, f.rb, rate * -1);
    D2 next{Checked(impulseX + lambda.x), Checked(impulseY + lambda.y)};
    const double cap = double(maxForce) * h, length = std::hypot(next.x, next.y);
    if (length > cap) next = next * (cap / length);
    ApplyPoint(*a, *b, f, {next.x - impulseX, next.y - impulseY}, 0, false);
    impulseX = next.x;
    impulseY = next.y;
}
bool MotorJoint::solvePosition(float tolerance, float maxCorrection) {
    ValidateCorrection(tolerance, maxCorrection);
    return true; // the velocity row removes the error, within its force
}
}
