#include "physics/core/pulley_joint.h"
#include "joint_solver_math.h"
#include <algorithm>
#include <utility>

namespace PhysicsEngine {
using namespace Detail::JointMath;
namespace {
struct Rope {
    D2 ra, rb, ua, ub; // levers, and unit directions from pulley to anchor
    double lengthA, lengthB, mass;
    Rope(const RigidBody &a, const RigidBody &b, Vector2 la, Vector2 lb, Vector2 ga, Vector2 gb, double ratio) {
        const Frame f(a, b, la, lb);
        ra = f.ra;
        rb = f.rb;
        const D2 da = Double(a.position) + ra - Double(ga), db = Double(b.position) + rb - Double(gb);
        lengthA = std::hypot(da.x, da.y);
        lengthB = std::hypot(db.x, db.y);
        // An anchor at its pulley has no direction to pull in.
        ua = lengthA > 1e-6 ? da * (1 / lengthA) : D2{};
        ub = lengthB > 1e-6 ? db * (1 / lengthB) : D2{};
        const double ca = ra.cross(ua), cb = rb.cross(ub);
        const double inverse = (lengthA > 1e-6 ? a.inverseMass + a.inverseInertia * ca * ca : 0)
            + ratio * ratio * (lengthB > 1e-6 ? b.inverseMass + b.inverseInertia * cb * cb : 0);
        mass = inverse > 0 ? 1 / inverse : 0;
    }
};
// Tension impulse j pulls A towards its pulley, and ratio * j does B.
void Pull(RigidBody &a, RigidBody &b, const Rope &r, double ratio, double j, bool position) {
    const D2 pa = r.ua * -j, pb = r.ub * (-ratio * j);
    struct End { RigidBody &body; D2 p; double turn; } ends[] = {{a, pa, r.ra.cross(pa)}, {b, pb, r.rb.cross(pb)}};
    Vector2 linear[2];
    float angular[2];
    for (int i = 0; i < 2; ++i) {
        const RigidBody &body = ends[i].body;
        const Vector2 from = position ? body.position : body.velocity;
        linear[i] = {CheckedFloat(from.x + ends[i].p.x * body.inverseMass), CheckedFloat(from.y + ends[i].p.y * body.inverseMass)};
        angular[i] = CheckedFloat((position ? body.orientation : body.angularVelocity) + body.inverseInertia * ends[i].turn);
    }
    for (int i = 0; i < 2; ++i) {
        RigidBody &body = ends[i].body;
        if (body.IsStatic()) continue;
        (position ? body.position : body.velocity) = linear[i];
        (position ? body.orientation : body.angularVelocity) = angular[i];
    }
}
}
PulleyJoint::PulleyJoint(RigidBodyPtr a, RigidBodyPtr b, Vector2 ga, Vector2 gb, Vector2 la, Vector2 lb, float ratio)
    : IJoint(std::move(a), std::move(b), la, lb), groundA(ga), groundB(gb), ratio(ratio) {
    if (!Finite(ga) || !Finite(gb)) throw std::invalid_argument("Pulley positions must be finite.");
    if (!std::isfinite(ratio) || ratio <= 0) throw std::invalid_argument("Pulley ratio must be positive and finite.");
    total = Checked(getLengthA() + ratio * getLengthB());
    if (total <= 0) throw std::invalid_argument("A pulley joint needs a rope of some length.");
    collideConnected = true;
}
double PulleyJoint::getLengthA() const { return Rope(*a, *b, localA, localB, groundA, groundB, ratio).lengthA; }
double PulleyJoint::getLengthB() const { return Rope(*a, *b, localA, localB, groundA, groundB, ratio).lengthB; }
double PulleyJoint::getTension() const { return stepDuration > 0 ? impulse / stepDuration : 0; }
void PulleyJoint::prepareStep(float deltaTime) {
    IJoint::prepareStep(deltaTime);
    stepDuration = deltaTime;
    if (deltaTime <= 0) impulse = 0;
}
void PulleyJoint::warmStart(float factor) {
    impulse *= factor;
    if (impulse != 0) Pull(*a, *b, Rope(*a, *b, localA, localB, groundA, groundB, ratio), ratio, impulse, false);
}
void PulleyJoint::solveVelocity() {
    const Rope r(*a, *b, localA, localB, groundA, groundB, ratio);
    if (r.mass == 0) return;
    const double rate = r.ua.dot(PointVelocity(*a, r.ra)) + ratio * r.ub.dot(PointVelocity(*b, r.rb));
    // Slack rope may run out over this step, no further.
    const double slack = std::max(total - r.lengthA - ratio * r.lengthB, 0.0);
    const double allowed = stepDuration > 0 ? slack / stepDuration : 0;
    const double next = std::max(Checked(impulse + r.mass * (rate - allowed)), 0.0);
    Pull(*a, *b, r, ratio, next - impulse, false);
    impulse = next;
}
bool PulleyJoint::solvePosition(float tolerance, float maxCorrection) {
    ValidateCorrection(tolerance, maxCorrection);
    const Rope r(*a, *b, localA, localB, groundA, groundB, ratio);
    const double error = r.lengthA + ratio * r.lengthB - total;
    if (r.mass == 0 || error <= 0) return true;
    Pull(*a, *b, r, ratio, r.mass * std::min(error, double(maxCorrection)), true);
    return error <= tolerance;
}
IJoint::Reaction PulleyJoint::reactionImpulse() const {
    const Rope r(*a, *b, localA, localB, groundA, groundB, ratio);
    return {{r.ub.x * -ratio * impulse, r.ub.y * -ratio * impulse}, 0};
}
}
