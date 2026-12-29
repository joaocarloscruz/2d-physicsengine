#include "physics/core/joints.h"
#include "joint_solver_math.h"
#include "trig_cache.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace PhysicsEngine {
namespace {
constexpr double Pi = 3.14159265358979323846;
constexpr double AngularTolerance = 0.005;
constexpr double MaxAngularCorrection = 0.2;
struct D2 {
    double x = 0, y = 0;
    D2 operator+(D2 v) const { return {x + v.x, y + v.y}; }
    D2 operator-(D2 v) const { return {x - v.x, y - v.y}; }
    D2 operator*(double s) const { return {x * s, y * s}; }
    double dot(D2 v) const { return x * v.x + y * v.y; }
    double cross(D2 v) const { return x * v.y - y * v.x; }
};
D2 Double(Vector2 v) {
    return {v.x, v.y};
}
double Checked(double value) {
    if (!std::isfinite(value))
        throw std::overflow_error("Joint arithmetic is not finite.");
    return value;
}
float CheckedFloat(double value) {
    if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
        throw std::overflow_error("Joint state is not representable.");
    return static_cast<float>(value);
}
Vector2 CheckedVector(D2 v) {
    return {CheckedFloat(v.x), CheckedFloat(v.y)};
}
void Validate(const RigidBody &body) {
    // False for NaN and infinities. Joints validate in every solver iteration,
    // so the eight tests share one branch.
    const auto finite = [](float value) { return std::abs(value) <= std::numeric_limits<float>::max(); };
    if (!(finite(body.position.x) & finite(body.position.y) & finite(body.orientation) &
          finite(body.velocity.x) & finite(body.velocity.y) & finite(body.angularVelocity) &
          finite(body.inverseMass) & finite(body.inverseInertia)))
        throw std::invalid_argument("Joint requires finite body state.");
    if (body.IsStatic() ? body.inverseMass != 0 || body.inverseInertia != 0
                        : body.inverseMass <= 0 || body.inverseInertia < 0 ||
                              (body.inverseInertia == 0 && !body.HasFixedRotation()))
        throw std::invalid_argument(
            "Joint requires zero static or positive dynamic inverse properties.");
}
void ValidateCorrection(float tolerance, float maximum) {
    if (!std::isfinite(tolerance) || tolerance < 0 || !std::isfinite(maximum) || maximum < 0)
        throw std::invalid_argument("Joint correction bounds must be finite and non-negative.");
}
D2 Rotate(Vector2 v, double angle, Detail::TrigEntry *table = Detail::TrigTable()) {
    const Detail::CosSin rotation = Detail::CachedCosSin(angle, table);
    const double c = rotation.cosine, s = rotation.sine;
    return {c * v.x - s * v.y, s * v.x + c * v.y};
}
struct Geometry {
    D2 ra, rb, delta;
    Geometry(const RigidBody &a, const RigidBody &b, Vector2 la, Vector2 lb) {
        Validate(a);
        Validate(b);
        Detail::TrigEntry *const table = Detail::TrigTable();
        ra = Rotate(la, a.orientation, table);
        rb = Rotate(lb, b.orientation, table);
        delta = (Double(b.position) - Double(a.position)) + (rb - ra);
    }
};
D2 PointVelocity(const RigidBody &b, D2 r) {
    return Double(b.velocity) + D2{-r.y, r.x} * b.angularVelocity;
}
D2 Turn(D2 r, double angle) {
    const double c = std::cos(angle), s = std::sin(angle);
    return {r.x * c - r.y * s, r.x * s + r.y * c};
}
D2 Turning(D2 r, double rate) { return D2{-r.y, r.x} * rate; }
// Lever arms and anchor separation after moving with the current velocities
// for h, without changing the poses.
struct EndGeometry {
    D2 ra, rb, delta;
    EndGeometry(const Geometry &g, const RigidBody &a, const RigidBody &b, double h) {
        ra = Turn(g.ra, h * a.angularVelocity);
        rb = Turn(g.rb, h * b.angularVelocity);
        delta = g.delta + (Double(b.velocity) - Double(a.velocity)) * h + (rb - g.rb) - (ra - g.ra);
    }
};
// A RATTLE step needs the constraint directions to turn by well under a
// quarter circle.
constexpr double MaxSwingTurn = 0.75;
bool TurnsSlowly(const RigidBody &a, const RigidBody &b, double h) {
    return h * std::max(std::abs(a.angularVelocity), std::abs(b.angularVelocity)) <= MaxSwingTurn;
}
D2 Direction(D2 d) {
    const double length = std::hypot(d.x, d.y);
    return length != 0 ? d * (1 / length) : D2{1, 0};
}
struct Proposal {
    Vector2 linear;
    float angular;
};
struct AngularChange {
    double a = 0, b = 0;
    bool absolute = false;
};
Proposal Propose(const RigidBody &b, D2 r, D2 impulse, double angularImpulse, bool position,
                 const double *angularChange, bool absoluteAngular = false) {
    const Vector2 linear = position ? b.position : b.velocity;
    const float angular = position ? b.orientation : b.angularVelocity;
    if (b.IsStatic())
        return {linear, angular};
    return {CheckedVector(Double(linear) + impulse * b.inverseMass),
            CheckedFloat(angularChange && absoluteAngular
                             ? *angularChange
                             : double(angular) +
                                   (angularChange
                                        ? *angularChange
                                        : b.inverseInertia * (r.cross(impulse) + angularImpulse)))};
}
void Apply(RigidBody &a, RigidBody &b, D2 ra, D2 rb, D2 impulse, bool position,
           double angularImpulse = 0, const AngularChange *change = nullptr) {
    // Every caller has just built the pair's Geometry, which validates both
    // bodies; since then they changed only through the checked updates below.
    Checked(impulse.x);
    Checked(impulse.y);
    Checked(angularImpulse);
    const auto pa = Propose(a, ra, impulse * -1, -angularImpulse, position,
                            change ? &change->a : nullptr, change && change->absolute);
    const auto pb =
        Propose(b, rb, impulse, angularImpulse, position, change ? &change->b : nullptr,
                change && change->absolute);
    // Publish neither endpoint until both complete linear/angular proposals pass.
    if (!a.IsStatic()) {
        if (position) {
            a.position = pa.linear;
            a.orientation = pa.angular;
        } else {
            a.velocity = pa.linear;
            a.angularVelocity = pa.angular;
        }
    }
    if (!b.IsStatic()) {
        if (position) {
            b.position = pb.linear;
            b.orientation = pb.angular;
        } else {
            b.velocity = pb.linear;
            b.angularVelocity = pb.angular;
        }
    }
}
double InverseEffectiveMass(const RigidBody &a, const RigidBody &b, D2 ra, D2 rb, D2 n) {
    const double ca = ra.cross(n), cb = rb.cross(n);
    return Checked(double(a.inverseMass) + b.inverseMass + a.inverseInertia * ca * ca +
                   b.inverseInertia * cb * cb);
}
D2 SolvePointMass(const RigidBody &a, const RigidBody &b, D2 ra, D2 rb, D2 rhs) {
    const double m = double(a.inverseMass) + b.inverseMass;
    const double ia = a.inverseInertia, ib = b.inverseInertia;
    // Expand the determinant into positive mass/lever terms. Subtracting k12²
    // from k11*k22 loses the translational term for nearly parallel long levers.
    const double cross = ra.cross(rb);
    const double determinant =
        Checked(m * (m + ia * ra.dot(ra) + ib * rb.dot(rb)) + ia * ib * cross * cross);
    if (determinant <= 0)
        throw std::overflow_error("Joint point mass is singular.");
    const D2 numerator = rhs * m + ra * (ia * ra.dot(rhs)) + rb * (ib * rb.dot(rhs));
    return {Checked(numerator.x / determinant), Checked(numerator.y / determinant)};
}
struct HingeImpulse {
    D2 linear;
    double angular;
    AngularChange change;
};
HingeImpulse SolveHingeMass(const RigidBody &a, const RigidBody &b, D2 ra, D2 rb, D2 rhs,
                            double angularRhs) {
    const double ia = a.inverseInertia, ib = b.inverseInertia;
    const double k33 = ia + ib;
    if (k33 <= 0)
        return {SolvePointMass(a, b, ra, rb, rhs), 0};
    const double m = static_cast<double>(a.inverseMass) + b.inverseMass;
    const double k13 = -ia * ra.y - ib * rb.y, k23 = ia * ra.x + ib * rb.x;
    // Schur complement of the angular row. This avoids slow alternating
    // corrections when the lever arm is much longer than the body's radius.
    const double weight = ia * ib / k33;
    const double dx = static_cast<double>(ra.x) - rb.x, dy = static_cast<double>(ra.y) - rb.y;
    const double x = rhs.x - k13 * angularRhs / k33, y = rhs.y - k23 * angularRhs / k33;
    const double determinant = Checked(m * (m + weight * (dx * dx + dy * dy)));
    if (determinant <= 0)
        throw std::overflow_error("Joint hinge mass is singular.");
    const double projection = dx * x + dy * y;
    const double px = Checked((m * x + weight * dx * projection) / determinant);
    const double py = Checked((m * y + weight * dy * projection) / determinant);
    const double difference = D2{dx, dy}.cross({px, py});
    // Substitute the angular row before publication. Adding r×p to the huge
    // opposing angular impulse can otherwise erase a small net angular change.
    return {{px, py},
            Checked((angularRhs - k13 * px - k23 * py) / k33),
            {-ia * angularRhs / k33 - weight * difference,
             ib * angularRhs / k33 - weight * difference}};
}
HingeImpulse SolveHingeVelocity(const RigidBody &a, const RigidBody &b, D2 ra, D2 rb,
                                double target) {
    const double m = double(a.inverseMass) + b.inverseMass, ia = a.inverseInertia,
                 ib = b.inverseInertia, angularMass = ia + ib, weight = ia * ib / angularMass;
    const D2 d = ra - rb, dv = Double(b.velocity) - Double(a.velocity), base = dv * -1;
    const D2 lever = rb + d * (ia / angularMass);
    const double shared = (ib * a.angularVelocity + ia * b.angularVelocity) / angularMass;
    const D2 jd{-d.y, d.x}, jl{-lever.y, lever.x};
    const double determinant = Checked(m * (m + weight * d.dot(d)));
    if (determinant <= 0)
        throw std::overflow_error("Joint hinge mass is singular.");
    // Reduced RHS is -dv + J*d*shared - J*lever*target. Keep J*d
    // separate through the adjugate: d dot J*d is identically zero.
    const D2 numerator = base * m + d * (weight * d.dot(base)) + jd * (m * shared) -
                         jl * (m * target) + d * (weight * ra.cross(rb) * target);
    const D2 linear{Checked(numerator.x / determinant), Checked(numerator.y / determinant)};
    const double angularRhs = target - (double(b.angularVelocity) - a.angularVelocity);
    const double common = weight * d.cross(linear);
    return {linear,
            Checked(angularRhs / angularMass - lever.cross(linear)),
            {Checked(shared - ia / angularMass * target - common),
             Checked(shared + ib / angularMass * target - common), true}};
}
HingeImpulse FixedHingeVelocity(const RigidBody &a, const RigidBody &b, D2 ra, D2 rb,
                                double angular) {
    const double m = double(a.inverseMass) + b.inverseMass;
    const double ia = a.inverseInertia, ib = b.inverseInertia, cross = ra.cross(rb);
    const double determinant =
        Checked(m * (m + ia * ra.dot(ra) + ib * rb.dot(rb)) + ia * ib * cross * cross);
    if (determinant <= 0)
        throw std::overflow_error("Joint point mass is singular.");
    const D2 d = ra - rb, dv = Double(b.velocity) - Double(a.velocity), jrb{-rb.y, rb.x},
             jd{-d.y, d.x};
    const double wa = a.angularVelocity, wb = b.angularVelocity, shared = ib * wa + ia * wb;
    const D2 translation = dv * (-m) - ra * (ia * ra.dot(dv)) - rb * (ib * rb.dot(dv));
    const D2 rotation = jrb * (m * (wa - wb - (ia + ib) * angular)) +
                        jd * (m * (wa - ia * angular)) +
                        (rb * shared + d * (ia * wb + ia * ib * angular)) * cross;
    const D2 numerator = translation + rotation;
    const D2 linear{Checked(numerator.x / determinant), Checked(numerator.y / determinant)};
    // Recover final angular states directly. Forming full point speeds and
    // then adding a nearly -omega correction erases a small surviving spin.
    const double finalA = Checked((m * m * wa +
                                   m * (rb.dot(rb) * shared + ia * rb.dot(d) * wb +
                                        ia * ra.cross(dv) - ia * angular * (m - ib * rb.dot(d))) +
                                   ia * ib * cross * rb.dot(dv)) /
                                  determinant);
    const double finalB = Checked((m * m * wb +
                                   m * (ra.dot(ra) * shared - ib * ra.dot(d) * wa -
                                        ib * rb.cross(dv) + ib * angular * (m + ia * ra.dot(d))) +
                                   ia * ib * cross * ra.dot(dv)) /
                                  determinant);
    return {linear, angular, {finalA, finalB, true}};
}
// Returns the linear impulse it applied to B.
D2 SolveCoupledVelocity(RigidBody &a, RigidBody &b, const Geometry &g, double targetSpeed,
                        double &accumulated, double minimum, double maximum) {
    const D2 ra = g.ra, rb = g.rb;
    const auto candidate = SolveHingeVelocity(a, b, ra, rb, targetSpeed);
    const double next = std::clamp(Checked(accumulated + candidate.angular), minimum, maximum);
    const double angular = next - accumulated;
    const auto accepted =
        angular == candidate.angular ? candidate : FixedHingeVelocity(a, b, ra, rb, angular);
    Apply(a, b, ra, rb, accepted.linear, false, angular, &accepted.change);
    accumulated = next;
    return accepted.linear;
}
} // namespace

IJoint::IJoint(RigidBodyPtr first, RigidBodyPtr second, Vector2 anchorA, Vector2 anchorB)
    : a(std::move(first)), b(std::move(second)), localA(anchorA), localB(anchorB) {
    if (!a || !b || a == b || (a->IsStatic() && b->IsStatic()))
        throw std::invalid_argument(
            "A joint requires distinct bodies and at least one dynamic body.");
    if (!std::isfinite(localA.x) || !std::isfinite(localA.y) || !std::isfinite(localB.x) ||
        !std::isfinite(localB.y))
        throw std::invalid_argument("Joint anchors must be finite.");
    Validate(*a);
    Validate(*b);
}
Vector2 IJoint::getAnchorA() const {
    Validate(*a);
    return CheckedVector(Double(a->position) + Rotate(localA, a->orientation));
}
Vector2 IJoint::getAnchorB() const {
    Validate(*b);
    return CheckedVector(Double(b->position) + Rotate(localB, b->orientation));
}
void IJoint::setCollideConnected(bool enabled) {
    if (collideConnected == enabled) return;
    collideConnected = enabled;
    a->Wake();
    b->Wake();
}
void IJoint::prepareStep(float deltaTime) {
    if (!std::isfinite(deltaTime) || deltaTime < 0)
        throw std::invalid_argument("Joint step duration must be finite and non-negative.");
    Validate(*a);
    Validate(*b);
    reactionDuration = deltaTime;
    startMotion = {a->velocity, b->velocity, a->angularVelocity, b->angularVelocity};
}

Vector2 IJoint::getReactionForce() const {
    if (reactionDuration <= 0) return {};
    const Reaction r = reactionImpulse();
    const double scale = impulseSubsteps / double(reactionDuration);
    return CheckedVector({r.linear.x * scale, r.linear.y * scale});
}
float IJoint::getReactionTorque() const {
    return reactionDuration > 0 ? CheckedFloat(reactionImpulse().angular * impulseSubsteps / reactionDuration) : 0.0f;
}
void IJoint::setBreakLimits(float maxForce, float maxTorque) {
    if (!(maxForce >= 0) || !(maxTorque >= 0)) // also false for NaN
        throw std::invalid_argument("Joint break limits must be non-negative.");
    breakForce = maxForce;
    breakTorque = maxTorque;
}
IJoint::SolverState IJoint::saveSolverState() {
    SolverState state;
    for (const double *value : solverValues()) state.values.push_back(*value);
    state.substeps = impulseSubsteps;
    state.duration = reactionDuration;
    return state;
}
void IJoint::restoreSolverState(const SolverState &state) {
    const auto values = solverValues();
    if (values.size() != state.values.size()) throw std::invalid_argument("Solver state is of another joint.");
    for (std::size_t i = 0; i < values.size(); ++i) *values[i] = state.values[i];
    impulseSubsteps = state.substeps;
    reactionDuration = state.duration;
}

void IJoint::matchSubsteps(int substeps, float substepDuration) {
    if (substeps != impulseSubsteps) {
        scaleImpulses(double(impulseSubsteps) / substeps);
        impulseSubsteps = substeps;
    }
    if (substeps > 1) setSubstepDuration(substepDuration);
}

DistanceJoint::DistanceJoint(RigidBodyPtr a, RigidBodyPtr b, float length, Vector2 la, Vector2 lb)
    : IJoint(std::move(a), std::move(b), la, lb), length(length), minLength(length),
      maxLength(length) {
    if (!std::isfinite(length) || length <= 0)
        throw std::invalid_argument("Distance joint length must be positive and finite.");
}
void DistanceJoint::setSpring(float frequency, float dampingRatio) {
    Detail::JointMath::ValidateSpring(frequency, dampingRatio, true,
        "Distance spring frequency and damping ratio must be finite and non-negative.");
    if (frequency == springFrequency && dampingRatio == springDamping) return;
    springFrequency = frequency;
    springDamping = dampingRatio;
    a->Wake();
    b->Wake();
}
void DistanceJoint::setLengthRange(float minimum, float maximum) {
    if (!std::isfinite(minimum) || !std::isfinite(maximum) || minimum < 0 || minimum > length ||
        maximum < length)
        throw std::invalid_argument(
            "Distance length range must be finite with 0 <= minLength <= length <= maxLength.");
    if (minimum == minLength && maximum == maxLength) return;
    minLength = minimum;
    maxLength = maximum;
    a->Wake();
    b->Wake();
}
double DistanceJoint::getCurrentLength() const {
    const Geometry g(*a, *b, localA, localB);
    return std::hypot(g.delta.x, g.delta.y);
}
void DistanceJoint::prepareStep(float deltaTime) {
    IJoint::prepareStep(deltaTime);
    // An impulse carried over a zero-length step would be an instant kick.
    warmStartable = deltaTime > 0;
    if (!warmStartable) impulse = 0;
    stepDuration = deltaTime;
    // Each mode warm starts only its own rows; switching mode drops the rest.
    if (rigid() || !warmStartable) springImpulse = lowerImpulse = upperImpulse = 0;
    if (!rigid()) impulse = 0;
    if (springFrequency == 0) springImpulse = 0;
    if (minLength == maxLength) lowerImpulse = upperImpulse = 0;
}
void DistanceJoint::warmStart(float factor) {
    if (!rigid()) {
        springImpulse *= factor;
        lowerImpulse *= factor;
        upperImpulse *= factor;
        const double total = springImpulse + lowerImpulse - upperImpulse;
        if (total == 0) return;
        const Geometry g(*a, *b, localA, localB);
        const double distance = std::hypot(g.delta.x, g.delta.y);
        const D2 n = distance != 0 ? g.delta * (1 / distance) : D2{1, 0};
        Apply(*a, *b, g.ra, g.rb, n * Checked(total), false);
        return;
    }
    impulse = warmStartable ? impulse * factor : 0;
    if (impulse == 0) return;
    const Geometry g(*a, *b, localA, localB);
    const double distance = std::hypot(g.delta.x, g.delta.y);
    const D2 n = distance != 0 ? g.delta * (1 / distance) : D2{1, 0};
    Apply(*a, *b, g.ra, g.rb, n * impulse, false);
}
void DistanceJoint::solveVelocity() {
    const Geometry g(*a, *b, localA, localB);
    const double distance = std::hypot(g.delta.x, g.delta.y);
    const D2 n = distance != 0 ? g.delta * (1 / distance) : D2{1, 0};
    const double k = InverseEffectiveMass(*a, *b, g.ra, g.rb, n);
    if (!rigid()) {
        const double h = stepDuration;
        const auto speed = [&] { return (PointVelocity(*b, g.rb) - PointVelocity(*a, g.ra)).dot(n); };
        // Spring: Box2D v3 soft row toward the rest length.
        if (springFrequency > 0 && h > 0) {
            const auto s = Detail::JointMath::MakeSoft(springFrequency, springDamping, h);
            const double lambda = Checked(-s.massScale * (speed() + s.biasRate * (distance - length)) / k -
                                          s.impulseScale * springImpulse);
            Apply(*a, *b, g.ra, g.rb, n * lambda, false);
            springImpulse = Checked(springImpulse + lambda);
        }
        if (minLength < maxLength) {
            // One-sided stops: speculative toward an open stop, rigid at it.
            const auto stop = [&](double gap, double sign, double &total) {
                if (h <= 0 && gap > 0) return;
                const double bias = h > 0 ? std::max(gap, 0.0) / h : 0;
                const double next = std::max(Checked(total - (sign * speed() + bias) / k), 0.0);
                Apply(*a, *b, g.ra, g.rb, n * (sign * (next - total)), false);
                total = next;
            };
            stop(distance - minLength, 1, lowerImpulse);
            stop(double(maxLength) - distance, -1, upperImpulse);
        }
        return;
    }
    const double lambda = Checked(-(PointVelocity(*b, g.rb) - PointVelocity(*a, g.ra)).dot(n) / k);
    Apply(*a, *b, g.ra, g.rb, n * lambda, false);
    impulse = Checked(impulse + lambda);
}
bool DistanceJoint::solvePosition(float tolerance, float maxCorrection) {
    return projectPosition(tolerance, maxCorrection, 0);
}
bool DistanceJoint::solveSubstepPosition(float allowance, float tolerance, float maxCorrection) {
    return projectPosition(tolerance, maxCorrection, allowance);
}
bool DistanceJoint::projectPosition(float tolerance, float maxCorrection, float allowance) {
    ValidateCorrection(tolerance, maxCorrection);
    if (!rigid()) {
        // The spring corrects itself; only a violated stop is projected.
        if (minLength == maxLength) return true;
        const Geometry g(*a, *b, localA, localB);
        const double distance = std::hypot(g.delta.x, g.delta.y);
        const double error = distance - std::clamp(distance, double(minLength), double(maxLength));
        if (error == 0) return true;
        const D2 n = distance != 0 ? g.delta * (1 / distance) : D2{1, 0};
        const double k = InverseEffectiveMass(*a, *b, g.ra, g.rb, n);
        Apply(*a, *b, g.ra, g.rb,
              n * (-std::clamp(error, -double(maxCorrection), double(maxCorrection)) / k), true);
        return std::abs(error) <= tolerance;
    }
    const Geometry g(*a, *b, localA, localB);
    const double distance = std::hypot(g.delta.x, g.delta.y);
    double error = distance - length;
    if (allowance > 0) error -= std::clamp(error, -double(allowance), double(allowance));
    const D2 n = distance != 0 ? g.delta * (1 / distance) : D2{1, 0};
    const double k = InverseEffectiveMass(*a, *b, g.ra, g.rb, n);
    Apply(*a, *b, g.ra, g.rb,
          n * (-std::clamp(error, -double(maxCorrection), double(maxCorrection)) / k), true);
    return std::abs(error) <= tolerance;
}

void DistanceJoint::scaleImpulses(double factor) {
    impulse *= factor;
    springImpulse *= factor;
    lowerImpulse *= factor;
    upperImpulse *= factor;
}
void DistanceJoint::solveSubstep(const SubstepSoftness &soft, bool useBias) {
    // The spring and the stops already use the substep duration.
    if (!rigid()) {
        solveVelocity();
        return;
    }
    const Geometry g(*a, *b, localA, localB);
    const double distance = std::hypot(g.delta.x, g.delta.y);
    const D2 n = distance != 0 ? g.delta * (1 / distance) : D2{1, 0};
    const double k = InverseEffectiveMass(*a, *b, g.ra, g.rb, n);
    const double speed = (PointVelocity(*b, g.rb) - PointVelocity(*a, g.ra)).dot(n);
    const double lambda =
        useBias ? Checked(-soft.massScale * (speed + soft.biasRate * (distance - length)) / k -
                          soft.impulseScale * impulse)
                : Checked(-speed / k);
    Apply(*a, *b, g.ra, g.rb, n * lambda, false);
    impulse = Checked(impulse + lambda);
}

bool DistanceJoint::supportsSwing() const {
    if (stepDuration <= 0 || minLength != maxLength || !TurnsSlowly(*a, *b, stepDuration)) return false;
    const Geometry g(*a, *b, localA, localB);
    const D2 velocity = PointVelocity(*b, g.rb) - PointVelocity(*a, g.ra);
    const double distance = std::hypot(g.delta.x, g.delta.y);
    return stepDuration * std::hypot(velocity.x, velocity.y) <= MaxSwingTurn * distance;
}
void DistanceJoint::warmStartDrift(float factor) {
    double &total = rigid() ? impulse : springImpulse;
    total *= 0.5 * factor;
    driftImpulse = total;
    const Geometry g(*a, *b, localA, localB);
    startSpeed = 0;
    if (!rigid()) {
        // Before this step's loads: World added half of them already.
        const D2 velocity = (Double(startMotion.velocityB) + Turning(g.rb, startMotion.angularB)) -
                            (Double(startMotion.velocityA) + Turning(g.ra, startMotion.angularA));
        startSpeed = velocity.dot(Direction(g.delta));
    }
    if (total != 0) Apply(*a, *b, g.ra, g.rb, Direction(g.delta) * total, false);
}
void DistanceJoint::solveDrift() {
    const double h = stepDuration;
    const Geometry g(*a, *b, localA, localB);
    const EndGeometry e(g, *a, *b, h);
    const D2 n = Direction(g.delta), n1 = Direction(e.delta);
    const double distance = std::hypot(g.delta.x, g.delta.y),
                 change = std::hypot(e.delta.x, e.delta.y) - distance;
    double lambda = 0;
    if (rigid()) {
        // Length change at the end pose per unit of impulse at the start
        // pose. An error already there is left to the position projection.
        const double k0 = InverseEffectiveMass(*a, *b, g.ra, g.rb, n);
        const double k = (double(a->inverseMass) + b->inverseMass) * n.dot(n1) +
                         a->inverseInertia * g.ra.cross(n) * e.ra.cross(n1) +
                         b->inverseInertia * g.rb.cross(n) * e.rb.cross(n1);
        lambda = Checked(-change / h / std::max(k, 0.5 * k0));
    } else {
        // Half of the spring and damper impulse, taken at the point theta of
        // the way through the step. At one half (the midpoint rule) it adds
        // no damping of its own. Above about one radian per step that rule
        // rings, so theta moves to 1, backward Euler, which settles.
        const double omega = 2 * Pi * springFrequency, stiffness = omega * omega,
                     damping = 2 * springDamping * omega;
        const double theta = std::clamp(0.5 * std::max(omega, damping) * h, 0.5, 1.0);
        const double k = InverseEffectiveMass(*a, *b, g.ra, g.rb, n);
        const double speed = (PointVelocity(*b, g.rb) - PointVelocity(*a, g.ra)).dot(n);
        const double wanted = -0.5 * h / k *
            (stiffness * (distance - length + theta * change) +
             damping * (startSpeed + theta * 2 * (speed - startSpeed)));
        lambda = Checked((wanted - driftImpulse) / (1 + h * theta * (0.5 * h * stiffness + damping)));
    }
    Apply(*a, *b, g.ra, g.rb, n * lambda, false);
    driftImpulse = Checked(driftImpulse + lambda);
}
void DistanceJoint::warmStartKick(float) {
    // The spring's second half equals its first; the rigid row solves its own.
    if (!rigid()) springImpulse = driftImpulse;
    const double total = rigid() ? impulse : springImpulse;
    if (total == 0) return;
    const Geometry g(*a, *b, localA, localB);
    Apply(*a, *b, g.ra, g.rb, Direction(g.delta) * total, false);
}
void DistanceJoint::solveKick() {
    if (rigid()) solveVelocity();
}
void DistanceJoint::finishSwing() {
    (rigid() ? impulse : springImpulse) += driftImpulse;
}

RevoluteJoint::RevoluteJoint(RigidBodyPtr a, RigidBodyPtr b, Vector2 la, Vector2 lb)
    : IJoint(std::move(a), std::move(b), la, lb) {
    referenceAngle =
        std::remainder(static_cast<double>(this->b->orientation) - this->a->orientation, 2 * Pi);
}
void RevoluteJoint::setLimits(bool enabled, float lowerAngle, float upperAngle) {
    if (!std::isfinite(lowerAngle) || !std::isfinite(upperAngle) || lowerAngle > upperAngle ||
        lowerAngle <= -Pi || upperAngle >= Pi)
        throw std::invalid_argument(
            "Joint limits must be ordered finite angles strictly between -pi and pi.");
    if (limitsEnabled == enabled && lowerLimit == lowerAngle && upperLimit == upperAngle)
        return;
    limitsEnabled = enabled;
    lowerLimit = lowerAngle;
    upperLimit = upperAngle;
    a->Wake();
    b->Wake();
}
double RevoluteJoint::getAngle() const {
    Validate(*a);
    Validate(*b);
    return std::remainder(static_cast<double>(b->orientation) - a->orientation - referenceAngle,
                          2 * Pi);
}
void RevoluteJoint::setMotor(bool enabled, float speed, float maxTorque) {
    if (!std::isfinite(speed) || !std::isfinite(maxTorque) || maxTorque < 0)
        throw std::invalid_argument(
            "Motor speed must be finite and maximum torque finite and non-negative.");
    if (motorEnabled == enabled && motorSpeed == speed && maxMotorTorque == maxTorque)
        return;
    motorEnabled = enabled;
    motorSpeed = speed;
    maxMotorTorque = maxTorque;
    a->Wake();
    b->Wake();
}
double RevoluteJoint::getMotorTorque() const {
    return stepDuration > 0 ? motorImpulse / stepDuration : 0;
}
void RevoluteJoint::prepareStep(float deltaTime) {
    IJoint::prepareStep(deltaTime);
    stepDuration = deltaTime;
    // Accumulators persist for warm starting; drop the rows that are off.
    if (deltaTime <= 0 || !motorEnabled) motorImpulse = 0;
    if (deltaTime <= 0 || !limitsEnabled || lowerLimit == upperLimit) lowerImpulse = upperImpulse = 0;
    if (deltaTime <= 0 || !limitsEnabled || lowerLimit != upperLimit) lockImpulse = 0;
    if (deltaTime <= 0) pointImpulseX = pointImpulseY = 0;
}
void RevoluteJoint::warmStart(float factor) {
    motorImpulse *= factor; lowerImpulse *= factor; upperImpulse *= factor; lockImpulse *= factor;
    pointImpulseX *= factor; pointImpulseY *= factor;
    const double angular = motorImpulse + lowerImpulse + upperImpulse + lockImpulse;
    if (angular == 0 && pointImpulseX == 0 && pointImpulseY == 0) return;
    const Geometry g(*a, *b, localA, localB);
    Apply(*a, *b, g.ra, g.rb, {pointImpulseX, pointImpulseY}, false, Checked(angular));
}
bool RevoluteJoint::preventsSleeping() const {
    return motorEnabled && maxMotorTorque > 0 && motorSpeed != 0;
}
void RevoluteJoint::solveVelocity() {
    const Geometry g(*a, *b, localA, localB);
    const auto accumulatePoint = [this](D2 impulse) {
        pointImpulseX = Checked(pointImpulseX + impulse.x);
        pointImpulseY = Checked(pointImpulseY + impulse.y);
    };
    const double angularMass = static_cast<double>(a->inverseInertia) + b->inverseInertia;
    if (motorEnabled && stepDuration > 0 && angularMass > 0) {
        const double cap = static_cast<double>(maxMotorTorque) * stepDuration;
        accumulatePoint(SolveCoupledVelocity(*a, *b, g, motorSpeed, motorImpulse, -cap, cap));
    }
    if (limitsEnabled && angularMass > 0) {
        if (lowerLimit == upperLimit) {
            const auto impulse = SolveHingeVelocity(*a, *b, g.ra, g.rb, 0);
            Apply(*a, *b, g.ra, g.rb, impulse.linear, false, impulse.angular, &impulse.change);
            accumulatePoint(impulse.linear);
            lockImpulse = Checked(lockImpulse + impulse.angular);
        } else {
            const double angle = getAngle();
            const double lowerGap = angle - lowerLimit;
            if (stepDuration > 0 || lowerGap <= 0) {
                const double bias = stepDuration > 0 ? std::max(lowerGap, 0.0) / stepDuration : 0;
                accumulatePoint(SolveCoupledVelocity(*a, *b, g, -bias, lowerImpulse, 0,
                                                     std::numeric_limits<double>::infinity()));
            }
            const double upperGap = upperLimit - angle;
            if (stepDuration > 0 || upperGap <= 0) {
                const double bias = stepDuration > 0 ? std::max(upperGap, 0.0) / stepDuration : 0;
                accumulatePoint(SolveCoupledVelocity(*a, *b, g, bias, upperImpulse,
                                                     -std::numeric_limits<double>::infinity(), 0));
            }
        }
        // The block solve already enforces the point constraint. With zero dt
        // and an inactive interval neither stop is solved, so solve the point below.
        if (stepDuration > 0 || lowerLimit == upperLimit || getAngle() <= lowerLimit ||
            getAngle() >= upperLimit)
            return;
    }
    const D2 velocity = PointVelocity(*b, g.rb) - PointVelocity(*a, g.ra);
    const D2 impulse = SolvePointMass(*a, *b, g.ra, g.rb, velocity * -1);
    Apply(*a, *b, g.ra, g.rb, impulse, false);
    accumulatePoint(impulse);
}
bool RevoluteJoint::solvePosition(float tolerance, float maxCorrection) {
    return projectPosition(tolerance, maxCorrection, 0);
}
bool RevoluteJoint::solveSubstepPosition(float allowance, float tolerance, float maxCorrection) {
    return projectPosition(tolerance, maxCorrection, allowance);
}
bool RevoluteJoint::projectPosition(float tolerance, float maxCorrection, float allowance) {
    ValidateCorrection(tolerance, maxCorrection);
    const Geometry g(*a, *b, localA, localB);
    D2 error = g.delta;
    const double distance = std::hypot(error.x, error.y);
    // A soft joint keeps the separation inside the allowance (its sag under
    // load); projecting it away would fight the next step's soft rows.
    if (allowance > 0) error = distance > allowance ? error * (1 - allowance / distance) : D2{};
    if (distance > maxCorrection)
        error = error * (maxCorrection / distance);
    double angularError = 0;
    if (limitsEnabled) {
        const double angle = getAngle();
        angularError = angle - std::clamp(angle, static_cast<double>(lowerLimit),
                                          static_cast<double>(upperLimit));
        if (angularError != 0 || lowerLimit == upperLimit) {
            const auto impulse = SolveHingeMass(
                *a, *b, g.ra, g.rb, error * -1,
                -std::clamp(angularError, -MaxAngularCorrection, MaxAngularCorrection));
            Apply(*a, *b, g.ra, g.rb, impulse.linear, true, impulse.angular, &impulse.change);
            return distance <= tolerance && std::abs(angularError) <= AngularTolerance;
        }
    }
    Apply(*a, *b, g.ra, g.rb, SolvePointMass(*a, *b, g.ra, g.rb, error * -1), true);
    return distance <= tolerance && std::abs(angularError) <= AngularTolerance;
}
void RevoluteJoint::scaleImpulses(double factor) {
    motorImpulse *= factor;
    lowerImpulse *= factor;
    upperImpulse *= factor;
    lockImpulse *= factor;
    pointImpulseX *= factor;
    pointImpulseY *= factor;
}
void RevoluteJoint::solveSubstep(const SubstepSoftness &soft, bool useBias) {
    // The relax pass is the rigid solve; the motor, the stops' speculative
    // gaps and the caps use the substep duration either way.
    if (!useBias || stepDuration <= 0) {
        solveVelocity();
        return;
    }
    const Geometry g(*a, *b, localA, localB);
    const auto accumulatePoint = [this](D2 impulse) {
        pointImpulseX = Checked(pointImpulseX + impulse.x);
        pointImpulseY = Checked(pointImpulseY + impulse.y);
    };
    const double angularMass = static_cast<double>(a->inverseInertia) + b->inverseInertia;
    if (motorEnabled && angularMass > 0) {
        const double cap = static_cast<double>(maxMotorTorque) * stepDuration;
        accumulatePoint(SolveCoupledVelocity(*a, *b, g, motorSpeed, motorImpulse, -cap, cap));
    }
    if (limitsEnabled && angularMass > 0) {
        const double angle = getAngle();
        if (lowerLimit == upperLimit) {
            const auto impulse =
                SolveHingeVelocity(*a, *b, g.ra, g.rb, -soft.biasRate * (angle - lowerLimit));
            Apply(*a, *b, g.ra, g.rb, impulse.linear, false, impulse.angular, &impulse.change);
            accumulatePoint(impulse.linear);
            lockImpulse = Checked(lockImpulse + impulse.angular);
        } else {
            // Speculative toward an open stop, a soft push out of a passed one.
            const double lowerGap = angle - lowerLimit;
            const double lowerBias =
                lowerGap > 0 ? lowerGap / stepDuration : soft.biasRate * lowerGap;
            accumulatePoint(SolveCoupledVelocity(*a, *b, g, -lowerBias, lowerImpulse, 0,
                                                 std::numeric_limits<double>::infinity()));
            const double upperGap = upperLimit - angle;
            const double upperBias =
                upperGap > 0 ? upperGap / stepDuration : soft.biasRate * upperGap;
            accumulatePoint(SolveCoupledVelocity(*a, *b, g, upperBias, upperImpulse,
                                                 -std::numeric_limits<double>::infinity(), 0));
        }
    }
    // Soft point row toward the anchor separation at the current poses.
    const D2 velocity = PointVelocity(*b, g.rb) - PointVelocity(*a, g.ra);
    const D2 target = SolvePointMass(*a, *b, g.ra, g.rb, (velocity + g.delta * soft.biasRate) * -1);
    const D2 impulse = target * soft.massScale - D2{pointImpulseX, pointImpulseY} * soft.impulseScale;
    Apply(*a, *b, g.ra, g.rb, impulse, false);
    accumulatePoint(impulse);
}
bool RevoluteJoint::supportsSwing() const {
    return stepDuration > 0 && !motorEnabled && !limitsEnabled && TurnsSlowly(*a, *b, stepDuration);
}
void RevoluteJoint::warmStartDrift(float factor) {
    driftImpulseX = pointImpulseX *= 0.5 * factor;
    driftImpulseY = pointImpulseY *= 0.5 * factor;
    if (driftImpulseX == 0 && driftImpulseY == 0) return;
    const Geometry g(*a, *b, localA, localB);
    Apply(*a, *b, g.ra, g.rb, {driftImpulseX, driftImpulseY}, false);
}
void RevoluteJoint::solveDrift() {
    const Geometry g(*a, *b, localA, localB);
    const EndGeometry e(g, *a, *b, stepDuration);
    // An error already there is left to the position projection.
    const D2 change = (e.delta - g.delta) * (-1 / double(stepDuration));
    const D2 impulse = SolvePointMass(*a, *b, g.ra, g.rb, change);
    Apply(*a, *b, g.ra, g.rb, impulse, false);
    driftImpulseX = Checked(driftImpulseX + impulse.x);
    driftImpulseY = Checked(driftImpulseY + impulse.y);
}
void RevoluteJoint::warmStartKick(float) { warmStart(1); }
void RevoluteJoint::finishSwing() {
    pointImpulseX += driftImpulseX;
    pointImpulseY += driftImpulseY;
}
IJoint::Reaction DistanceJoint::reactionImpulse() const {
    const D2 u = Direction(Geometry(*a, *b, localA, localB).delta);
    const double along = rigid() ? impulse : springImpulse + lowerImpulse - upperImpulse;
    return {{u.x * along, u.y * along}, 0};
}
IJoint::Reaction RevoluteJoint::reactionImpulse() const {
    return {{pointImpulseX, pointImpulseY}, motorImpulse + lowerImpulse - upperImpulse + lockImpulse};
}
}
