#include "physics/core/rigidbody.h"
#include "physics/core/shape.h"
#include "physics/core/compound_shape.h"
#include "collisions/part_collision.h"
#include "collisions/time_of_impact.h"
#include "shape_cast.h"
#include "trig_cache.h"
#include "physics/math/vector2.h"
#include <stdexcept>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <limits> // Required for std::numeric_limits

namespace PhysicsEngine {

    namespace {
        void ValidateFinite(float value) {
            if (!std::isfinite(value)) throw std::invalid_argument("RigidBody state must be finite.");
        }
        void ValidateFinite(Vector2 value) { ValidateFinite(value.x); ValidateFinite(value.y); }
        float CheckedFloat(double value) {
            if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
                throw std::overflow_error("RigidBody result exceeds finite float range.");
            return static_cast<float>(value);
        }
        Vector2 CheckedVector(double x, double y) { return {CheckedFloat(x), CheckedFloat(y)}; }
        struct BoundsInterval { double lower, upper; };
        // The next double above or below a finite value (std::nextafter
        // toward an infinity, without the call).
        double NextUp(double value) {
            if (value == 0) return std::numeric_limits<double>::denorm_min();
            std::int64_t bits;
            std::memcpy(&bits, &value, sizeof bits);
            bits += value > 0 ? 1 : -1;
            std::memcpy(&value, &bits, sizeof bits);
            return value;
        }
        double NextDown(double value) { return -NextUp(-value); }
        double DirectedSum(double a, double b, bool upper) {
            const double sum = a + b;
            // TwoSum retains an offset even when it is smaller than a double
            // ulp at the body's position. Simply doing the addition in double
            // would still collapse a unit shape at x=1e30.
            const double recoveredB = sum - a;
            const double error = (a - (sum - recoveredB)) + (b - recoveredB);
            if ((upper && error > 0) || (!upper && error < 0))
                return upper ? NextUp(sum) : NextDown(sum);
            return sum;
        }
        BoundsInterval AddBounds(BoundsInterval a, BoundsInterval b) {
            return {DirectedSum(a.lower, b.lower, false), DirectedSum(a.upper, b.upper, true)};
        }
        // Of a cosine or sine and a coordinate.
        BoundsInterval ProductBounds(double a, float b) {
            const double product = a * b;
            if (a != 0 && b != 0 && std::abs(product) < std::numeric_limits<double>::min())
                return {NextDown(product), NextUp(product)};
            // The rounding error of the product, exactly, without a call to
            // std::fma: b has 24 significant bits, so its products with the
            // upper 24 and the lower 29 bits of a are both exact, and so are
            // the two sums (Dekker). Tiny products, whose error could fall
            // below the smallest double, are left to std::fma.
            double error;
            if (std::abs(product) > 1e-200) {
                std::uint64_t bits;
                std::memcpy(&bits, &a, sizeof bits);
                bits &= ~std::uint64_t{0x1fffffff};
                double high;
                std::memcpy(&high, &bits, sizeof high);
                error = (high * b - product) + (a - high) * b;
            } else {
                error = std::fma(a, double(b), -product);
            }
            return {error < 0 ? NextDown(product) : product, error > 0 ? NextUp(product) : product};
        }
        float StoreBound(double value, bool upper) {
            float result = CheckedFloat(value);
            if ((upper && result < value) || (!upper && result > value))
                result = std::nextafter(result, upper ? std::numeric_limits<float>::infinity()
                                                      : -std::numeric_limits<float>::infinity());
            if (!std::isfinite(result))
                throw std::overflow_error("RigidBody bounds exceed finite float range.");
            return result;
        }
        void ValidateInverseProperties(const RigidBody& body) {
            if (!std::isfinite(body.inverseMass) || body.inverseMass <= 0 ||
                !std::isfinite(body.inverseInertia) || body.inverseInertia < 0 ||
                (body.inverseInertia == 0 && !body.HasFixedRotation()))
                throw std::invalid_argument("Dynamic RigidBody inverse mass and inertia must be positive and finite.");
        }
        void ValidateMaterial(const Material& material) {
            if (!std::isfinite(material.density) || material.density <= 0.0f) {
                throw std::invalid_argument("Material density must be positive and finite.");
            }
            if (!std::isfinite(material.restitution)
                || material.restitution < 0.0f
                || material.restitution > 1.0f) {
                throw std::invalid_argument("Material restitution must be finite and between zero and one.");
            }
            if (!std::isfinite(material.staticFriction)
                || !std::isfinite(material.dynamicFriction)
                || material.staticFriction < 0.0f
                || material.dynamicFriction < 0.0f) {
                throw std::invalid_argument("Material friction coefficients must be finite and non-negative.");
            }
        }
    }

    std::atomic<std::uint64_t> RigidBody::nextId{1};

    struct RigidBody::Parts {
        std::vector<std::unique_ptr<RigidBody>> bodies; // posed on demand
        std::vector<AABB> bounds;
        AABB around; // all of them
        // Parts by the left edge of their bounds, and the rightmost edge of
        // the parts up to each (see Detail::PartsNear).
        std::vector<std::size_t> order;
        std::vector<float> reach;
        Vector2 position; // of the body when the bounds were taken
        float orientation = 0;
    };

    RigidBody::RigidBody(const Shape* s, const Material& mat, const Vector2& pos, bool isStatic)
        : position(pos),
          orientation(0.0f),
          velocity(0.0f, 0.0f),
          angularVelocity(0.0f),
          previousPosition(pos),
          previousOrientation(0.0f),
          shape(s ? s->Clone() : nullptr),
          material(mat),
          force(0.0f, 0.0f),
          torque(0.0f),
          mass(0.0f),
          inverseMass(0.0f),
          inertia(0.0f),
          inverseInertia(0.0f),
          id(nextId.fetch_add(1, std::memory_order_relaxed)),
          isStatic(isStatic) {
        // Initialize mass and inertia based on the shape and density
        if (!shape) {
            throw std::invalid_argument("RigidBody requires a valid Shape.");
        }
        ValidateMaterial(material);
        ValidateFinite(position);
        if (isStatic) {
            mass = 0.0f;
            inverseMass = 0.0f;
            inertia = 0.0f;
            inverseInertia = 0.0f;
        } else {
            SetMass(material.density * shape->GetArea());
        }
        for (std::size_t i = 0; i < Detail::PartCount(*shape); ++i) {
            Detail::CcdProxy proxy;
            if (Detail::MakePartProxy(*shape, i, proxy)) reach = std::max(reach, proxy.reach + proxy.radius);
            else reach = std::numeric_limits<double>::infinity(); // not a shape known here
        }
        if (shape->type == ShapeType::COMPOUND) {
            const auto* outline = dynamic_cast<const Compound*>(shape.get());
            if (!outline) throw std::invalid_argument("RigidBody requires a valid Compound.");
            // Static stand-ins: they only lend their outline and pose.
            compound = true;
            parts = std::make_unique<Parts>();
            for (const auto& part : outline->GetParts())
                parts->bodies.push_back(std::make_unique<RigidBody>(*part.shape, material, pos, true));
        }
    }

    RigidBody::~RigidBody() = default;

    RigidBody* Detail::PartBody(const RigidBody& body, std::size_t index) {
        if (!body.IsCompound()) return const_cast<RigidBody*>(&body);
        RigidBody& part = *body.parts->bodies.at(index);
        const auto& placed = static_cast<const Compound&>(*body.shape).GetParts()[index];
        if (placed.position.x == 0 && placed.position.y == 0) part.position = body.position;
        else part.position = body.GetWorldPoint(placed.position);
        part.orientation = placed.angle == 0 ? body.orientation
            : CheckedFloat(double(body.orientation) + placed.angle);
        return &part;
    }

    std::size_t RigidBody::GetPartCount() const { return IsCompound() ? parts->bodies.size() : 1; }

    const std::vector<AABB>& Detail::PartBounds(const RigidBody& body) {
        const std::size_t count = body.GetPartCount();
        if (!body.parts) body.parts = std::make_unique<RigidBody::Parts>();
        RigidBody::Parts& parts = *body.parts;
        if (parts.bounds.size() != count || !(parts.position == body.position) || parts.orientation != body.orientation) {
            parts.bounds.clear();
            for (std::size_t i = 0; i < count; ++i) parts.bounds.push_back(PartBody(body, i)->GetAABB());
            AABB& all = parts.around = parts.bounds.front();
            for (const AABB& box : parts.bounds) {
                all.min = {std::min(all.min.x, box.min.x), std::min(all.min.y, box.min.y)};
                all.max = {std::max(all.max.x, box.max.x), std::max(all.max.y, box.max.y)};
            }
            parts.order.clear();
            parts.position = body.position;
            parts.orientation = body.orientation;
        }
        return parts.bounds;
    }

    void Detail::PartsNear(const RigidBody& body, const AABB& box, std::vector<std::size_t>& parts) {
        parts.clear();
        if (!body.IsCompound()) {
            if (box.IsOverlapping(body.GetAABB())) parts.push_back(0);
            return;
        }
        const auto& bounds = PartBounds(body);
        if (bounds.size() <= 8) {
            for (std::size_t i = 0; i < bounds.size(); ++i)
                if (box.IsOverlapping(bounds[i])) parts.push_back(i);
            return;
        }
        auto& order = body.parts->order;
        auto& reach = body.parts->reach;
        if (order.empty()) {
            order.resize(bounds.size());
            std::iota(order.begin(), order.end(), std::size_t{0});
            std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
                return bounds[a].min.x != bounds[b].min.x ? bounds[a].min.x < bounds[b].min.x : a < b;
            });
            reach.resize(bounds.size());
            float furthest = -std::numeric_limits<float>::infinity();
            for (std::size_t k = 0; k < order.size(); ++k)
                reach[k] = furthest = std::max(furthest, bounds[order[k]].max.x);
        }
        const auto end = std::upper_bound(order.begin(), order.end(), box.max.x,
            [&](float x, std::size_t part) { return x < bounds[part].min.x; });
        for (std::size_t k = static_cast<std::size_t>(end - order.begin()); k-- > 0 && reach[k] >= box.min.x;)
            if (box.IsOverlapping(bounds[order[k]])) parts.push_back(order[k]);
        std::sort(parts.begin(), parts.end());
    }

    namespace {
        // The acceleration that, over dt, does what load and damping do
        // together: v' = (v + a dt) / (1 + c dt), stable at any damping.
        double Damped(double acceleration, double speed, double damping, double dt) {
            return damping > 0 ? (acceleration - damping * speed) / (1 + damping * dt) : acceleration;
        }
    }

    void RigidBody::ApplyForce(const Vector2& f) {
        ValidateFinite(f); ValidateFinite(force);
        const Vector2 next = CheckedVector(static_cast<double>(force.x) + f.x,
                                          static_cast<double>(force.y) + f.y);
        if (!applyingAutomaticForces && (f.x != 0 || f.y != 0)) Wake();
        force = next;
    }

    void RigidBody::ApplyTorque(float t) {
        ValidateFinite(t); ValidateFinite(torque);
        const float next = CheckedFloat(static_cast<double>(torque) + t);
        if (!applyingAutomaticForces && t != 0) Wake();
        torque = next;
    }

    void RigidBody::ApplyImpulse(const Vector2& impulse, const Vector2& contactVector) {
        ValidateFinite(impulse); ValidateFinite(contactVector);
        if (isStatic) return;
        ValidateFinite(velocity); ValidateFinite(angularVelocity);
        ValidateInverseProperties(*this);
        const Vector2 nextVelocity = CheckedVector(
            velocity.x + static_cast<double>(impulse.x) * inverseMass,
            velocity.y + static_cast<double>(impulse.y) * inverseMass);
        const double angularImpulse = static_cast<double>(contactVector.x) * impulse.y
            - static_cast<double>(contactVector.y) * impulse.x;
        const float nextAngularVelocity = CheckedFloat(angularVelocity + inverseInertia * angularImpulse);
        if (impulse.x != 0 || impulse.y != 0) Wake();
        velocity = nextVelocity;
        angularVelocity = nextAngularVelocity;
    }

    void RigidBody::ApplyForceAt(const Vector2& f, const Vector2& worldPoint) {
        ValidateFinite(f); ValidateFinite(worldPoint); ValidateFinite(position); ValidateFinite(torque);
        const double lever = (static_cast<double>(worldPoint.x) - position.x) * f.y
            - (static_cast<double>(worldPoint.y) - position.y) * f.x;
        const float nextTorque = CheckedFloat(torque + lever);
        ApplyForce(f);
        torque = nextTorque;
    }

    void RigidBody::ApplyImpulseAt(const Vector2& impulse, const Vector2& worldPoint) {
        ValidateFinite(worldPoint); ValidateFinite(position);
        ApplyImpulse(impulse, CheckedVector(static_cast<double>(worldPoint.x) - position.x,
                                            static_cast<double>(worldPoint.y) - position.y));
    }

    void RigidBody::ApplyAngularImpulse(float impulse) {
        ValidateFinite(impulse); ValidateFinite(angularVelocity);
        if (isStatic) return;
        const float next = CheckedFloat(angularVelocity + static_cast<double>(inverseInertia) * impulse);
        if (impulse != 0) Wake();
        angularVelocity = next;
    }

    void RigidBody::Integrate(float deltaTime) {
        Integrate(deltaTime, SimulationConfig{});
    }

    void RigidBody::Integrate(float deltaTime, const SimulationConfig& config) {
        if (!std::isfinite(deltaTime) || deltaTime < 0.0f) {
            throw std::invalid_argument("RigidBody delta time must be finite and non-negative.");
        }
        if (isStatic) return;
        ValidateFinite(position); ValidateFinite(orientation);
        ValidateFinite(velocity); ValidateFinite(angularVelocity);
        ValidateFinite(force); ValidateFinite(torque);
        ValidateInverseProperties(*this);

        // Constant-force integration. Compute in double and publish the complete
        // body update only after every result is representable. World validates
        // its private config; the public overload supplies the default config.
        const double dt = deltaTime;
        const double ax = Damped(static_cast<double>(force.x) * inverseMass, velocity.x, linearDamping, dt);
        const double ay = Damped(static_cast<double>(force.y) * inverseMass, velocity.y, linearDamping, dt);
        const double alpha = Damped(static_cast<double>(torque) * inverseInertia, angularVelocity, angularDamping, dt);
        const Vector2 nextPosition = CheckedVector(
            position.x + velocity.x * dt + 0.5 * ax * dt * dt,
            position.y + velocity.y * dt + 0.5 * ay * dt * dt);
        const float nextOrientation = CheckedFloat(orientation + angularVelocity * dt + 0.5 * alpha * dt * dt);
        double vx = velocity.x + ax * dt;
        double vy = velocity.y + ay * dt;
        double omega = angularVelocity + alpha * dt;

        // Cap the speed without overflowing a float squared norm. Position still
        // follows the original constant-force trajectory; caps affect final speed.
        if (config.enableLinearVelocityLimit) {
            const double speed = std::hypot(vx, vy);
            if (speed > config.maxLinearSpeed) {
                const double scale = config.maxLinearSpeed / speed;
                vx *= scale;
                vy *= scale;
            }
        }
        if (config.enableAngularVelocityLimit) {
            omega = std::clamp(omega, -static_cast<double>(config.maxAngularSpeed),
                               static_cast<double>(config.maxAngularSpeed));
        }
        const Vector2 nextVelocity = CheckedVector(vx, vy);
        const float nextAngularVelocity = CheckedFloat(omega);
        position = nextPosition;
        orientation = nextOrientation;
        velocity = nextVelocity;
        angularVelocity = nextAngularVelocity;
        force = Vector2(0.0f, 0.0f);
        torque = 0.0f;
    }

    RigidBody::StepStart RigidBody::IntegrateVelocity(float deltaTime, const SimulationConfig& config) {
        if (!std::isfinite(deltaTime) || deltaTime < 0.0f) {
            throw std::invalid_argument("RigidBody delta time must be finite and non-negative.");
        }
        StepStart start;
        start.velocity = velocity;
        start.angularVelocity = angularVelocity;
        start.predictedVelocity = velocity;
        start.predictedAngularVelocity = angularVelocity;
        if (isStatic) return start;
        ValidateFinite(position); ValidateFinite(orientation);
        ValidateFinite(velocity); ValidateFinite(angularVelocity);
        ValidateFinite(force); ValidateFinite(torque);
        ValidateInverseProperties(*this);
        const double dt = deltaTime;
        start.ax = Damped(static_cast<double>(force.x) * inverseMass, velocity.x, linearDamping, dt);
        start.ay = Damped(static_cast<double>(force.y) * inverseMass, velocity.y, linearDamping, dt);
        start.alpha = Damped(static_cast<double>(torque) * inverseInertia, angularVelocity, angularDamping, dt);
        double vx = velocity.x + start.ax * dt;
        double vy = velocity.y + start.ay * dt;
        double omega = angularVelocity + start.alpha * dt;
        if (config.enableLinearVelocityLimit) {
            const double speed = std::hypot(vx, vy);
            if (speed > config.maxLinearSpeed) {
                const double scale = config.maxLinearSpeed / speed;
                vx *= scale;
                vy *= scale;
            }
        }
        if (config.enableAngularVelocityLimit) {
            omega = std::clamp(omega, -static_cast<double>(config.maxAngularSpeed),
                               static_cast<double>(config.maxAngularSpeed));
        }
        velocity = CheckedVector(vx, vy);
        angularVelocity = CheckedFloat(omega);
        start.predictedVelocity = velocity;
        start.predictedAngularVelocity = angularVelocity;
        force = Vector2(0.0f, 0.0f);
        torque = 0.0f;
        return start;
    }

    void RigidBody::IntegratePosition(float deltaTime, const StepStart& start,
                                      double contactVx, double contactVy, double contactOmega) {
        if (isStatic) return;
        // Same expression order as Integrate, so a body without contact
        // impulses lands on bit-identical free-flight positions.
        const double dt = deltaTime;
        const Vector2 nextPosition = CheckedVector(
            position.x + start.velocity.x * dt + 0.5 * start.ax * dt * dt + contactVx * dt,
            position.y + start.velocity.y * dt + 0.5 * start.ay * dt * dt + contactVy * dt);
        const float nextOrientation = CheckedFloat(orientation + start.angularVelocity * dt
            + 0.5 * start.alpha * dt * dt + contactOmega * dt);
        position = nextPosition;
        orientation = nextOrientation;
    }

    void RigidBody::AdvanceKinematic(const Vector2& fromPosition, float fromOrientation, double time) {
        ValidateFinite(fromPosition); ValidateFinite(fromOrientation);
        ValidateFinite(velocity); ValidateFinite(angularVelocity);
        const Vector2 nextPosition = CheckedVector(fromPosition.x + velocity.x * time,
                                                   fromPosition.y + velocity.y * time);
        orientation = CheckedFloat(std::remainder(fromOrientation + angularVelocity * time, 6.283185307179586));
        position = nextPosition;
    }

    // ---- Setters ----

    void RigidBody::SetKinematic(bool enabled) {
        if (enabled && !isStatic) throw std::logic_error("Only a static RigidBody can be kinematic.");
        kinematic = enabled;
    }

    void RigidBody::SetStatic(bool enabled) {
        if (isStatic == enabled) return;
        contactWakeRequested = true;
        velocity = {}; angularVelocity = 0;
        force = {}; torque = 0;
        if (enabled) {
            dynamicMass = mass;
            isStatic = true;
            mass = inverseMass = inertia = inverseInertia = 0;
            return;
        }
        isStatic = false;
        try { SetMass(dynamicMass > 0 ? dynamicMass : material.density * shape->GetArea()); }
        catch (...) { isStatic = true; throw; }
        kinematic = false;
        Wake();
    }

    void RigidBody::Sleep() {
        if (isStatic) return;
        awake = false;
        velocity = {}; angularVelocity = 0;
        force = {}; torque = 0;
    }

    void RigidBody::SetGravityScale(float scale) {
        ValidateFinite(scale);
        if (scale == gravityScale) return;
        gravityScale = scale;
        Wake();
    }

    void RigidBody::SetLinearDamping(float damping) {
        if (!std::isfinite(damping) || damping < 0) throw std::invalid_argument("Damping must be finite and non-negative.");
        linearDamping = damping;
    }

    void RigidBody::SetAngularDamping(float damping) {
        if (!std::isfinite(damping) || damping < 0) throw std::invalid_argument("Damping must be finite and non-negative.");
        angularDamping = damping;
    }

    void RigidBody::SetSurfaceSpeed(float speed) {
        ValidateFinite(speed);
        if (speed == surfaceSpeed) return;
        // Sleeping bodies on the belt feel it start, stop or change speed.
        Wake(); contactWakeRequested = true;
        surfaceSpeed = speed;
    }

    void RigidBody::SetOneWay(bool enabled, const Vector2& localNormal) {
        ValidateFinite(localNormal);
        const double length = std::hypot(double(localNormal.x), double(localNormal.y));
        if (length == 0) throw std::invalid_argument("One-way normal must not be zero.");
        Wake(); contactWakeRequested = true;
        oneWay = enabled;
        oneWayNormal = {static_cast<float>(localNormal.x / length), static_cast<float>(localNormal.y / length)};
    }

    void RigidBody::SetIgnoresOneWay(bool ignores) {
        if (ignores == ignoresOneWay) return;
        Wake(); contactWakeRequested = true;
        ignoresOneWay = ignores;
    }

    void RigidBody::SetCollisionGroup(int group) {
        if (group == collisionGroup) return;
        Wake(); contactWakeRequested = true;
        collisionGroup = group;
    }

    void RigidBody::SetVelocity(const Vector2& v) {
        ValidateFinite(v);
        Wake();
        velocity = v;
    }

    void RigidBody::SetAngularVelocity(float w) {
        ValidateFinite(w);
        Wake();
        angularVelocity = fixedRotation && !isStatic ? 0.0f : w;
    }

    void RigidBody::SetPosition(const Vector2& p) {
        ValidateFinite(p);
        contactWakeRequested = true;
        Wake();
        // A teleport, not a motion to interpolate over.
        position = previousPosition = p;
    }

    void RigidBody::SetOrientation(float o) {
        ValidateFinite(o);
        contactWakeRequested = true;
        Wake();
        orientation = previousOrientation = o;
    }

    void RigidBody::SetMass(float m) {
        if (!std::isfinite(m) || m <= 0.0f) {
            throw std::invalid_argument("RigidBody mass must be positive and finite.");
        }
        if (isStatic) return;
        const float nextInverseMass = 1.0f / m;
        const float nextInertia = shape->GetInertia(m);
        const float nextInverseInertia = 1.0f / nextInertia;
        if (!std::isfinite(nextInverseMass) || nextInverseMass <= 0 ||
            !std::isfinite(nextInertia) || nextInertia <= 0 ||
            !std::isfinite(nextInverseInertia) || nextInverseInertia <= 0) {
            throw std::invalid_argument("RigidBody mass and inertia must have finite positive reciprocals.");
        }
        mass = m;
        Wake();
        inverseMass = nextInverseMass;
        inertia = nextInertia;
        inverseInertia = fixedRotation ? 0.0f : nextInverseInertia;
    }

    void RigidBody::SetFixedRotation(bool enabled) {
        if (fixedRotation == enabled) return;
        if (isStatic) {
            fixedRotation = enabled;
            return;
        }
        const float nextInverseInertia = enabled ? 0.0f : 1.0f / inertia;
        // Bodies leaning on this one feel the change; see SetSensor.
        Wake(); contactWakeRequested = true;
        fixedRotation = enabled;
        inverseInertia = nextInverseInertia;
        if (enabled) angularVelocity = 0;
    }

    void RigidBody::SetCollisionCategoryBits(std::uint32_t bits) {
        Wake(); contactWakeRequested = true;
        collisionCategoryBits = bits;
    }

    void RigidBody::SetSensor(bool enabled) {
        if (sensor == enabled) return;
        // Bodies resting on this one must wake to fall through it (or to be
        // pushed out of it); the contact wake request reaches them next step.
        Wake(); contactWakeRequested = true;
        sensor = enabled;
    }

    void RigidBody::SetCollisionMaskBits(std::uint32_t bits) {
        Wake(); contactWakeRequested = true;
        collisionMaskBits = bits;
    }

    Vector2 RigidBody::GetAcceleration() const {
        return force * inverseMass;
    }

    // ----- Getters ---

    AABB RigidBody::GetAABB() const {
        ValidateFinite(position);
        if (!shape) throw std::invalid_argument("RigidBody bounds require a shape.");
        if (shape->type == ShapeType::CIRCLE) {
            const auto* circle = Detail::As<Circle>(shape.get());
            const double radius = circle ? circle->GetRadius() : 0;
            if (!std::isfinite(radius) || radius <= 0)
                throw std::invalid_argument("RigidBody bounds require a valid circle.");
            return {{StoreBound(DirectedSum(position.x, -radius, false), false),
                     StoreBound(DirectedSum(position.y, -radius, false), false)},
                    {StoreBound(DirectedSum(position.x, radius, true), true),
                     StoreBound(DirectedSum(position.y, radius, true), true)}};
        } else if (shape->type == ShapeType::POLYGON) {
            const auto* polygon = Detail::As<Polygon>(shape.get());
            if (!polygon || polygon->getVertices().size() < 3)
                throw std::invalid_argument("RigidBody bounds require a valid polygon.");
            ValidateFinite(orientation);
            const Detail::CosSin rotation = Detail::CachedCosSin(double(orientation));
            const double cosine = rotation.cosine, sine = rotation.sine;
            double minX = std::numeric_limits<double>::infinity(), minY = minX;
            double maxX = -minX, maxY = -minY;
            // The outward-rounded sums below cost far more than the plain ones
            // here, which are within a few units in the last place of them. So
            // only the outermost corners, and any level with them, are done.
            double lowX = minX, highX = maxX, lowY = minY, highY = maxY, size = 0;
            for (const auto& vertex : polygon->getVertices()) {
                ValidateFinite(vertex);
                const double x = cosine * vertex.x - sine * vertex.y, y = sine * vertex.x + cosine * vertex.y;
                lowX = std::min(lowX, x); highX = std::max(highX, x);
                lowY = std::min(lowY, y); highY = std::max(highY, y);
                size = std::max(size, double(std::abs(vertex.x)) + std::abs(vertex.y));
            }
            const double level = 1e-14 * size;
            for (const auto& vertex : polygon->getVertices()) {
                const double plainX = cosine * vertex.x - sine * vertex.y, plainY = sine * vertex.x + cosine * vertex.y;
                if (plainX <= lowX + level || plainX >= highX - level) {
                    const auto x = AddBounds({position.x, position.x},
                        AddBounds(ProductBounds(cosine, vertex.x), ProductBounds(-sine, vertex.y)));
                    minX = std::min(minX, x.lower); maxX = std::max(maxX, x.upper);
                }
                if (plainY <= lowY + level || plainY >= highY - level) {
                    const auto y = AddBounds({position.y, position.y},
                        AddBounds(ProductBounds(sine, vertex.x), ProductBounds(cosine, vertex.y)));
                    minY = std::min(minY, y.lower); maxY = std::max(maxY, y.upper);
                }
            }
            return {{StoreBound(minX, false), StoreBound(minY, false)},
                    {StoreBound(maxX, true), StoreBound(maxY, true)}};
        } else if (shape->type == ShapeType::CAPSULE) {
            const auto* capsule = Detail::As<Capsule>(shape.get());
            if (!capsule) throw std::invalid_argument("RigidBody bounds require a valid capsule.");
            const float halfLength = capsule->GetHalfLength();
            const double radius = capsule->GetRadius();
            if (!std::isfinite(halfLength) || halfLength < 0 || !std::isfinite(radius) || radius <= 0)
                throw std::invalid_argument("RigidBody bounds require a valid capsule.");
            ValidateFinite(orientation);
            // Spine endpoints +/-h(cos, sin), each rounded outward, then the
            // radius added with directed sums.
            const Detail::CosSin rotation = Detail::CachedCosSin(double(orientation));
            const double cosine = rotation.cosine, sine = rotation.sine;
            const auto extentX = ProductBounds(std::abs(cosine), halfLength);
            const auto extentY = ProductBounds(std::abs(sine), halfLength);
            const double reachX = DirectedSum(extentX.upper, radius, true);
            const double reachY = DirectedSum(extentY.upper, radius, true);
            return {{StoreBound(DirectedSum(position.x, -reachX, false), false),
                     StoreBound(DirectedSum(position.y, -reachY, false), false)},
                    {StoreBound(DirectedSum(position.x, reachX, true), true),
                     StoreBound(DirectedSum(position.y, reachY, true), true)}};
        } else if (IsCompound()) {
            Detail::PartBounds(*this);
            return parts->around;
        }
        throw std::invalid_argument("RigidBody bounds require a supported shape.");
    }

    Vector2 RigidBody::GetVelocityAtPoint(const Vector2& worldPoint) const {
        Vector2 r = worldPoint - position;
        return velocity + Vector2::cross(angularVelocity, r);
    }

    Vector2 RigidBody::GetWorldVector(const Vector2& v) const {
        const Detail::CosSin r = Detail::CachedCosSin(double(orientation));
        return CheckedVector(r.cosine * v.x - r.sine * v.y, r.sine * v.x + r.cosine * v.y);
    }

    Vector2 RigidBody::GetLocalVector(const Vector2& v) const {
        const Detail::CosSin r = Detail::CachedCosSin(double(orientation));
        return CheckedVector(r.cosine * v.x + r.sine * v.y, r.cosine * v.y - r.sine * v.x);
    }

    Vector2 RigidBody::GetWorldPoint(const Vector2& p) const {
        const Detail::CosSin r = Detail::CachedCosSin(double(orientation));
        return CheckedVector(position.x + r.cosine * p.x - r.sine * p.y, position.y + r.sine * p.x + r.cosine * p.y);
    }

    Vector2 RigidBody::GetLocalPoint(const Vector2& p) const {
        const Detail::CosSin r = Detail::CachedCosSin(double(orientation));
        const double x = static_cast<double>(p.x) - position.x, y = static_cast<double>(p.y) - position.y;
        return CheckedVector(r.cosine * x + r.sine * y, r.cosine * y - r.sine * x);
    }

    Vector2 RigidBody::GetInterpolatedPosition(double alpha) const {
        ValidateFinite(alpha);
        return CheckedVector(previousPosition.x + (double(position.x) - previousPosition.x) * alpha,
                             previousPosition.y + (double(position.y) - previousPosition.y) * alpha);
    }

    float RigidBody::GetInterpolatedOrientation(double alpha) const {
        ValidateFinite(alpha);
        // The short way round: orientations wrap.
        return CheckedFloat(previousOrientation
            + std::remainder(double(orientation) - previousOrientation, 6.283185307179586476925) * alpha);
    }

    bool RigidBody::CanCollideWith(const RigidBody& other) const {
        if (collisionGroup != 0 && collisionGroup == other.collisionGroup) return collisionGroup > 0;
        return (collisionCategoryBits & other.collisionMaskBits) != 0u
            && (other.collisionCategoryBits & collisionMaskBits) != 0u;
    }

}
