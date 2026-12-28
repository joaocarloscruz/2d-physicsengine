#include "physics/core/character_controller.h"
#include "physics/core/spatial_queries.h"
#include "physics/core/world.h"
#include "collisions/part_collision.h"
#include "collisions/time_of_impact.h"
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

namespace PhysicsEngine {
namespace {
struct D2 {
    double x = 0, y = 0;
    D2 operator+(D2 o) const { return {x + o.x, y + o.y}; }
    D2 operator-(D2 o) const { return {x - o.x, y - o.y}; }
    D2 operator*(double s) const { return {x * s, y * s}; }
    double dot(D2 o) const { return x * o.x + y * o.y; }
    double length() const { return std::hypot(x, y); }
};
D2 Double(const Vector2& v) { return {v.x, v.y}; }
Vector2 Float(D2 v) { return {static_cast<float>(v.x), static_cast<float>(v.y)}; }
constexpr double Upright = 1.57079632679489661923;
// Steepest contact on which a character already standing stays on an edge.
const double EdgeCosine = std::cos(1.4);

double Approach(double from, double to, double change) {
    return from < to ? std::min(from + change, to) : std::max(from - change, to);
}

void Validate(const CharacterSettings& s) {
    const auto positive = [](float v) { return std::isfinite(v) && v > 0; };
    const auto natural = [](float v) { return std::isfinite(v) && v >= 0; };
    if (!positive(s.width) || !positive(s.height) || s.height < s.width)
        throw std::invalid_argument("A character needs a positive width and a height no smaller than it.");
    if (!natural(s.maxSlope) || s.maxSlope >= 1.4f)
        throw std::invalid_argument("A character's maximum slope must be between 0 and 1.4 radians.");
    if (!natural(s.stepHeight) || !natural(s.walkSpeed) || !natural(s.groundAcceleration)
        || !natural(s.groundDeceleration) || !natural(s.airAcceleration) || !natural(s.gravity)
        || !natural(s.maxFallSpeed) || !natural(s.jumpHeight) || !natural(s.jumpCut) || s.jumpCut > 1
        || s.airJumps < 0 || !natural(s.coyoteTime) || !natural(s.jumpBuffer) || !natural(s.mass) || !natural(s.pushForce))
        throw std::invalid_argument("Character settings must be finite and non-negative, and jumpCut at most 1.");
}
}

struct CharacterController::Hit {
    double time = 1; // share of the path travelled
    D2 normal, point;
    RigidBodyPtr body; // null when nothing was hit
    // Velocity of the obstacle's surface there, belts included.
    D2 surfaceVelocity() const {
        const D2 r = point - Double(body->position);
        D2 v = Double(body->velocity) + D2{-r.y, r.x} * double(body->angularVelocity);
        if (body->IsStatic() && !body->IsKinematic()) v = {};
        return v + D2{normal.y, -normal.x} * double(body->GetSurfaceSpeed());
    }
};

// The obstacles around the character for one update, and casts against them.
struct CharacterController::Sweep {
    struct Obstacle {
        RigidBodyPtr body;
        Detail::CcdProxy proxy;
        Detail::CcdPose pose;
        bool oneWay = false;
        D2 up;
    };
    std::vector<Obstacle> obstacles;
    Detail::CcdProxy capsule;
    double radius, half; // half the distance between the cap centres
    double skin, tolerance, cosine;
    const RigidBody* ignored = nullptr;

    Sweep(const CharacterController& c, D2 at, D2 reach) {
        radius = 0.5 * c.settings.width;
        half = 0.5 * (double(c.settings.height) - c.settings.width);
        skin = 0.02 * radius;
        tolerance = 0.02 * skin;
        cosine = std::cos(double(c.settings.maxSlope)) - 1e-4;
        Detail::MakeCcdProxy(*c.body->shape, capsule);
        AABB box;
        box.min = Float(at - reach - D2{radius, radius + half});
        box.max = Float(at + reach + D2{radius, radius + half});
        std::vector<std::size_t> near;
        const Detail::Region region(Float(at), Float(at), std::hypot(reach.x + radius, reach.y + radius + half) + 1e-6 * (std::abs(at.x) + std::abs(at.y)));
        for (const RigidBodyPtr& other : c.world->getBodies()) {
            if (!region.mayTouch(*other) || other == c.body || other->IsSensor() || other == c.dropping || !c.body->CanCollideWith(*other)
                || !other->GetAABB().IsOverlapping(box) || (c.filter && !c.filter(*other))) continue;
            Obstacle obstacle;
            obstacle.body = other;
            obstacle.pose = {other->position.x, other->position.y, other->orientation};
            if (other->IsOneWay()) {
                obstacle.oneWay = true;
                obstacle.up = Double(other->GetWorldVector(other->GetOneWayNormal()));
                const double face = Detail::Support(*other, Float(obstacle.up));
                const double sole = at.dot(obstacle.up) - half * std::abs(obstacle.up.y) - radius;
                if (other != c.ground && sole < face - 2 * skin) continue; // passing through
            }
            Detail::PartsNear(*other, box, near);
            for (const std::size_t i : near)
                if (Detail::MakePartProxy(*other->shape, i, obstacle.proxy))
                    obstacles.push_back(obstacle);
        }
    }

    Detail::CcdSeparation gap(const Obstacle& o, D2 at) const {
        return Detail::ComputeSeparation(o.proxy, o.pose, capsule, {at.x, at.y, Upright});
    }

    Hit cast(D2 from, D2 path) const {
        Hit best;
        const double length = path.length();
        if (length < 1e-9) return best;
        for (const Obstacle& o : obstacles) {
            if (o.body.get() == ignored) continue;
            Detail::CcdSeparation s = gap(o, from);
            double time = 0;
            if (s.distance <= skin + tolerance) {
                // The gap between convex shapes is a convex function of the
                // path, so one that does not close now never will.
                if (s.normalX * path.x + s.normalY * path.y >= -1e-6 * length) continue;
            } else {
                if (s.distance > skin + tolerance + length) continue;
                const auto toi = Detail::TimeOfImpact(o.proxy, {o.pose, 0, 0, 0}, capsule,
                    {{from.x, from.y, Upright}, path.x, path.y, 0}, 1, skin, tolerance);
                if (toi.state == Detail::CcdToi::State::Separated) continue;
                time = toi.time;
                s = toi.separation;
            }
            if (best.body && time >= best.time) continue;
            if (o.oneWay && s.normalX * o.up.x + s.normalY * o.up.y < 0.5) continue;
            best.time = time;
            best.normal = {s.normalX, s.normalY};
            best.point = {s.ax, s.ay};
            best.body = o.body;
        }
        return best;
    }

    // Out of what moved into it, or what it was placed in.
    D2 resolve(D2 at) const {
        const D2 start = at;
        for (int i = 0; i < 8; ++i) {
            double worst = tolerance;
            D2 push;
            for (const Obstacle& o : obstacles) {
                const auto s = gap(o, at);
                if (o.oneWay && s.normalX * o.up.x + s.normalY * o.up.y < 0.5) continue;
                // Crates leaning on it are the solver's business until deep.
                const double depth = skin - s.distance - (o.body->IsStatic() ? 0 : 5 * skin);
                if (depth <= worst) continue;
                worst = depth;
                push = D2{s.normalX, s.normalY} * depth;
            }
            if (worst <= tolerance) break;
            at = at + push;
        }
        return at - start;
    }

    // Whether it can stand on what it hit, and the normal to walk along. An
    // edge counts as its flat top when `edges` is set.
    bool standable(Hit& hit, bool edges) const {
        if (!hit.body) return false;
        if (hit.normal.y >= cosine) return true;
        if (!edges || hit.normal.y < EdgeCosine) return false;
        const double x = hit.point.x - std::copysign(0.05 * radius, hit.normal.x);
        const auto top = RayCast(*hit.body, Float({x, hit.point.y + 0.15 * radius}), Float({x, hit.point.y - 0.15 * radius}));
        if (!top || top->normal.y < cosine) return false;
        hit.normal = Double(top->normal);
        return true;
    }
};

CharacterController::CharacterController(World& world, const Vector2& position, const CharacterSettings& settings)
    : world(&world), settings(settings) {
    Validate(settings);
    const float radius = 0.5f * settings.width;
    body = std::make_shared<RigidBody>(Capsule(std::max(0.5f * (settings.height - settings.width), 0.0f), radius),
                                       Material{1.0f, 0.0f, 0.0f, 0.0f}, position, true);
    body->SetOrientation(static_cast<float>(Upright));
    body->SetKinematic(true);
    world.addBody(body);
}

void CharacterController::move(float next) {
    if (!std::isfinite(next)) throw std::invalid_argument("Character direction must be finite.");
    direction = std::clamp(next, -1.0f, 1.0f);
}
void CharacterController::jump() {
    // Survives at least the next update, however short the buffer.
    buffered = std::max(settings.jumpBuffer, 1e-6f);
    held = true;
}
void CharacterController::releaseJump() {
    if (rising && velocity.y > 0) velocity.y *= settings.jumpCut;
    rising = held = false;
}
void CharacterController::dropThrough() {
    if (!grounded || !ground->IsOneWay()) return;
    dropping = ground;
    dropTimer = 0.3f;
    takeOff();
    coyote = 0;
}

Vector2 CharacterController::getPosition() const { return body->GetPosition(); }
Vector2 CharacterController::getFeet() const {
    return body->GetPosition() - Vector2{0, 0.5f * settings.height};
}
void CharacterController::teleport(const Vector2& position) {
    body->SetPosition(position);
    body->SetVelocity({});
    grounded = rising = false;
    ground.reset();
    dropping.reset();
    velocity = groundVelocity = groundNormal = {};
    drift = coyote = buffered = landingSpeed = 0;
    wall = 0;
}
void CharacterController::setVelocity(const Vector2& next) {
    if (!std::isfinite(next.x) || !std::isfinite(next.y)) throw std::invalid_argument("Character velocity must be finite.");
    const Vector2 relative = next - groundVelocity;
    if (grounded && relative.dot(groundNormal) <= 1e-3f) {
        velocity = {relative.x, 0};
        return;
    }
    if (grounded) takeOff();
    coyote = 0;
    rising = false;
    velocity = next;
}
void CharacterController::setSettings(const CharacterSettings& next) {
    Validate(next);
    if (next.width != settings.width || next.height != settings.height)
        throw std::invalid_argument("A character's size is fixed when it is built.");
    settings = next;
}

void CharacterController::takeOff() {
    if (!grounded) return;
    // It keeps the speed of what it stood on, and steers relative to it.
    velocity = velocity + groundVelocity;
    drift = groundVelocity.x;
    groundVelocity = groundNormal = {};
    ground.reset();
    grounded = false;
}

void CharacterController::land(const Hit& hit, bool impact) {
    const D2 surface = hit.surfaceVelocity();
    const D2 relative = Double(velocity) + (impact ? D2{} : Double(groundVelocity)) - surface;
    if (impact) {
        landingSpeed = static_cast<float>(std::max(0.0, -relative.dot(hit.normal)));
        velocity = {static_cast<float>(relative.dot({hit.normal.y, -hit.normal.x})), 0};
        if (!hit.body->IsStatic())
            hit.body->ApplyImpulseAt({0, -settings.mass * landingSpeed}, Float(hit.point));
    }
    grounded = true;
    rising = false;
    ground = hit.body;
    groundNormal = Float(hit.normal);
    groundVelocity = Float(surface);
}

void CharacterController::update(float deltaTime) {
    if (!std::isfinite(deltaTime) || deltaTime <= 0)
        throw std::invalid_argument("Character update needs a positive, finite time step.");
    const double dt = deltaTime;
    jumped = false;
    landingSpeed = 0;
    if (dropping && (dropTimer -= deltaTime) <= 0) dropping.reset();
    // What it stood on may have left the world.
    if (grounded && std::find(world->getBodies().begin(), world->getBodies().end(), ground) == world->getBodies().end()) takeOff();

    const D2 origin = Double(body->GetPosition());
    const double fastest = std::max({std::hypot(double(velocity.x), double(velocity.y)), double(settings.walkSpeed),
        std::sqrt(2.0 * settings.gravity * settings.jumpHeight)}) + settings.gravity * dt + settings.groundAcceleration * dt;
    const double snap = std::max(double(settings.stepHeight), fastest * dt * std::tan(double(settings.maxSlope))) + 0.05 * settings.width;
    const double reach = fastest * dt + snap + Double(groundVelocity).length() * dt * 2 + settings.width;
    Sweep sweep(*this, origin, {reach, reach});
    D2 at = origin + sweep.resolve(origin);

    // Touching ground from the air without closing in on it this step.
    if (!grounded) {
        Hit below = sweep.cast(at, {0, -2 * sweep.skin});
        if (sweep.standable(below, false) && (Double(velocity) - below.surfaceVelocity()).dot(below.normal) <= 1e-6) land(below, true);
    }

    // Steering.
    const double wanted = double(direction) * settings.walkSpeed;
    if (grounded) {
        const bool braking = direction == 0 || wanted * velocity.x < 0 || std::abs(velocity.x) > std::abs(wanted);
        velocity.x = static_cast<float>(Approach(velocity.x, wanted, dt * (braking ? settings.groundDeceleration : settings.groundAcceleration)));
        velocity.y = 0;
    } else {
        // Speed beyond its own, from a launch or a dash, is not braked by
        // holding the same way.
        const double own = double(velocity.x) - drift;
        if (direction == 0 || own * direction < std::abs(wanted))
            velocity.x = static_cast<float>(drift + Approach(own, wanted, dt * settings.airAcceleration));
    }

    // Jumping.
    if (buffered > 0) {
        const bool fromGround = grounded || coyote > 0;
        if (fromGround || airJumpsLeft > 0) {
            if (!fromGround) --airJumpsLeft;
            const float speed = std::sqrt(2 * settings.gravity * settings.jumpHeight);
            if (grounded && !ground->IsStatic())
                ground->ApplyImpulseAt({0, -settings.mass * speed}, Float(at - D2{0, sweep.half + sweep.radius}));
            const float lift = std::max(groundVelocity.y, 0.0f);
            takeOff();
            velocity.y = speed + lift;
            jumped = rising = true;
            buffered = coyote = 0;
            if (!held) releaseJump();
        } else {
            buffered -= deltaTime;
        }
    }

    // The path of this step.
    D2 left;
    if (grounded) {
        left = D2{groundNormal.y, -groundNormal.x} * (velocity.x * dt);
    } else {
        const double before = velocity.y;
        double after = before - settings.gravity * dt;
        if (after < -double(settings.maxFallSpeed)) after = std::min(before, -double(settings.maxFallSpeed));
        velocity.y = static_cast<float>(after);
        if (after <= 0) rising = false;
        left = {velocity.x * dt, 0.5 * (before + after) * dt};
    }
    const bool ascending = left.y > 0;

    std::vector<const RigidBody*> pushed;
    std::vector<D2> faces;
    // Shoves a dynamic body in the way, at most to the character's own speed.
    const auto push = [&](const Hit& hit, D2 own) {
        if (hit.body->IsStatic() || std::find(pushed.begin(), pushed.end(), hit.body.get()) != pushed.end()) return;
        pushed.push_back(hit.body.get());
        const D2 r = hit.point - Double(hit.body->position);
        const double turn = r.x * hit.normal.y - r.y * hit.normal.x;
        const double inverse = hit.body->inverseMass + hit.body->inverseInertia * turn * turn;
        const double closing = (hit.surfaceVelocity() - own).dot(hit.normal);
        if (inverse <= 0 || closing <= 0) return;
        hit.body->ApplyImpulseAt(Float(hit.normal * -std::min(closing / inverse, settings.pushForce * dt)), Float(hit.point));
    };

    for (int i = 0; i < 6 && left.length() > 1e-7; ++i) {
        Hit hit = sweep.cast(at, left);
        at = at + left * hit.time;
        if (!hit.body) break;
        left = left * (1 - hit.time);
        const D2 tangent{hit.normal.y, -hit.normal.x};

        if (sweep.standable(hit, false)) {
            if (grounded) {
                left = tangent * std::copysign(left.length(), left.x);
                groundNormal = Float(hit.normal);
            } else {
                land(hit, true);
                left = tangent * left.dot(tangent);
            }
        } else if (grounded) {
            const double way = left.x > 0 ? 1 : -1;
            // A ledge: up, over and down onto it.
            if (settings.stepHeight > 0 && hit.body->IsStatic() && left.x != 0) {
                const D2 raised = at + D2{0, settings.stepHeight * sweep.cast(at, {0, settings.stepHeight}).time};
                const double least = 0.03 * sweep.radius + sweep.skin, over = std::max(std::abs(left.x), least);
                const double done = over * sweep.cast(raised, {way * over, 0}).time;
                if (raised.y - at.y > sweep.skin && done >= least * 0.99) {
                    const D2 above = raised + D2{way * done, 0}, down{0, at.y - raised.y};
                    Hit top = sweep.cast(above, down);
                    if (sweep.standable(top, true)) {
                        at = above + down * top.time;
                        groundNormal = Float(top.normal);
                        break;
                    }
                }
            }
            push(hit, Double(velocity) + Double(groundVelocity));
            // Blocked, or following what it pushes.
            const double along = hit.surfaceVelocity().x - groundVelocity.x;
            velocity.x = static_cast<float>(way > 0 ? std::clamp(along, 0.0, std::max(double(velocity.x), 0.0))
                                                    : std::clamp(along, std::min(double(velocity.x), 0.0), 0.0));
            break;
        } else {
            push(hit, Double(velocity));
            D2 face = hit.normal;
            // Steering into a slope too steep to stand on does not climb it.
            if (face.y > 0 && !ascending && (left - face * left.dot(face)).y > 0) face = {std::copysign(1.0, face.x), 0};
            const D2 relative = Double(velocity) - hit.surfaceVelocity();
            const double into = relative.dot(face);
            if (into < 0) velocity = Float(Double(velocity) - face * into);
            if (hit.normal.y < -0.5) rising = false;
            left = left - face * left.dot(face);
            bool wedged = false;
            for (const D2& other : faces)
                if (left.dot(other) < -1e-9) {
                    wedged = true;
                    // Stuck between two slopes: it can at least jump out.
                    if (other.y > 0 && hit.normal.y > 0) coyote = std::max(coyote, 2 * deltaTime);
                }
            faces.push_back(face);
            if (wedged) break;
        }
    }

    // Keep to the ground over dips, crests and steps down.
    if (grounded) {
        Hit below = sweep.cast(at, {0, -snap});
        if (sweep.standable(below, true)) {
            at = at + D2{0, -snap * below.time};
            land(below, false);
        } else {
            takeOff();
        }
    }
    // Ride what it stands on.
    if (grounded) {
        const D2 carry = Double(groundVelocity) * dt;
        sweep.ignored = ground.get();
        at = at + carry * sweep.cast(at, carry).time;
        sweep.ignored = nullptr;
        if (!ground->IsStatic())
            ground->ApplyForceAt({0, -settings.mass * settings.gravity}, Float(at - carry - D2{0, sweep.half + sweep.radius}));
        coyote = settings.coyoteTime;
        airJumpsLeft = settings.airJumps;
    } else if (coyote > 0) {
        coyote -= deltaTime;
    }

    wall = 0;
    for (const auto& o : sweep.obstacles) {
        if (o.oneWay || !o.body->IsStatic()) continue;
        const auto s = sweep.gap(o, at);
        if (s.distance > 4 * sweep.skin || std::abs(s.normalX) < 0.95) continue;
        const int side = s.normalX > 0 ? -1 : 1;
        if (wall == 0 || side * direction > 0) wall = side;
    }

    body->SetVelocity(Float((at - origin) * (1 / dt)));
}
}
