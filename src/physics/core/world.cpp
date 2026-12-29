#include "physics/core/world.h"
#include "experimental_world_step.h"
#include "trig_cache.h"
#include "physics/core/collisions/collision_resolver.h"
#include "physics/core/collisions/broad_phase/sweep_and_prune.h"
#include "physics/core/collisions/continuous_collision.h"
#include "collisions/continuous_collision_detail.h"
#include "collisions/time_of_impact.h"
#include "collisions/part_collision.h"
#include "physics/core/compound_shape.h"
#include "physics/math/matrix2x2.h"
#include <utility>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <numeric>
#include <limits>
#include <tuple>
#include <array>
#include <typeinfo>

namespace PhysicsEngine {

namespace {
// The velocity limits are applied when velocities integrate, before the
// solve; joint and contact impulses (a stiff MouseJoint drag, a CCD impact
// or bounce) can then push a body past them. Called after those impulses.
// A velocity inside the limits is left untouched, bit for bit.
// std::hypot, without the call for a vector along an axis (gravity).
double Length(double x, double y) {
    return x == 0 ? std::abs(y) : y == 0 ? std::abs(x) : std::hypot(x, y);
}
// False only if hypot(x, y) is certainly within limit; true decides nothing.
bool MayExceed(double x, double y, double limit) {
    return !(std::abs(x) + std::abs(y) <= 0.999 * limit);
}
// std::remainder(angle, 2 pi), which leaves an angle within half a turn alone.
float WrapAngle(float angle) {
    return std::abs(angle) <= 3.1415f ? angle : std::remainder(angle, 6.283185307179586f);
}

void ReapplyVelocityLimits(RigidBody& body, const SimulationConfig& config) {
    if (body.IsStatic() || !body.IsAwake()) return;
    if (config.enableLinearVelocityLimit && MayExceed(body.velocity.x, body.velocity.y, config.maxLinearSpeed)) {
        const double speed = std::hypot(double(body.velocity.x), double(body.velocity.y));
        if (speed > config.maxLinearSpeed) {
            const double scale = config.maxLinearSpeed / speed;
            body.velocity = {static_cast<float>(body.velocity.x * scale), static_cast<float>(body.velocity.y * scale)};
        }
    }
    if (config.enableAngularVelocityLimit && std::abs(body.angularVelocity) > config.maxAngularSpeed)
        body.angularVelocity = std::clamp(body.angularVelocity, -config.maxAngularSpeed, config.maxAngularSpeed);
}
}

World::ContactKey World::ContactKey::From(const RigidBody* bodyA, const RigidBody* bodyB) {
    const std::uint64_t idA = bodyA->GetId();
    const std::uint64_t idB = bodyB->GetId();
    return idA < idB ? ContactKey{idA, idB} : ContactKey{idB, idA};
}

World::ContactKey World::ContactKey::From(const CollisionManifold& manifold) {
    ContactKey key = From(manifold.A, manifold.B);
    const bool inOrder = key.first == manifold.A->GetId();
    const std::uint32_t low = inOrder ? manifold.partA : manifold.partB;
    const std::uint32_t high = inOrder ? manifold.partB : manifold.partA;
    key.parts = low << 16 | high;
    return key;
}

bool World::ContactKey::contains(std::uint64_t bodyId) const {
    return first == bodyId || second == bodyId;
}

bool World::ContactKey::operator==(const ContactKey& other) const {
    return first == other.first && second == other.second && parts == other.parts;
}

std::size_t World::ContactKeyHash::operator()(const ContactKey& key) const {
    const std::size_t firstHash = std::hash<std::uint64_t>{}(key.first);
    const std::size_t secondHash = std::hash<std::uint64_t>{}(key.second);
    return firstHash ^ (secondHash << 1) ^ (static_cast<std::size_t>(key.parts) * 0x9E3779B1u);
}

namespace {
    void CanonicalizeManifold(CollisionManifold& manifold) {
        if (manifold.A->GetId() > manifold.B->GetId()) {
            std::swap(manifold.A, manifold.B);
            std::swap(manifold.partA, manifold.partB);
            manifold.normal = manifold.normal * -1.0f;
        }
    }

    // Ends are collected from a hash map, whose order depends on the body
    // ids; sorting them by pair key makes the order depend only on the pairs.
    template <class Events>
    void SortByPair(Events& events, std::size_t first) {
        std::sort(events.begin() + static_cast<std::ptrdiff_t>(first), events.end(), [](const auto& x, const auto& y) {
            return std::tie(x.event.bodyAId, x.event.bodyBId, x.event.partA, x.event.partB)
                < std::tie(y.event.bodyAId, y.event.bodyBId, y.event.partA, y.event.partB);
        });
    }

    bool HasSensor(const CollisionPair& pair) {
        return pair.first->IsSensor() || pair.second->IsSensor();
    }

    // Drops the candidates that do not collide, in place and in order. A pair
    // with exactly one sensor that passes filtering moves to sensorPairs
    // instead: it is tested for overlap after the step and never solved.
    template <class Filter>
    void SplitCandidates(std::vector<CollisionPair>& pairs, std::vector<CollisionPair>& sensorPairs,
                         const Filter& passes) {
        sensorPairs.clear();
        pairs.erase(std::remove_if(pairs.begin(), pairs.end(), [&](const CollisionPair& pair) {
            if (!passes(pair)) return true;
            if (!HasSensor(pair)) return false;
            if (pair.first->IsSensor() != pair.second->IsSensor()) sensorPairs.push_back(pair);
            return true;
        }), pairs.end());
    }

    // One pair of parts of a candidate pair (0 and 0 unless a compound).
    struct Piece { std::size_t pair; std::uint16_t a, b; };
    // The part pairs whose bounds come within margin of each other.
    void AddPieces(const CollisionPair& pair, std::size_t index, float margin, std::vector<Piece>& pieces) {
        if (!pair.first->IsCompound() && !pair.second->IsCompound()) {
            pieces.push_back({index, 0, 0});
            return;
        }
        // Each part of the body with fewer looks its neighbours up in the other.
        const bool swap = pair.first->GetPartCount() > pair.second->GetPartCount();
        const RigidBody& few = swap ? *pair.second : *pair.first;
        const RigidBody& many = swap ? *pair.first : *pair.second;
        const std::size_t start = pieces.size();
        thread_local std::vector<std::size_t> near;
        for (std::size_t i = 0; i < few.GetPartCount(); ++i) {
            AABB grown = Detail::PartBounds(few)[i];
            grown.min = grown.min - Vector2{margin, margin};
            grown.max = grown.max + Vector2{margin, margin};
            Detail::PartsNear(many, grown, near);
            for (const std::size_t j : near)
                pieces.push_back({index, static_cast<std::uint16_t>(swap ? j : i), static_cast<std::uint16_t>(swap ? i : j)});
        }
        if (swap) std::sort(pieces.begin() + static_cast<std::ptrdiff_t>(start), pieces.end(),
            [](const Piece& a, const Piece& b) { return a.a != b.a ? a.a < b.a : a.b < b.b; });
    }
    CollisionManifold CheckPiece(const CollisionPair& pair, const Piece& piece, float margin) {
        if (pair.first->IsStatic() && pair.second->IsStatic()) return {};
        return Detail::CheckParts(pair.first.get(), piece.a, pair.second.get(), piece.b, margin);
    }

    // A reused buffer at the given size, with what it held before.
    template <class T>
    std::vector<T>& Sized(std::vector<T>& buffer, std::size_t size) {
        buffer.resize(size);
        return buffer;
    }
    // The same with every element set to value.
    template <class T>
    std::vector<T>& Filled(std::vector<T>& buffer, std::size_t size, const T& value = T{}) {
        buffer.assign(size, value);
        return buffer;
    }
    struct PointSpeeds { double normal[2]{}, tangent[2]{}; };
}

// Per-step working vectors kept between steps, so their (large) buffers are
// reused instead of being reallocated and faulted in every step.
struct World::StepScratch {
    struct Entry { ContactKey key; CollisionManifold manifold; };
    std::vector<Piece> pieces;
    // Index of each candidate pair's first entry, and one past the last.
    std::vector<std::size_t> firstEntry;
    static constexpr std::size_t NoEntry = std::numeric_limits<std::size_t>::max();
    struct EndContact { ContactKey key; CollisionManifold manifold; const CollisionPair* pair; std::size_t entry; };
    // What each CCD impact did, in the order of advanceCcd's result.
    struct Impact { double approachSpeed = 0, impulse = 0; };
    std::vector<Impact> impactReports;
    std::vector<Entry> entries;
    // Narrow-phase result of each candidate pair (stepSpeculative).
    std::vector<CollisionManifold> manifolds;
    // A CCD impact and what else its body touches there (advanceCcd).
    std::vector<CollisionManifold> ccdSurroundings;
    std::vector<ContactConstraint> constraints, endConstraints;
    std::vector<ContactImpulseCache> endCaches;
    std::vector<EndContact> ended;
    // This step's sensor candidates (see SplitCandidates).
    std::vector<CollisionPair> sensorPairs;
    // Body poses when advanceCcd returned (see sweepCcdCorrections).
    std::vector<Vector2> ccdPositions;
    std::vector<float> ccdAngles;
    // Start-of-step poses that advanceCcd sweeps from (see recordCcdStart).
    std::vector<Vector2> ccdStarts;
    std::vector<float> ccdStartAngles;
    // This step's CCD shapes (advanceCcd builds them, sweepCcdCorrections
    // reuses them), one per part, with each body's first part and one past the
    // last; sweepable is false for a shape CCD cannot represent.
    std::vector<std::size_t> ccdFirstPart;
    std::vector<Detail::CcdProxy> ccdProxies;
    std::vector<char> ccdSweepable;

    // stepSpeculative: by body.
    std::vector<Vector2> guardPositions, guardFree;
    std::vector<float> guardAngles, margins;
    std::vector<RigidBody::StepStart> start, sub;
    std::vector<AABB> knownBounds;
    std::vector<char> integrated, knownBound, substepped, sizeLimitKnown, swung, mayImpact;
    std::vector<double> sizeLimits, loads;
    std::vector<std::size_t> islandOfBody;
    // By contact.
    std::vector<char> touchingStart, closing, solved;
    std::vector<std::array<double, 2>> bounces;
    std::vector<float> approachSpeeds;
    std::vector<double> stepImpulses, work;
    std::vector<PointSpeeds> speeds;
    // Islands, and the groups of them that are solved together.
    struct Group {
        std::vector<ContactConstraint*> contacts, positionContacts;
        std::vector<IJoint*> joints; // the world owns them
    };
    std::vector<Island> islands;
    std::vector<char> awakeIsland, groupSubstepped;
    std::vector<std::size_t> parent, groupOfRoot;
    std::vector<Group> groups;
    // buildIslands.
    std::vector<std::size_t> dynamicIndex, parents, islandIndex;
    std::vector<RigidBody*> dynamicBodies;
};

double Detail::Support(const RigidBody& body, const Vector2& direction) {
    if (body.IsCompound()) {
        double best = -std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < body.GetPartCount(); ++i)
            best = std::max(best, Support(*PartBody(body, i), direction));
        return best;
    }
    const double center = double(body.position.x) * direction.x + double(body.position.y) * direction.y;
    if (body.shape->type == ShapeType::CIRCLE) return center + body.shape->GetRadius();
    const Detail::CosSin rotation = Detail::CachedCosSin(double(body.orientation));
    // The direction in the body's frame.
    const double x = rotation.cosine * direction.x + rotation.sine * direction.y;
    const double y = rotation.cosine * direction.y - rotation.sine * direction.x;
    if (body.shape->type == ShapeType::CAPSULE) {
        const auto& capsule = static_cast<const Capsule&>(*body.shape);
        return center + std::abs(x) * capsule.GetHalfLength() + capsule.GetRadius();
    }
    double best = -std::numeric_limits<double>::infinity();
    for (const auto& v : static_cast<const Polygon&>(*body.shape).getVertices()) best = std::max(best, x * v.x + y * v.y);
    return center + best;
}

namespace {
using Detail::Support;

// Whether a world point is inside the polygon grown by tolerance on each face.
bool NearPolygon(const RigidBody& body, const Vector2& point, double tolerance) {
    const Detail::CosSin rotation = Detail::CachedCosSin(double(body.orientation));
    const double dx = double(point.x) - body.position.x, dy = double(point.y) - body.position.y;
    const double x = rotation.cosine * dx + rotation.sine * dy, y = rotation.cosine * dy - rotation.sine * dx;
    const auto& vertices = static_cast<const Polygon&>(*body.shape).getVertices();
    double area = 0; // outlines may wind either way
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const Vector2& a = vertices[i];
        const Vector2& b = vertices[(i + 1) % vertices.size()];
        area += double(a.x) * b.y - double(a.y) * b.x;
    }
    const double winding = area < 0 ? -1.0 : 1.0;
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const Vector2& a = vertices[i];
        const Vector2& b = vertices[(i + 1) % vertices.size()];
        const double ex = double(b.x) - a.x, ey = double(b.y) - a.y;
        if (winding * (ey * (x - a.x) - ex * (y - a.y)) > tolerance * std::hypot(ex, ey)) return false;
    }
    return true;
}
}

std::vector<char> World::seamContacts(const std::vector<CollisionManifold>& manifolds) const {
    // A body sliding over a floor built from several flush static bodies
    // reaches the hidden side (or the corner) of the next one while a hair of
    // overlap, or its roundness, makes that side the pair's best separating
    // direction. The contact would stop or trip it on a flat surface. It
    // cannot be a real obstacle if the whole next body lies behind the face
    // the mover already rests on: a step up, a wall or a ramp rises above
    // that face and keeps its contact.
    std::vector<char> seams(manifolds.size(), 0);
    constexpr std::size_t none = std::numeric_limits<std::size_t>::max();
    // Contacts of each mover with static polygons, as linked lists.
    std::vector<std::size_t> last(bodies.size(), none), previous(manifolds.size(), none);
    std::vector<std::size_t> movers; // those with at least two
    const auto fixedBody = [&](std::size_t m) -> const RigidBody& {
        return manifolds[m].A->IsStatic() ? *manifolds[m].A : *manifolds[m].B;
    };
    // The part of it that this contact is with.
    const auto fixedPart = [&](std::size_t m) -> const RigidBody& {
        return *Detail::PartBody(fixedBody(m), manifolds[m].A->IsStatic() ? manifolds[m].partA : manifolds[m].partB);
    };
    // Outward from the static body (manifold normals point from A to B).
    const auto outward = [&](std::size_t m) {
        return manifolds[m].A->IsStatic() ? manifolds[m].normal : manifolds[m].normal * -1.0f;
    };
    for (std::size_t m = 0; m < manifolds.size(); ++m) {
        const CollisionManifold& manifold = manifolds[m];
        if (!manifold.hasCollision || manifold.A->IsStatic() == manifold.B->IsStatic()) continue;
        if (fixedPart(m).shape->type != ShapeType::POLYGON) continue;
        const std::size_t mover = bodyIndex(manifold.A->IsStatic() ? manifold.B : manifold.A);
        if (last[mover] != none && previous[last[mover]] == none) movers.push_back(mover);
        previous[m] = last[mover];
        last[mover] = m;
    }
    const double tolerance = std::max(0.25 * simulationConfig.penetrationSlop, 1e-6);
    std::vector<std::size_t> surface; // contacts whose bodies continue the support's face
    for (const std::size_t mover : movers) {
        for (std::size_t support = last[mover]; support != none; support = previous[support]) {
            if (seams[support]) continue;
            const RigidBody& floor = fixedBody(support);
            const Vector2 up = outward(support);
            const double level = Support(fixedPart(support), up) + tolerance;
            surface.assign(1, support);
            // A fast body reaches past the next tile, so grow the surface
            // from neighbour to neighbour.
            for (std::size_t n = 0; n < surface.size(); ++n) {
                const RigidBody& neighbour = fixedPart(surface[n]);
                for (std::size_t m = last[mover]; m != none; m = previous[m]) {
                    if (seams[m] || std::find(surface.begin(), surface.end(), m) != surface.end()) continue;
                    const RigidBody& next = fixedBody(m);
                    // Platforms moving apart or past each other share no surface.
                    if (!(floor.velocity == next.velocity) || floor.angularVelocity != next.angularVelocity) continue;
                    const CollisionManifold& c = manifolds[m];
                    // Across a speculative gap the reported point is on the
                    // mover or halfway; look at the static surface as well.
                    const Vector2 side = outward(m);
                    bool near = true;
                    for (std::uint8_t i = 0; near && i < std::max<std::uint8_t>(c.contactCount, 1); ++i) {
                        const Vector2 point = c.contactCount ? c.contacts[i].position : c.contactPoint;
                        const float gap = std::max(c.contactCount ? -c.contacts[i].penetration : -c.penetration, 0.0f);
                        near = NearPolygon(neighbour, point, tolerance)
                            || (gap > 0 && (NearPolygon(neighbour, point - side * (0.5f * gap), tolerance)
                                            || NearPolygon(neighbour, point - side * gap, tolerance)));
                    }
                    if (!near || Support(fixedPart(m), up) > level) continue;
                    surface.push_back(m);
                    // The same face, continued, stays a contact of its own.
                    if (up.dot(side) <= 0.9999f) seams[m] = 1;
                }
            }
        }
    }
    return seams;
}

World::World() : World(SimulationConfig{}) {}

World::World(const SimulationConfig& config)
    : simulationConfig(config),
      broadPhase(std::make_unique<SweepAndPrune>()) {
    simulationConfig.Validate();
}

World::~World() {}

void World::requireMutationAllowed() const {
    if (stepping && !dispatchingEvents)
        throw std::logic_error("World structure cannot change during integration or solving.");
}

void World::addBody(RigidBodyPtr body) {
    requireMutationAllowed();
    if (!body) throw std::invalid_argument("Body cannot be null.");
    if (body && std::find(bodies.begin(), bodies.end(), body) == bodies.end()) {
        bodies.push_back(body);
    }
}

void World::removeBody(RigidBodyPtr body) {
    requireMutationAllowed();
    for (const auto& joint : joints) {
        if (joint->getBodyA() == body || joint->getBodyB() == body) {
            joint->getBodyA()->Wake(); joint->getBodyB()->Wake();
        }
    }
    joints.erase(std::remove_if(joints.begin(), joints.end(), [&body](const JointPtr& joint) {
        return joint->getBodyA() == body || joint->getBodyB() == body;
    }), joints.end());
    bodies.erase(std::remove(bodies.begin(), bodies.end(), body), bodies.end());

    forceRegistry.erase(std::remove_if(forceRegistry.begin(), forceRegistry.end(), 
        [body](const ForceRegistration& reg) {
            return reg.body == body;
        }), forceRegistry.end());

    if (body) {
        const std::uint64_t bodyId = body->GetId();
        for (auto it = contactCache.begin(); it != contactCache.end();) {
            if (it->first.contains(bodyId)) {
                if (it->second.touchingStep == touchingStamp) --touchingCount;
                it = contactCache.erase(it);
            } else {
                ++it;
            }
        }
        potentialCollisions.erase(std::remove_if(potentialCollisions.begin(),
            potentialCollisions.end(), [&body](const CollisionPair& pair) {
                return pair.first == body || pair.second == body;
            }), potentialCollisions.end());
        endContacts(bodyId);
    }
    dispatchEvents();
}

void World::clearBodies() {
    requireMutationAllowed();
    joints.clear();
    for (const auto& body : bodies) {
        endContacts(body->GetId());
    }
    bodies.clear();
    forceRegistry.clear();
    universalForceRegistry.clear();
    potentialCollisions.clear();
    contactCache.clear();
    heldPairs.clear();
    touchingCount = 0;
    dispatchEvents();
}

void World::addForce(RigidBodyPtr body, std::unique_ptr<IForceGenerator> generator) {
    requireMutationAllowed();
    if (!body || !generator) throw std::invalid_argument("Force registration requires a body and generator.");
    body->Wake();
    this->forceRegistry.push_back({body, std::move(generator)});
}

void World::addUniversalForce(std::unique_ptr<IForceGenerator> generator) {
    requireMutationAllowed();
    if (!generator) throw std::invalid_argument("Universal force requires a generator.");
    for (const auto& body : bodies) body->Wake();
    this->universalForceRegistry.push_back(std::move(generator));
}

void World::addParticleSystem(ParticleSystemPtr system) {
    requireMutationAllowed();
    if (!system) throw std::invalid_argument("Particle system cannot be null.");
    if (std::find(particleSystems.begin(), particleSystems.end(), system) == particleSystems.end()) {
        particleSystems.push_back(std::move(system));
    }
}

void World::removeParticleSystem(const ParticleSystemPtr& system) {
    requireMutationAllowed();
    particleSystems.erase(
        std::remove(particleSystems.begin(), particleSystems.end(), system),
        particleSystems.end()
    );
}

void World::clearParticleSystems() {
    requireMutationAllowed();
    particleSystems.clear();
}

void World::addCollisionListener(ICollisionListener* listener) {
    if (!listener) throw std::invalid_argument("Collision listener cannot be null.");
    if (listener && std::find(collisionListeners.begin(), collisionListeners.end(),
            listener) == collisionListeners.end()) {
        collisionListeners.push_back(listener);
    }
}

void World::removeCollisionListener(ICollisionListener* listener) {
    collisionListeners.erase(
        std::remove(collisionListeners.begin(), collisionListeners.end(), listener),
        collisionListeners.end()
    );
}

void World::setContactFilter(ContactFilter filter) {
    requireMutationAllowed();
    contactFilter = std::move(filter);
    for (const auto& body : bodies) body->Wake();
}

void World::setPreSolve(PreSolve callback) {
    requireMutationAllowed();
    preSolve = std::move(callback);
    for (const auto& body : bodies) body->Wake();
}

std::vector<CollisionEvent> World::getContacts() const {
    std::vector<CollisionEvent> result;
    for (const auto& entry : contactEvents) result.push_back(entry.second.event);
    std::sort(result.begin(), result.end(), [](const CollisionEvent& x, const CollisionEvent& y) {
        return std::tie(x.bodyAId, x.bodyBId, x.partA, x.partB) < std::tie(y.bodyAId, y.bodyBId, y.partA, y.partB);
    });
    return result;
}

std::vector<CollisionEvent> World::getContacts(const RigidBody& body) const {
    std::vector<CollisionEvent> result = getContacts();
    result.erase(std::remove_if(result.begin(), result.end(), [&](const CollisionEvent& event) {
        return event.bodyAId != body.GetId() && event.bodyBId != body.GetId();
    }), result.end());
    return result;
}

struct WorldState::Data {
    struct Body {
        RigidBodyPtr body;
        Vector2 position, velocity, force, previousPosition;
        float orientation, angularVelocity, torque, previousOrientation, sleepTime;
        bool awake, contactWakeRequested;
    };
    struct Joint {
        JointPtr joint;
        IJoint::SolverState solver;
    };
    std::shared_ptr<const char> owner;
    std::vector<Body> bodies;
    std::vector<Joint> joints;
    std::unordered_map<World::ContactKey, World::PendingEvent, World::ContactKeyHash> contactEvents;
    std::unordered_map<World::ContactKey, World::CachedContact, World::ContactKeyHash> contactCache;
    World::ContactKeySet heldPairs;
    std::uint64_t stepStamp, touchingStamp;
    std::size_t touchingCount;
};

WorldState World::saveState() const {
    requireMutationAllowed();
    auto data = std::make_shared<WorldState::Data>();
    data->owner = stateOwner;
    for (const auto& b : bodies)
        data->bodies.push_back({b, b->position, b->velocity, b->force, b->previousPosition, b->orientation,
            b->angularVelocity, b->torque, b->previousOrientation, b->sleepTime, b->awake, b->contactWakeRequested});
    for (const auto& joint : joints) data->joints.push_back({joint, joint->saveSolverState()});
    data->contactEvents = contactEvents;
    data->contactCache = contactCache;
    data->heldPairs = heldPairs;
    data->stepStamp = stepStamp;
    data->touchingStamp = touchingStamp;
    data->touchingCount = touchingCount;
    WorldState state;
    state.data = std::move(data);
    return state;
}

void World::restoreState(const WorldState& state) {
    requireMutationAllowed();
    if (!state.data || state.data->owner != stateOwner)
        throw std::invalid_argument("World state must come from this world.");
    const WorldState::Data& data = *state.data;
    bodies.clear();
    joints.clear();
    for (const auto& saved : data.bodies) {
        RigidBody& b = *saved.body;
        b.position = saved.position; b.velocity = saved.velocity; b.force = saved.force;
        b.previousPosition = saved.previousPosition; b.orientation = saved.orientation;
        b.angularVelocity = saved.angularVelocity; b.torque = saved.torque;
        b.previousOrientation = saved.previousOrientation; b.sleepTime = saved.sleepTime;
        b.awake = saved.awake; b.contactWakeRequested = saved.contactWakeRequested;
        bodies.push_back(saved.body);
    }
    for (const auto& saved : data.joints) {
        saved.joint->restoreSolverState(saved.solver);
        joints.push_back(saved.joint);
    }
    contactEvents = data.contactEvents;
    contactCache = data.contactCache;
    heldPairs = data.heldPairs;
    stepStamp = data.stepStamp;
    touchingStamp = data.touchingStamp;
    touchingCount = data.touchingCount;
    potentialCollisions.clear();
    pendingEvents.clear();
}

void World::setBroadPhase(std::unique_ptr<IBroadPhase> bp) {
    requireMutationAllowed();
    if (!bp) throw std::invalid_argument("Broad phase cannot be null.");
    if (bp) {
        broadPhase = std::move(bp);
    }
}

void World::setSimulationConfig(const SimulationConfig& config) {
    requireMutationAllowed();
    config.Validate();
    simulationConfig = config;
    for (const auto& body : bodies) body->Wake();
}

void World::step() {
    step(simulationConfig.fixedTimeStep);
}

void World::step(float deltaTime) { stepInternal(deltaTime, nullptr); }

namespace {
// Treat each solved contact impulse as a constant force over the step. The
// integrator has already moved bodies with their pre-contact constant load, so
// the matching displacement is half of the impulse's velocity change times dt.
// Linear displacement uses only the tangential impulse; rotation uses the full
// contact wrench so normal and friction torques stay balanced. Equal and
// opposite pair terms leave the center of mass on its momentum trajectory.
void ApplyContactDisplacement(const std::vector<ContactConstraint*>& contacts,
    const ContactConstraint* skipConstraint, float deltaTime,
    const std::unordered_set<const RigidBody*>& skipBodies) {
    struct Delta { double x = 0, y = 0, angle = 0; };
    std::vector<std::pair<RigidBody*, Delta>> deltas;
    const auto delta = [&](RigidBody* body) -> Delta& {
        for (auto& entry : deltas) if (entry.first == body) return entry.second;
        return deltas.emplace_back(body, Delta{}).second;
    };
    const double half = 0.5 * double(deltaTime);
    for (const auto* c : contacts) {
        if (c == skipConstraint) continue;
        for (std::uint8_t i = 0; i < c->pointCount; ++i) {
            const auto& p = c->points[i];
            const double px = double(c->normal.x) * p.impulse.normal + double(c->tangent.x) * p.impulse.tangent;
            const double py = double(c->normal.y) * p.impulse.normal + double(c->tangent.y) * p.impulse.tangent;
            // Normal settling stays with penetration slop and position correction.
            const double tx = double(c->tangent.x) * p.impulse.tangent, ty = double(c->tangent.y) * p.impulse.tangent;
            for (const auto& [body, anchor, sign] : {std::tuple<RigidBody*, Vector2, double>{c->bodyA, p.localAnchorA, -1.0},
                                                     {c->bodyB, p.localAnchorB, 1.0}}) {
                if (body->IsStatic() || skipBodies.count(body)) continue;
                const Detail::CosSin rotation = Detail::CachedCosSin(double(body->orientation));
                const double cosine = rotation.cosine, sine = rotation.sine;
                const double rx = cosine * anchor.x - sine * anchor.y, ry = sine * anchor.x + cosine * anchor.y;
                auto& d = delta(body);
                d.x += sign * half * body->inverseMass * tx;
                d.y += sign * half * body->inverseMass * ty;
                d.angle += sign * half * body->inverseInertia * (rx * py - ry * px);
            }
        }
    }
    for (const auto& [body, d] : deltas) {
        const double x = body->position.x + d.x, y = body->position.y + d.y, angle = body->orientation + d.angle;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(angle)
            || std::abs(x) > std::numeric_limits<float>::max() || std::abs(y) > std::numeric_limits<float>::max())
            throw std::overflow_error("Contact displacement exceeds finite float range.");
        body->position = {static_cast<float>(x), static_cast<float>(y)};
        body->orientation = static_cast<float>(angle);
    }
}
}

namespace {
// Relative velocity of a constraint's points along its normal and tangent.
PointSpeeds MeasureSpeeds(const ContactConstraint& c) {
    PointSpeeds speeds;
    const RigidBody &a = *c.bodyA, &b = *c.bodyB;
    for (std::uint8_t i = 0; i < c.pointCount; ++i) {
        const auto& p = c.points[i];
        const double x = (double(b.velocity.x) - b.angularVelocity * p.leverB[1])
            - (double(a.velocity.x) - a.angularVelocity * p.leverA[1]);
        const double y = (double(b.velocity.y) + b.angularVelocity * p.leverB[0])
            - (double(a.velocity.y) + a.angularVelocity * p.leverA[0]);
        speeds.normal[i] = x * c.normal.x + y * c.normal.y;
        speeds.tangent[i] = x * c.tangent.x + y * c.tangent.y;
    }
    return speeds;
}
}

bool World::stepInternal(float deltaTime, Detail::IntegrationStrategy *strategy) {
    if (stepping || dispatchingEvents) {
        throw std::logic_error("World::step cannot be called from a collision callback.");
    }
    if (!std::isfinite(deltaTime) || deltaTime < 0.0f) {
        throw std::invalid_argument("World delta time must be finite and non-negative.");
    }
    struct StepGuard {
        bool& flag;
        explicit StepGuard(bool& flag) : flag(flag) { flag = true; }
        ~StepGuard() { flag = false; }
    } guard(stepping);
    SimulationStatistics statistics;
    potentialCollisions.clear();
    const std::uint64_t stamp = ++stepStamp;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        bodies[i]->worldIndex = i;
        bodies[i]->previousPosition = bodies[i]->position;
        bodies[i]->previousOrientation = bodies[i]->orientation;
    }

    for (const ParticleSystemPtr& system : particleSystems) {
        statistics.integratedParticleCount += static_cast<std::uint32_t>(system->size());
        system->step(deltaTime);
    }

    std::vector<ContactConstraint> previousConstraints;
    for (const auto& entry : contactEvents) {
        const auto& event = entry.second;
        // Sensor overlaps wake nobody, unless SetSensor(false) just made the
        // pair solid.
        if (event.event.sensor && (event.bodyA->IsSensor() || event.bodyB->IsSensor())) continue;
        if (event.bodyA->contactWakeRequested || event.bodyB->contactWakeRequested) {
            event.bodyA->Wake(); event.bodyB->Wake();
        }
    }
    // A moving kinematic body keeps what it touches or holds awake.
    if (deltaTime > 0 && simulationConfig.enableSleeping) {
        for (const auto& entry : contactEvents) {
            const auto& event = entry.second;
            if (event.event.sensor) continue;
            if (event.bodyA->MovesKinematically() || event.bodyB->MovesKinematically()) {
                event.bodyA->Wake(); event.bodyB->Wake();
            }
        }
    }
    for (const auto& joint : joints) {
        joint->prepareStep(deltaTime);
        if ((deltaTime > 0 && (joint->getBodyA()->MovesKinematically() || joint->getBodyB()->MovesKinematically())) ||
            joint->preventsSleeping() || joint->getBodyA()->contactWakeRequested || joint->getBodyB()->contactWakeRequested) {
            joint->getBodyA()->Wake(); joint->getBodyB()->Wake();
        }
    }
    for (const auto& body : bodies) body->contactWakeRequested = false;
    if (!scratch) scratch = std::make_unique<StepScratch>();
    auto& previousIslands = scratch->islands;
    buildIslands(previousIslands, previousConstraints, true);
    for (auto& island : previousIslands) wakeIsland(island);
    auto applyAutomaticForce = [deltaTime](RigidBody& body, IForceGenerator& generator) {
        if (!body.IsAwake()) return;
        body.applyingAutomaticForces = true;
        try { generator.prepareStep(deltaTime); generator.applyForce(&body); }
        catch (...) { body.applyingAutomaticForces = false; throw; }
        body.applyingAutomaticForces = false;
    };
    for (auto& registration : forceRegistry)
        applyAutomaticForce(*registration.body, *registration.generator);
    for (auto& generator : universalForceRegistry)
        for (auto& body : bodies) applyAutomaticForce(*body, *generator);

    Detail::IntegrationPlan integrationPlan;
    bool integratedPlan = false;
    // Capture engine-owned identities before invoking the const staging seam.
    // A strategy's proposed endpoint can only target an unchanged owned body.
    struct Snapshot {
        RigidBody *body;
        std::uint64_t id;
        Vector2 position, velocity, force;
        float orientation, angularVelocity, torque, mass, inverseMass, inertia, inverseInertia;
        Material material;
        std::uint32_t category, mask;
        bool awake, ccd;
        explicit Snapshot(RigidBody &b)
            : body(&b), id(b.GetId()), position(b.position), velocity(b.velocity), force(b.force),
              orientation(b.orientation), angularVelocity(b.angularVelocity), torque(b.torque),
              mass(b.mass), inverseMass(b.inverseMass), inertia(b.inertia), inverseInertia(b.inverseInertia),
              material(b.material), category(b.GetCollisionCategoryBits()), mask(b.GetCollisionMaskBits()),
              awake(b.IsAwake()), ccd(b.IsCcdEnabled()) {}
        bool unchanged() const {
            const auto &b = *body;
            return b.GetId() == id && b.position == position && b.velocity == velocity &&
                   b.force == force && b.orientation == orientation &&
                   b.angularVelocity == angularVelocity && b.torque == torque &&
                   b.mass == mass && b.inverseMass == inverseMass && b.inertia == inertia &&
                   b.inverseInertia == inverseInertia && b.material.density == material.density &&
                   b.material.restitution == material.restitution &&
                   b.material.staticFriction == material.staticFriction &&
                   b.material.dynamicFriction == material.dynamicFriction &&
                   b.GetCollisionCategoryBits() == category && b.GetCollisionMaskBits() == mask &&
                   b.IsAwake() == awake && b.IsCcdEnabled() == ccd;
        }
    };
    std::vector<Snapshot> stagingSnapshots;
    if (strategy && bodies.size() == 2)
        for (const auto &body : bodies) stagingSnapshots.emplace_back(*body);
    if (strategy && strategy->stage(*this, deltaTime, integrationPlan)) {
        const auto &p = integrationPlan;
        const auto member = [&](RigidBody *b) {
            return std::any_of(bodies.begin(), bodies.end(),
                               [&](const RigidBodyPtr &owned) { return owned.get() == b; });
        };
        const auto finite = [](Vector2 v) { return std::isfinite(v.x) && std::isfinite(v.y); };
        // Validate identity and the untouched staging snapshot before publication.
        integratedPlan =
            bodies.size() == 2 && stagingSnapshots.size() == 2 &&
            stagingSnapshots[0].unchanged() && stagingSnapshots[1].unchanged() &&
            joints.empty() && particleSystems.empty() &&
            !simulationConfig.enableSleeping && !simulationConfig.enableLinearVelocityLimit &&
            !simulationConfig.enableAngularVelocityLimit && simulationConfig.warmStartFactor == 0 &&
            std::count_if(bodies.begin(), bodies.end(),
                          [](const RigidBodyPtr &b) { return b->IsStatic(); }) == 1 &&
            std::none_of(bodies.begin(), bodies.end(),
                         [](const RigidBodyPtr &b) { return b->IsCcdEnabled() || b->IsKinematic(); }) &&
            p.body && member(p.body) && p.body->GetId() == p.bodyId && !p.body->IsStatic() &&
            p.body->IsAwake() && finite(p.position) && finite(p.velocity) &&
            std::isfinite(p.orientation) && std::isfinite(p.angularVelocity) &&
            p.body->position == p.startPosition && p.body->velocity == p.startVelocity &&
            p.body->force == p.startForce && p.body->orientation == p.startOrientation &&
            p.body->angularVelocity == p.startAngularVelocity && p.body->torque == p.startTorque &&
            std::isfinite(p.body->inverseMass) && p.body->inverseMass > 0 &&
            std::isfinite(p.body->inverseInertia) && p.body->inverseInertia > 0;
        if (integratedPlan && p.closedContact) {
            const auto &m = p.manifold;
            // A sensor pair is never a contact, so a plan that closes one
            // falls back to the regular step.
            integratedPlan = m.hasCollision && m.A && m.B && m.A != m.B && member(m.A) &&
                             !m.A->IsSensor() && !m.B->IsSensor() &&
                             member(m.B) && (m.A == p.body || m.B == p.body) &&
                             m.contactCount == 2 && p.reaction.contactCount == 2 &&
                             finite(m.normal) && finite(m.contactPoint) && m.normal.magnitudeSquared() == 1 &&
                             m.penetration == 0;
            for (unsigned i = 0; i < 2 && integratedPlan; ++i) {
                const auto &c = m.contacts[i];
                const auto &j = p.reaction.contacts[i];
                integratedPlan = finite(c.position) && c.penetration == 0 &&
                                 c.featureId == j.featureId && std::isfinite(j.impulse.normal) &&
                                 j.impulse.normal >= 0 && std::isfinite(j.impulse.tangent);
            }
            integratedPlan = integratedPlan && m.contacts[0].featureId != m.contacts[1].featureId;
        }
    }

    jointedPairs.clear();
    for (const auto& joint : joints)
        if (!joint->getCollideConnected())
            jointedPairs.insert(ContactKey::From(joint->getBodyA().get(), joint->getBodyB().get()));
    findPassingPairs();
    resolvedContacts.clear();
    heldNow.clear();
    if (scratch) scratch->impactReports.clear();
    std::vector<CollisionManifold> impacts;
    // A published strategy plan is an end-of-step state with its contact
    // already closed at the integrated pose, which only fits the legacy order.
    if (simulationConfig.enableSpeculativeContacts && !integratedPlan) {
        stepSpeculative(deltaTime, statistics, impacts);
    } else {
        const bool useCcd = deltaTime > 0 && std::any_of(bodies.begin(), bodies.end(),
            [](const RigidBodyPtr& body) { return body->IsCcdEnabled(); });
        if (useCcd) recordCcdStart();
        // Integrate velocities and positions
        for (RigidBodyPtr& body : bodies) {
            if (body->IsAwake()) {
                ++statistics.integratedBodyCount;
                if (integratedPlan && body.get() == integrationPlan.body) {
                    body->position = integrationPlan.position;
                    body->orientation = integrationPlan.orientation;
                    body->velocity = integrationPlan.velocity;
                    body->angularVelocity = integrationPlan.angularVelocity;
                    body->force = {};
                    body->torque = 0;
                } else
                    body->Integrate(deltaTime, simulationConfig);

                body->orientation = std::remainder(body->orientation, 6.283185307179586f);
            } else if (body->MovesKinematically()) {
                body->AdvanceKinematic(body->position, body->orientation, deltaTime);
            }
        }

        if (useCcd) impacts = advanceCcd(deltaTime, statistics);

        // Detect contacts once, then solve the prepared constraints in distinct
        // velocity and position phases.
        potentialCollisions = broadPhase->FindPotentialCollisions(bodies);
        if (integratedPlan && integrationPlan.closedContact) {
            const auto &m = integrationPlan.manifold;
            const bool exists = std::any_of(
                potentialCollisions.begin(), potentialCollisions.end(), [&](const CollisionPair &pair) {
                    return (pair.first.get() == m.A && pair.second.get() == m.B) ||
                           (pair.first.get() == m.B && pair.second.get() == m.A);
                });
            if (!exists) {
                RigidBodyPtr a, b;
                for (const auto &body : bodies) {
                    if (body.get() == m.A)
                        a = body;
                    if (body.get() == m.B)
                        b = body;
                }
                potentialCollisions.emplace_back(a, b);
            }
        }
        statistics.broadPhaseCandidateCount = static_cast<std::uint32_t>(
            potentialCollisions.size()
        );
        if (!scratch) scratch = std::make_unique<StepScratch>();
        SplitCandidates(potentialCollisions, scratch->sensorPairs, [&](const CollisionPair& pair) { return passesFilter(pair); });
        addKinematicSensorPairs(scratch->sensorPairs);
        statistics.narrowPhaseCandidateCount = static_cast<std::uint32_t>(
            potentialCollisions.size() + scratch->sensorPairs.size()
        );

        std::vector<ContactConstraint> constraints;
        auto &pieces = scratch->pieces;
        pieces.clear();
        for (std::size_t p = 0; p < potentialCollisions.size(); ++p)
            AddPieces(potentialCollisions[p], p, 0, pieces);
        constraints.reserve(pieces.size());
        std::vector<std::pair<ContactKey, double>> reports; // approach speed of each constraint
        ContactConstraint *integratedConstraint = nullptr;
        const auto isClosed = [&](const CollisionPair &pair) {
            return integratedPlan && integrationPlan.closedContact &&
                   ((pair.first.get() == integrationPlan.manifold.A &&
                     pair.second.get() == integrationPlan.manifold.B) ||
                    (pair.first.get() == integrationPlan.manifold.B &&
                     pair.second.get() == integrationPlan.manifold.A));
        };
        auto &manifolds = scratch->manifolds;
        manifolds.clear();
        for (const Piece &piece : pieces) {
            const auto &pair = potentialCollisions[piece.pair];
            manifolds.push_back(isClosed(pair) ? integrationPlan.manifold : CheckPiece(pair, piece, 0));
        }
        // Experimental integration strategies own their contacts.
        const std::vector<char> seams = strategy ? std::vector<char>(manifolds.size(), 0) : seamContacts(manifolds);
        for (std::size_t p = 0; p < pieces.size(); ++p) {
            const auto &pair = potentialCollisions[pieces[p].pair];
            const bool closed = isClosed(pair);
            CollisionManifold manifold = manifolds[p];
            if (!manifold.hasCollision || seams[p]) {
                continue;
            }
            CanonicalizeManifold(manifold);
            ContactSettings settings;
            if (!resolveContact(manifold, settings)) continue;

            statistics.resolvedContactCount += std::max<std::uint32_t>(
                manifold.contactCount,
                1
            );
            const ContactKey key = ContactKey::From(manifold);
            auto [contact, inserted] = contactCache.try_emplace(key);
            contact->second.keptStep = stamp;
            auto& cache = contact->second.impulses;

            if (closed)
                cache = integrationPlan.reaction;
            if (!inserted && !closed) {
                for (std::uint8_t i = 0;
                     i < cache.contactCount;
                     ++i) {
                    cache.contacts[i].impulse.normal *=
                        simulationConfig.warmStartFactor;
                    cache.contacts[i].impulse.tangent *=
                        simulationConfig.warmStartFactor;
                }
            }

            constraints.push_back(CollisionResolver::PrepareConstraint(
                manifold,
                cache,
                simulationConfig,
                true,
                &settings
            ));
            double approaching = 0;
            const PointSpeeds closingSpeeds = MeasureSpeeds(constraints.back());
            for (std::uint8_t i = 0; i < constraints.back().pointCount; ++i)
                approaching = std::max(approaching, -closingSpeeds.normal[i]);
            reports.emplace_back(key, approaching);
            // Impulses cached by a substepped solve are per substep.
            CollisionResolver::MatchImpulseSubsteps(constraints.back(), 1);
            if (closed) integratedConstraint = &constraints.back();
            publishContact(key, manifold, pair.first, pair.second, false);
        }

        std::unordered_set<const RigidBody*> ccdImpacted;
        for (const auto& impact : impacts) { ccdImpacted.insert(impact.A); ccdImpacted.insert(impact.B); }
        auto& islands = scratch->islands;
        buildIslands(islands, constraints);
        statistics.islandCount = static_cast<std::uint32_t>(islands.size());
        statistics.solverIterationCount = integratedPlan ? 0 : simulationConfig.solverIterations;
        // Static bodies, which position correction must not push others into
        // (sweepLegacyCorrections), and the poses each island is corrected from.
        std::vector<std::size_t> statics;
        if (!strategy)
            for (std::size_t i = 0; i < bodies.size(); ++i)
                if (bodies[i]->IsStatic() && !bodies[i]->IsSensor()) statics.push_back(i);
        std::vector<Vector2> fromPositions;
        std::vector<float> fromAngles;
        for (auto& island : islands) {
            wakeIsland(island);
            if (!island.bodies.front()->IsAwake()) {
                statistics.sleepingBodyCount += static_cast<std::uint32_t>(island.bodies.size());
                continue;
            }
            ++statistics.solvedIslandCount;
            statistics.solvedConstraintCount += static_cast<std::uint32_t>(island.contacts.size()+island.joints.size());
            for (const auto& joint : island.joints) {
                // Impulses left on the per-substep scale by enableJointSubsteps
                // return to the single-solve scale before warm starting.
                joint->matchSubsteps(1, deltaTime);
                joint->warmStart(simulationConfig.warmStartFactor);
            }
            for (auto* constraint : island.contacts)
                if (constraint != integratedConstraint) CollisionResolver::WarmStart(*constraint);
            const bool alreadySolved = integratedPlan && island.joints.empty() &&
                std::all_of(island.contacts.begin(), island.contacts.end(),
                            [&](const ContactConstraint *c) { return c == integratedConstraint; });
            // Joints first, contacts last, as in the speculative order: a
            // joint solved last can leave a light body closing on a contact,
            // and the next step bounces that closing speed back (restitution).
            for (int iter=0; !alreadySolved && iter<simulationConfig.solverIterations; ++iter) {
                for (const auto& joint : island.joints) joint->solveVelocity();
                for (auto* constraint : island.contacts)
                    if (constraint != integratedConstraint) CollisionResolver::SolveVelocity(*constraint);
            }
            // Joint and contact impulses may pass the limits applied when
            // velocities integrated; the next step moves bodies with these.
            for (auto* body : island.bodies) ReapplyVelocityLimits(*body, simulationConfig);
            const bool guard = !alreadySolved && !statics.empty();
            if (guard) {
                fromPositions.resize(island.bodies.size());
                fromAngles.resize(island.bodies.size());
                for (std::size_t n = 0; n < island.bodies.size(); ++n) {
                    fromPositions[n] = island.bodies[n]->position;
                    fromAngles[n] = island.bodies[n]->orientation;
                }
            }
            // Experimental integration strategies own their displacement.
            if (!alreadySolved && deltaTime > 0 && !strategy && simulationConfig.enableFrictionDisplacementCorrection)
                ApplyContactDisplacement(island.contacts, integratedConstraint, deltaTime, ccdImpacted);
            for (int iter=0; !alreadySolved && iter<simulationConfig.solverIterations; ++iter) {
                bool solved = true;
                for (auto* constraint : island.contacts)
                    if (constraint != integratedConstraint)
                        solved = CollisionResolver::SolvePosition(*constraint) && solved;
                for (const auto& joint : island.joints)
                    solved = joint->solvePosition(simulationConfig.penetrationSlop,
                        simulationConfig.maxPositionCorrection) && solved;
                if (solved) break;
            }
            if (guard) sweepLegacyCorrections(island, fromPositions, fromAngles, statics);
            if (simulationConfig.enableSleeping && deltaTime > 0) {
                bool canSleep = std::none_of(island.joints.begin(), island.joints.end(),
                    [](const IJoint* joint) { return joint->preventsSleeping(); });
                for (auto* body : island.bodies) {
                    const float specificEnergy = 0.5f*(body->velocity.magnitudeSquared()
                        + body->inertia*body->inverseMass*body->angularVelocity*body->angularVelocity);
                    if (specificEnergy <= simulationConfig.sleepEnergyThreshold) body->sleepTime += deltaTime;
                    else body->sleepTime = 0;
                    canSleep = canSleep && body->sleepTime >= simulationConfig.sleepTimeThreshold;
                }
                if (canSleep) {
                    for (auto* body : island.bodies) {
                        body->awake = false; body->velocity = {}; body->angularVelocity = 0;
                        body->force = {}; body->torque = 0;
                    }
                    statistics.sleepingBodyCount += static_cast<std::uint32_t>(island.bodies.size());
                }
            }
        }
        if (useCcd) sweepCcdCorrections(deltaTime);
        for (std::size_t c = 0; c < constraints.size(); ++c) {
            double impulse = 0;
            for (std::uint8_t i = 0; i < constraints[c].pointCount; ++i) impulse += constraints[c].points[i].impulse.normal;
            reportImpact(reports[c].first, reports[c].second, impulse);
        }
    }

    // A transient swept impact also participates in the lifecycle, even when
    // its bodies have separated again by the end of this step.
    for (std::size_t n = 0; n < impacts.size(); ++n) {
        auto manifold = impacts[n];
        CanonicalizeManifold(manifold);
        const auto key = ContactKey::From(manifold);
        RigidBodyPtr bodyA, bodyB;
        for (const auto& body : bodies) {
            if (body.get() == manifold.A) bodyA = body;
            if (body.get() == manifold.B) bodyB = body;
        }
        publishContact(key, manifold, bodyA, bodyB, true);
        reportImpact(key, scratch->impactReports[n].approachSpeed, scratch->impactReports[n].impulse);
    }
    // Sensor overlaps at the end-of-step poses. Only a real overlap counts:
    // no speculative margin, no touch tolerance. Sensor pairs never enter the
    // contact cache, so they are not touching contacts in the statistics.
    if (scratch) {
        auto& sensorPairs = scratch->sensorPairs;
        for (const auto& pair : sensorPairs) {
            CollisionManifold manifold = Detail::CheckShapes(pair.first.get(), pair.second.get(), 0);
            if (!manifold.hasCollision) continue;
            // One overlap per pair of bodies, whichever parts are in it.
            manifold.partA = manifold.partB = 0;
            CanonicalizeManifold(manifold);
            publishContact(ContactKey::From(manifold.A, manifold.B), manifold, pair.first, pair.second, false);
        }
        // getPotentialCollisions() lists every pair that passed filtering.
        potentialCollisions.insert(potentialCollisions.end(), sensorPairs.begin(), sensorPairs.end());
        sensorPairs.clear();
    }
    // Keep the cache entries this step detected (keptStep), then count the
    // touching ones: those whose contact was published this step.
    for (auto it = contactCache.begin(); it != contactCache.end();) {
        if (it->second.keptStep != stamp) {
            it = contactCache.erase(it);
        } else {
            ++it;
        }
    }
    std::size_t touchingNow = 0;
    for (const auto& entry : contactEvents) {
        if (entry.second.activeStep != stamp) continue;
        const auto cached = contactCache.find(entry.first);
        if (cached == contactCache.end()) continue;
        cached->second.touchingStep = stamp;
        ++touchingNow;
    }
    touchingStamp = stamp;
    touchingCount = touchingNow;
    statistics.activeContactCount = static_cast<std::uint32_t>(touchingCount);
    lastStepStatistics = statistics;
    const std::size_t firstEnd = pendingEvents.size();
    for (auto it = contactEvents.begin(); it != contactEvents.end();) {
        if (it->second.activeStep != stamp) {
            it->second.phase = EventPhase::End;
            it->second.event.approachSpeed = it->second.event.impulse = 0;
            pendingEvents.push_back(it->second);
            it = contactEvents.erase(it);
        } else {
            ++it;
        }
    }
    SortByPair(pendingEvents, firstEnd);
    std::swap(heldPairs, heldNow);
    breakJoints();
    dispatchEvents();
    return integratedPlan;
}

namespace {
struct DPoint { double x = 0, y = 0; };
DPoint WorldAnchor(const RigidBody& body, Vector2 local) {
    const Detail::CosSin rotation = Detail::CachedCosSin(double(body.orientation));
    const double c = rotation.cosine, s = rotation.sine;
    return {body.position.x + c * local.x - s * local.y, body.position.y + s * local.x + c * local.y};
}
double Cross(DPoint r, DPoint v) { return r.x * v.y - r.y * v.x; }
// Weight of the trapezoid (half) displacement for a solver velocity change:
// 1 while the change is no larger than the load over the step, 0 from twice
// that on, blended in between.
double ForceLike(double change, double load, double step) {
    const double scale = step * load;
    if (change <= scale) return 1.0;
    return change >= 2 * scale ? 0.0 : 2.0 - change / scale;
}
// The same for a vector change (dvx, dvy) + step * load, given the length of
// the load. Lengths that are clearly on one side are not computed exactly.
double ForceLike(double dvx, double dvy, double ax, double ay, double load, double step) {
    if (dvx == 0 && dvy == 0) return 1.0; // multiplies a zero change
    const double x = dvx + ax * step, y = dvy + ay * step, scale = step * load;
    if (std::abs(x) + std::abs(y) <= 0.999 * scale) return 1.0;
    if (scale > 0 && std::max(std::abs(x), std::abs(y)) >= 2.001 * scale) return 0.0;
    return ForceLike(std::hypot(x, y), load, step);
}
float StateFloat(double value) {
    if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
        throw std::overflow_error("RigidBody result exceeds finite float range.");
    return static_cast<float>(value);
}
}

namespace {
// Work the constraint's impulses did on its bodies while the speeds of its
// points went from before to after: the kinetic energy they added, in the
// frame of a static body. Negative when the contact took energy out.
double ContactWork(const ContactConstraint& c, const PointSpeeds& before, const PointSpeeds& after) {
    double work = 0;
    for (std::uint8_t i = 0; i < c.pointCount; ++i)
        work += 0.5 * (c.points[i].impulse.normal * (before.normal[i] + after.normal[i])
                       + c.points[i].impulse.tangent * (before.tangent[i] + after.tangent[i]));
    return work;
}
// Fraction of a bounce that gives back exactly `budget`, the energy its
// contact took out, given the energy half and all of the bounce would add.
// That energy is a convex quadratic of the fraction, zero at zero.
double BounceFraction(double budget, double half, double all) {
    const double square = 2 * all - 4 * half, linear = all - square;
    const double root = std::sqrt(std::max(linear * linear + 4 * square * budget, 0.0));
    const double denominator = linear + root;
    return denominator > 0 ? std::clamp(2 * budget / denominator, 0.0, 1.0) : 0.0;
}
// Restitution sets the speed at the contact point. With friction or a long
// lever that can take more energy than the contact absorbed; round-off alone
// must not count (an elastic bounce gives back all of it).
constexpr double BounceTolerance = 1e-3;

constexpr int BouncePasses = 32;
struct BodyMotion {
    Vector2 velocity;
    float angularVelocity;
    explicit BodyMotion(const RigidBody& body) : velocity(body.velocity), angularVelocity(body.angularVelocity) {}
};
}

void World::stepSpeculative(float deltaTime, SimulationStatistics& statistics,
    std::vector<CollisionManifold>& impacts) {
    const SimulationConfig& config = simulationConfig;
    const double dt = deltaTime;
    // Pairs closer than this count as touching: they raise events and link
    // islands. Resting bodies settle at zero separation, so exact overlap
    // would make their contacts flicker.
    const float touchTolerance = std::max(0.25f * config.penetrationSlop, 1e-6f);

    const bool useCcd = deltaTime > 0 && std::any_of(bodies.begin(), bodies.end(),
        [](const RigidBodyPtr& body) { return body->IsCcdEnabled(); });
    if (useCcd) recordCcdStart();
    if (!scratch) scratch = std::make_unique<StepScratch>();
    StepScratch& buffers = *scratch;

    // Start-of-step poses, for stopAtStatics.
    auto& guardPositions = Sized(buffers.guardPositions, bodies.size());
    auto& guardFree = Sized(buffers.guardFree, bodies.size());
    auto& guardAngles = Sized(buffers.guardAngles, bodies.size());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        guardPositions[i] = bodies[i]->position;
        guardAngles[i] = bodies[i]->orientation;
    }

    // Velocities first. Positions stay at the start of the step until the
    // solve is done, so detection below still sees the start-of-step poses.
    auto& start = Filled(buffers.start, bodies.size());
    auto& integrated = Filled(buffers.integrated, bodies.size());
    struct Kinematic { std::size_t index; Vector2 position; float orientation; };
    std::vector<Kinematic> kinematics; // moving kinematic bodies at their start poses
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i]->MovesKinematically()) {
            kinematics.push_back({i, bodies[i]->position, bodies[i]->orientation});
            start[i].velocity = bodies[i]->velocity;
            start[i].angularVelocity = bodies[i]->angularVelocity;
        }
        if (!bodies[i]->IsAwake()) continue;
        ++statistics.integratedBodyCount;
        start[i] = bodies[i]->IntegrateVelocity(deltaTime, config);
        integrated[i] = 1;
    }

    // Each body may close margin of distance this step: a fixed allowance
    // (4 * slop per pair, as in Box2D) plus its own reach over dt.
    auto& margins = Filled(buffers.margins, bodies.size());
    // Bounds computed here are handed to the built-in broad phase, which
    // would otherwise compute the same boxes again.
    auto& knownBounds = Sized(buffers.knownBounds, bodies.size());
    auto& knownBound = Filled(buffers.knownBound, bodies.size());
    if (deltaTime > 0) {
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            double margin = 2.0 * config.penetrationSlop;
            if (integrated[i] || bodies[i]->MovesKinematically()) {
                const auto& body = *bodies[i];
                const auto& s = start[i];
                const AABB box = body.GetAABB();
                knownBounds[i] = box;
                knownBound[i] = 1;
                double reach = 0;
                if (s.angularVelocity != 0 || s.alpha != 0) {
                    const double xs[2]{double(box.min.x) - body.position.x, double(box.max.x) - body.position.x};
                    const double ys[2]{double(box.min.y) - body.position.y, double(box.max.y) - body.position.y};
                    // Only the farthest corner counts, or those as good as level with it.
                    const double farX = std::max(xs[0] * xs[0], xs[1] * xs[1]), farY = std::max(ys[0] * ys[0], ys[1] * ys[1]);
                    for (const double x : xs)
                        for (const double y : ys)
                            if (!(x * x + y * y < (1 - 1e-9) * (farX + farY))) reach = std::max(reach, std::hypot(x, y));
                }
                const double speed = Length(s.velocity.x, s.velocity.y)
                    + std::abs(double(s.angularVelocity)) * reach;
                const double acceleration = Length(s.ax, s.ay) + std::abs(s.alpha) * reach;
                margin += dt * speed + dt * dt * acceleration;
            }
            margins[i] = std::isfinite(margin)
                ? static_cast<float>(std::min(margin, double(std::numeric_limits<float>::max()) / 4)) : 0.0f;
        }
    }

    // An exact SweepAndPrune (not a subclass, which may override the virtual)
    // can take the precomputed bounds.
    IBroadPhase& phase = *broadPhase;
    auto* sweep = typeid(phase) == typeid(SweepAndPrune) ? static_cast<SweepAndPrune*>(&phase) : nullptr;
    potentialCollisions = sweep ? sweep->FindSpeculativeCollisions(bodies, margins, knownBounds, knownBound)
                                : broadPhase->FindSpeculativeCollisions(bodies, margins);
    statistics.broadPhaseCandidateCount = static_cast<std::uint32_t>(potentialCollisions.size());
    SplitCandidates(potentialCollisions, scratch->sensorPairs, [&](const CollisionPair& pair) { return passesFilter(pair); });
    addKinematicSensorPairs(scratch->sensorPairs);
    statistics.narrowPhaseCandidateCount = static_cast<std::uint32_t>(
        potentialCollisions.size() + scratch->sensorPairs.size());

    auto& entries = scratch->entries;
    auto& constraints = scratch->constraints;
    entries.clear();
    constraints.clear();
    auto& touchingStart = buffers.touchingStart;
    auto& closing = buffers.closing;
    auto& bounces = buffers.bounces; // target separating speed per point
    touchingStart.clear();
    closing.clear();
    bounces.clear();
    constraints.reserve(potentialCollisions.size());
    entries.reserve(potentialCollisions.size());
    touchingStart.reserve(potentialCollisions.size());
    closing.reserve(potentialCollisions.size());
    bounces.reserve(potentialCollisions.size());
    const auto ccdSweeps = [&](const RigidBody& a, const RigidBody& b) {
        return useCcd && (a.IsCcdEnabled() || b.IsCcdEnabled()) && !(a.IsStatic() && b.IsStatic());
    };
    const auto pointVelocity = [](const RigidBody* body, DPoint r) -> DPoint {
        return {body->velocity.x - double(body->angularVelocity) * r.y,
                body->velocity.y + double(body->angularVelocity) * r.x};
    };
    auto& manifolds = scratch->manifolds;
    manifolds.clear();
    manifolds.reserve(potentialCollisions.size());
    auto& pieces = scratch->pieces;
    pieces.clear();
    for (std::size_t n = 0; n < potentialCollisions.size(); ++n) {
        const auto& pair = potentialCollisions[n];
        // CCD sweeps these pairs exactly; they only get the fixed allowance.
        const float margin = deltaTime <= 0 ? 0.0f : ccdSweeps(*pair.first, *pair.second)
            ? float(4.0 * config.penetrationSlop)
            : margins[bodyIndex(pair.first.get())] + margins[bodyIndex(pair.second.get())];
        const std::size_t first = pieces.size();
        AddPieces(pair, n, std::max(margin, 0.0f), pieces);
        for (std::size_t p = first; p < pieces.size(); ++p) {
            manifolds.push_back(CheckPiece(pair, pieces[p], std::max(margin, 0.0f)));
            if (manifolds.back().hasCollision) CanonicalizeManifold(manifolds.back());
        }
    }
    auto& firstEntry = scratch->firstEntry;
    firstEntry.assign(potentialCollisions.size() + 1, 0);
    auto& approachSpeeds = buffers.approachSpeeds; // of each entry, before the step's loads
    approachSpeeds.clear();
    approachSpeeds.reserve(pieces.size());
    constraints.reserve(pieces.size()); // the solve points into it
    const std::vector<char> seams = seamContacts(manifolds);
    for (std::size_t m = 0; m < manifolds.size(); ++m) {
        const CollisionManifold& manifold = manifolds[m];
        if (!manifold.hasCollision || seams[m]) continue;
        ContactSettings settings;
        if (!resolveContact(manifold, settings)) continue;
        const ContactKey key = ContactKey::From(manifold);
        auto [contact, inserted] = contactCache.try_emplace(key);
        contact->second.keptStep = stepStamp;
        auto& cache = contact->second.impulses;
        if (!inserted) {
            for (std::uint8_t i = 0; i < cache.contactCount; ++i) {
                cache.contacts[i].impulse.normal *= config.warmStartFactor;
                cache.contacts[i].impulse.tangent *= config.warmStartFactor;
            }
        }
        constraints.push_back(CollisionResolver::PrepareConstraint(manifold, cache, config, true, &settings));
        auto& c = constraints.back();
        double approaching = 0;
        for (std::uint8_t i = 0; i < c.pointCount; ++i) {
            const auto along = [&](const RigidBody* body, const double (&r)[2]) {
                const auto& s = start[bodyIndex(body)];
                const Vector2 v = body->IsStatic() || integrated[bodyIndex(body)] ? s.velocity : body->velocity;
                const double w = s.angularVelocity;
                return (double(v.x) - w * r[1]) * c.normal.x + (double(v.y) + w * r[0]) * c.normal.y;
            };
            approaching = std::max(approaching, along(c.bodyA, c.points[i].leverA) - along(c.bodyB, c.points[i].leverB));
        }
        std::array<double, 2> bounce{0.0, 0.0};
        bool closes = false;
        for (std::uint8_t i = 0; deltaTime > 0 && i < c.pointCount; ++i) {
            auto& p = c.points[i];
            if (p.penetration >= 0) continue;
            // v_n >= -gap/dt: the gap may close over this step, no further.
            const double speculative = double(p.penetration) / dt;
            // Restitution waits until the body has reached the surface: it is
            // applied after the position update, and only if the gap closes
            // during this step (Box2D v3 does the same).
            const Vector2 point = manifold.contactCount > 0 ? manifold.contacts[i].position : manifold.contactPoint;
            const DPoint rA{double(point.x) - c.bodyA->position.x, double(point.y) - c.bodyA->position.y};
            const DPoint rB{double(point.x) - c.bodyB->position.x, double(point.y) - c.bodyB->position.y};
            const DPoint vA = pointVelocity(c.bodyA, rA), vB = pointVelocity(c.bodyB, rB);
            const double normalVelocity = (vB.x - vA.x) * c.normal.x + (vB.y - vA.y) * c.normal.y;
            if (normalVelocity < speculative) {
                closes = true;
                // Bounce off the speed at the moment of contact, not the
                // end-of-step prediction: that one includes the load for the
                // part of the step after contact, and e = 1 would gain energy.
                const auto startMotion = [&](const RigidBody* body, DPoint r) {
                    const auto& s = start[bodyIndex(body)];
                    const double w = s.angularVelocity;
                    return std::array<double, 2>{
                        (double(s.velocity.x) - w * r.y) * c.normal.x + (double(s.velocity.y) + w * r.x) * c.normal.y,
                        (s.ax - s.alpha * r.y) * c.normal.x + (s.ay + s.alpha * r.x) * c.normal.y};
                };
                const auto motionA = startMotion(c.bodyA, rA), motionB = startMotion(c.bodyB, rB);
                const double startVelocity = motionB[0] - motionA[0], acceleration = motionB[1] - motionA[1];
                const double gap = -double(p.penetration);
                const double hit = std::max(-std::sqrt(std::max(
                    startVelocity * startVelocity - 2 * acceleration * gap, 0.0)), normalVelocity);
                if (hit < -config.restitutionVelocityThreshold) bounce[i] = -double(c.restitution) * hit;
            }
            p.velocityBias = speculative;
        }
        bounces.push_back(bounce);
        entries.push_back({key, manifold});
        ++firstEntry[pieces[m].pair + 1];
        approachSpeeds.push_back(static_cast<float>(approaching));
        touchingStart.push_back(manifold.penetration >= -touchTolerance);
        closing.push_back(closes);
    }
    std::partial_sum(firstEntry.begin(), firstEntry.end(), firstEntry.begin());
    auto& stepImpulses = Filled(buffers.stepImpulses, constraints.size()); // summed normal impulse of the step
    const auto addImpulses = [&](const ContactConstraint* c) {
        auto& sum = stepImpulses[static_cast<std::size_t>(c - constraints.data())];
        for (std::uint8_t i = 0; i < c->pointCount; ++i) sum += c->points[i].impulse.normal;
    };

    // An awake body about to reach a sleeping one this step wakes it now.
    // Waiting for the touching contact would let the gap close unopposed and
    // the mover sink up to v * dt into the sleeper.
    if (config.enableSleeping) {
        for (std::size_t j = 0; j < constraints.size(); ++j) {
            RigidBody* a = constraints[j].bodyA;
            RigidBody* b = constraints[j].bodyB;
            // A moving kinematic body wakes what it touches or is about to reach.
            if ((touchingStart[j] || closing[j]) && deltaTime > 0
                && (a->MovesKinematically() || b->MovesKinematically())) {
                a->Wake(); b->Wake();
                continue;
            }
            if (touchingStart[j] || !closing[j] || a->IsStatic() || b->IsStatic() || a->IsAwake() == b->IsAwake())
                continue;
            (a->IsAwake() ? b : a)->Wake();
        }
    }

    // Islands (sleeping, waking, statistics) only follow touching contacts.
    auto& islands = buffers.islands;
    buildIslands(islands, constraints, false, &touchingStart);
    statistics.islandCount = static_cast<std::uint32_t>(islands.size());
    statistics.solverIterationCount = config.solverIterations;
    // Island of each body, by body index (static bodies belong to none).
    constexpr std::size_t none = std::numeric_limits<std::size_t>::max();
    auto& islandOfBody = Filled(buffers.islandOfBody, bodies.size(), none);
    for (std::size_t k = 0; k < islands.size(); ++k) {
        wakeIsland(islands[k]);
        for (auto* body : islands[k].bodies) islandOfBody[bodyIndex(body)] = k;
    }
    const auto islandOf = [&](const RigidBody* body) {
        const std::size_t island = islandOfBody[bodyIndex(body)];
        if (island == none) throw std::out_of_range("Body has no island.");
        return island;
    };
    // Bodies woken above join this step with their (zero) sleeping velocity,
    // so the solver's velocity change still moves them.
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (integrated[i] || !bodies[i]->IsAwake()) continue;
        ++statistics.integratedBodyCount;
        start[i] = bodies[i]->IntegrateVelocity(deltaTime, config);
        integrated[i] = 1;
    }
    auto& awakeIsland = Filled(buffers.awakeIsland, islands.size());
    auto& solved = Filled(buffers.solved, constraints.size());
    for (std::size_t k = 0; k < islands.size(); ++k) {
        auto& island = islands[k];
        if (!island.bodies.front()->IsAwake()) {
            statistics.sleepingBodyCount += static_cast<std::uint32_t>(island.bodies.size());
            continue;
        }
        awakeIsland[k] = 1;
        ++statistics.solvedIslandCount;
        statistics.solvedConstraintCount += static_cast<std::uint32_t>(island.contacts.size() + island.joints.size());
        for (auto* c : island.contacts) solved[static_cast<std::size_t>(c - constraints.data())] = 1;
    }
    // Solve groups: awake islands joined by speculative contacts. A speculative
    // pair with a sleeping body is skipped so that it never wakes the body.
    auto& parent = Sized(buffers.parent, islands.size());
    std::iota(parent.begin(), parent.end(), 0);
    const auto root = [&](std::size_t i) {
        while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; }
        return i;
    };
    const auto dynamicIsland = [&](const RigidBody* a, const RigidBody* b) {
        return islandOf(a->IsStatic() ? b : a);
    };
    for (std::size_t j = 0; j < constraints.size(); ++j) {
        if (touchingStart[j]) continue;
        const auto& c = constraints[j];
        if ((!c.bodyA->IsStatic() && !c.bodyA->IsAwake()) || (!c.bodyB->IsStatic() && !c.bodyB->IsAwake()))
            continue;
        solved[j] = 1;
        if (!c.bodyA->IsStatic() && !c.bodyB->IsStatic())
            parent[root(islandOf(c.bodyA))] = root(islandOf(c.bodyB));
    }
    auto& groups = buffers.groups;
    std::size_t groupCount = 0;
    // Group of each root island; an island that is no awake group's root has none.
    auto& groupOfRoot = Filled(buffers.groupOfRoot, islands.size(), none);
    const auto groupOf = [&](std::size_t rootIsland) {
        if (groupOfRoot[rootIsland] == none) throw std::out_of_range("Island has no solve group.");
        return groupOfRoot[rootIsland];
    };
    for (std::size_t k = 0; k < islands.size(); ++k) {
        if (!awakeIsland[k]) continue;
        auto& slot = groupOfRoot[root(k)];
        if (slot == none) {
            slot = groupCount++;
            if (groups.size() < groupCount) groups.emplace_back();
            groups[slot].contacts.clear();
            groups[slot].joints.clear();
            groups[slot].positionContacts.clear();
        }
        auto& group = groups[slot];
        group.contacts.insert(group.contacts.end(), islands[k].contacts.begin(), islands[k].contacts.end());
        group.joints.insert(group.joints.end(), islands[k].joints.begin(), islands[k].joints.end());
    }
    groups.resize(groupCount);
    for (std::size_t j = 0; j < constraints.size(); ++j)
        if (solved[j] && !touchingStart[j])
            groups[groupOf(root(dynamicIsland(constraints[j].bodyA, constraints[j].bodyB)))]
                .contacts.push_back(&constraints[j]);

    // Solve path of each group. With solverSubsteps > 1, a group of contacts
    // only takes Box2D v3's soft step (substeps with soft contacts and a relax
    // pass) unless one of its contacts would sag past its tolerance under the
    // soft model (CollisionResolver::UpdateRigidSolve: small boxes, heavy
    // loads on a small slop). Those groups, groups with joints (which keep
    // their one-solve-per-step semantics unless enableJointSubsteps is on and
    // every joint of the group has a substep solve) and every group when
    // solverSubsteps is 1 take the rigid single velocity solve.
    const int substeps = deltaTime > 0 ? config.solverSubsteps : 1;
    const double substep = dt / substeps;
    // A soft contact is stable up to about a quarter of the substep rate.
    const auto softness = substeps > 1
        ? CollisionResolver::MakeSoftness(std::min(double(config.contactHertz), 0.25 / substep),
                                          config.contactDampingRatio, substep)
        : CollisionResolver::Softness{};
    // Soft joints may be twice as stiff as contacts (Box2D v3's jointHertz).
    IJoint::SubstepSoftness jointSoftness;
    if (substeps > 1) {
        const auto soft = CollisionResolver::MakeSoftness(std::min(double(config.jointHertz), 0.5 / substep),
                                                          config.jointDampingRatio, substep);
        jointSoftness = {soft.biasRate, soft.massScale, soft.impulseScale};
    }
    auto& groupSubstepped = Filled(buffers.groupSubstepped, groups.size());
    auto& substepped = Filled(buffers.substepped, bodies.size());
    // Each dynamic body's size bound for UpdateRigidSolve, computed on first use.
    auto& sizeLimits = buffers.sizeLimits;
    auto& sizeLimitKnown = buffers.sizeLimitKnown;
    const bool chooseSolve = substeps > 1 && softness.biasRate > 0;
    if (chooseSolve) {
        sizeLimits.resize(bodies.size());
        sizeLimitKnown.assign(bodies.size(), 0);
    }
    const auto sizeLimit = [&](const RigidBody* body) {
        if (body->IsStatic()) return 0.0;
        const std::size_t i = bodyIndex(body);
        if (!sizeLimitKnown[i]) {
            sizeLimits[i] = CollisionResolver::SagSizeLimit(*body);
            sizeLimitKnown[i] = 1;
        }
        return sizeLimits[i];
    };
    for (std::size_t g = 0; g < groups.size(); ++g) {
        auto& group = groups[g];
        const bool substepJoints = config.enableJointSubsteps
            && std::all_of(group.joints.begin(), group.joints.end(),
                           [](const IJoint* joint) { return joint->supportsSubsteps(); });
        bool rigid = substeps <= 1 || (!group.joints.empty() && !substepJoints)
            || (group.contacts.empty() && group.joints.empty());
        for (auto* c : group.contacts)
            rigid = (chooseSolve && c->cache
                ? CollisionResolver::UpdateRigidSolve(*c, softness, substeps, sizeLimit(c->bodyA), sizeLimit(c->bodyB))
                : CollisionResolver::UpdateRigidSolve(*c, softness, substeps)) || rigid;
        groupSubstepped[g] = !rigid;
        for (auto* c : group.contacts) {
            CollisionResolver::MatchImpulseSubsteps(*c, rigid ? 1 : substeps);
            if (!rigid)
                for (const RigidBody* body : {c->bodyA, c->bodyB})
                    if (!body->IsStatic()) substepped[bodyIndex(body)] = 1;
        }
        for (const auto& joint : group.joints) {
            joint->matchSubsteps(rigid ? 1 : substeps, float(substep));
            if (!rigid)
                for (const RigidBody* body : {joint->getBodyA().get(), joint->getBodyB().get()})
                    if (!body->IsStatic()) substepped[bodyIndex(body)] = 1;
        }
    }
    const auto substeppedContact = [&](const ContactConstraint& c) {
        return substepped[bodyIndex(c.bodyA->IsStatic() ? c.bodyB : c.bodyA)] != 0;
    };

    // Work of each contact that is about to bounce (ContactWork), and the
    // speeds of its points before the solve that is being measured.
    auto& work = Filled(buffers.work, constraints.size());
    auto& speeds = buffers.speeds;
    const auto bouncing = [&](std::size_t j) { return bounces[j][0] > 0 || bounces[j][1] > 0; };
    const auto beforeSolve = [&](const ContactConstraint* c) {
        const auto j = static_cast<std::size_t>(c - constraints.data());
        if (bouncing(j)) speeds[j] = MeasureSpeeds(*c);
    };
    const auto afterSolve = [&](const ContactConstraint* c) {
        const auto j = static_cast<std::size_t>(c - constraints.data());
        if (bouncing(j)) work[j] += ContactWork(*c, speeds[j], MeasureSpeeds(*c));
    };

    if (std::find(groupSubstepped.begin(), groupSubstepped.end(), 1) != groupSubstepped.end()) {
        // Restitution of points that already overlap at the start of the
        // step is applied after the substeps, like the speculative bounces.
        for (std::size_t j = 0; j < constraints.size(); ++j) {
            const auto& c = constraints[j];
            if (!solved[j] || !substeppedContact(c)) continue;
            for (std::uint8_t i = 0; i < c.pointCount; ++i)
                if (c.points[i].penetration >= 0 && c.points[i].velocityBias > 0)
                    bounces[j][i] = c.points[i].velocityBias;
        }
        // Each substep integrates velocities, warm-starts the contacts and
        // solves them with a soft push-out of overlap, integrates positions,
        // then relaxes (rigid rows, no push-out) so that the push-out leaves
        // no velocity behind. The contacts keep the start-of-step manifold;
        // each row measures its separation at the current poses.
        const double inverseSubstep = 1 / substep;
        speeds.resize(constraints.size());
        const int iterations = std::max(1, config.solverIterations / substeps);
        auto& sub = Sized(buffers.sub, bodies.size());
        auto& loads = Sized(buffers.loads, bodies.size()); // length of each body's acceleration
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            if (!substepped[i]) continue;
            loads[i] = Length(start[i].ax, start[i].ay);
            bodies[i]->velocity = start[i].velocity;
            bodies[i]->angularVelocity = start[i].angularVelocity;
        }
        for (int k = 0; k < substeps; ++k) {
            for (std::size_t i = 0; i < bodies.size(); ++i) {
                if (!substepped[i]) continue;
                auto& body = *bodies[i];
                auto& u = sub[i];
                u = start[i];
                u.velocity = body.velocity;
                u.angularVelocity = body.angularVelocity;
                // The same load and limits as IntegrateVelocity, over one substep.
                double vx = body.velocity.x + u.ax * substep, vy = body.velocity.y + u.ay * substep;
                double omega = body.angularVelocity + u.alpha * substep;
                if (config.enableLinearVelocityLimit && MayExceed(vx, vy, config.maxLinearSpeed)) {
                    const double speed = std::hypot(vx, vy);
                    if (speed > config.maxLinearSpeed) {
                        const double scale = config.maxLinearSpeed / speed;
                        vx *= scale;
                        vy *= scale;
                    }
                }
                if (config.enableAngularVelocityLimit)
                    omega = std::clamp(omega, -double(config.maxAngularSpeed), double(config.maxAngularSpeed));
                body.velocity = {StateFloat(vx), StateFloat(vy)};
                body.angularVelocity = StateFloat(omega);
                u.predictedVelocity = body.velocity;
                u.predictedAngularVelocity = body.angularVelocity;
            }
            for (std::size_t g = 0; g < groups.size(); ++g) {
                if (!groupSubstepped[g]) continue;
                const auto& contacts = groups[g].contacts;
                const auto& joints = groups[g].joints;
                for (const auto* c : contacts) beforeSolve(c);
                // The warm-start factor decays the impulses once per step.
                for (const auto& joint : joints) joint->warmStart(k == 0 ? config.warmStartFactor : 1.0f);
                for (auto* c : contacts) CollisionResolver::WarmStartSubstep(*c);
                for (int iter = 0; iter < iterations; ++iter) {
                    for (const auto& joint : joints) joint->solveSubstep(jointSoftness, true);
                    for (auto* c : contacts)
                        CollisionResolver::SolveSubstep(*c, inverseSubstep, softness, config.contactPushSpeed,
                                                        true, true);
                }
            }
            for (std::size_t i = 0; i < bodies.size(); ++i) {
                if (!substepped[i]) continue;
                auto& body = *bodies[i];
                const auto& u = sub[i];
                const double dvx = double(body.velocity.x) - u.predictedVelocity.x;
                const double dvy = double(body.velocity.y) - u.predictedVelocity.y;
                const double dw = double(body.angularVelocity) - u.predictedAngularVelocity;
                const double linear = ForceLike(dvx, dvy, u.ax, u.ay, loads[i], substep);
                const double angular = ForceLike(std::abs(dw + u.alpha * substep), std::abs(u.alpha), substep);
                body.IntegratePosition(static_cast<float>(substep), u, dvx * (1 - 0.5 * linear),
                                       dvy * (1 - 0.5 * linear), dw * (1 - 0.5 * angular));
            }
            for (const auto& kinematic : kinematics)
                bodies[kinematic.index]->AdvanceKinematic(kinematic.position, kinematic.orientation, (k + 1) * substep);
            // The last relax leaves open gaps alone: the next step detects
            // them again, and clamping the approach now would slow a body
            // before its contact (and its bounce) is reached.
            const bool gapRows = k + 1 < substeps;
            for (std::size_t g = 0; g < groups.size(); ++g) {
                if (!groupSubstepped[g]) continue;
                for (const auto& joint : groups[g].joints) joint->solveSubstep(jointSoftness, false);
                for (auto* c : groups[g].contacts)
                    CollisionResolver::SolveSubstep(*c, inverseSubstep, softness, config.contactPushSpeed,
                                                    false, gapRows);
                for (const auto* c : groups[g].contacts) { afterSolve(c); addImpulses(c); }
            }
        }
    }

    // The single solve below still sees the start-of-step poses.
    for (const auto& kinematic : kinematics) {
        bodies[kinematic.index]->position = kinematic.position;
        bodies[kinematic.index]->orientation = kinematic.orientation;
    }

    speeds.resize(constraints.size());
    auto& swung = Filled(buffers.swung, bodies.size()); // already moved by a RATTLE step
    // CCD pairs have no contact until the sweep finds their impact.
    auto& mayImpact = Filled(buffers.mayImpact, bodies.size());
    if (useCcd)
        for (const auto& pair : potentialCollisions)
            if (ccdSweeps(*pair.first, *pair.second))
                mayImpact[bodyIndex(pair.first.get())] = mayImpact[bodyIndex(pair.second.get())] = 1;
    // Joints and contacts share one velocity solve, so a chain resting on a
    // box or a ragdoll on the ground gets impulses that satisfy both.
    for (std::size_t g = 0; g < groups.size(); ++g) {
        if (groupSubstepped[g]) continue;
        auto& group = groups[g];
        // Jointed bodies that touch nothing take a RATTLE step, which keeps
        // their energy (IJoint::supportsSwing).
        if (deltaTime > 0 && group.contacts.empty() && !group.joints.empty()
            && std::all_of(group.joints.begin(), group.joints.end(), [&](const IJoint* joint) {
                   return !mayImpact[bodyIndex(joint->getBodyA().get())] && !mayImpact[bodyIndex(joint->getBodyB().get())]
                       && joint->supportsSwing();
               })) {
            std::vector<std::size_t> members;
            for (const auto& joint : group.joints)
                for (const RigidBody* body : {joint->getBodyA().get(), joint->getBodyB().get()}) {
                    const std::size_t i = bodyIndex(body);
                    if (body->IsStatic() || swung[i]) continue;
                    swung[i] = 1;
                    members.push_back(i);
                }
            // Half the step's velocity change from loads, limits included.
            const auto halfLoad = [&](std::size_t i, double sign) {
                RigidBody& body = *bodies[i];
                const auto& s = start[i];
                body.velocity = {
                    StateFloat(body.velocity.x + sign * 0.5 * (double(s.predictedVelocity.x) - s.velocity.x)),
                    StateFloat(body.velocity.y + sign * 0.5 * (double(s.predictedVelocity.y) - s.velocity.y))};
                body.angularVelocity = StateFloat(body.angularVelocity
                    + sign * 0.5 * (double(s.predictedAngularVelocity) - s.angularVelocity));
            };
            for (const std::size_t i : members) halfLoad(i, -1);
            for (const auto& joint : group.joints) joint->warmStartDrift(config.warmStartFactor);
            for (int iter = 0; iter < config.solverIterations; ++iter)
                for (const auto& joint : group.joints) joint->solveDrift();
            for (const std::size_t i : members) {
                RigidBody& body = *bodies[i];
                RigidBody::StepStart drift;
                drift.velocity = body.velocity;
                drift.angularVelocity = body.angularVelocity;
                body.IntegratePosition(deltaTime, drift, 0, 0, 0);
                halfLoad(i, 1);
            }
            // A kinematic partner is at its end pose for the second half.
            for (const auto& kinematic : kinematics)
                bodies[kinematic.index]->AdvanceKinematic(kinematic.position, kinematic.orientation, dt);
            for (const auto& joint : group.joints) joint->warmStartKick(config.warmStartFactor);
            for (int iter = 0; iter < config.solverIterations; ++iter)
                for (const auto& joint : group.joints) joint->solveKick();
            for (const auto& joint : group.joints) joint->finishSwing();
            for (const auto& kinematic : kinematics) {
                bodies[kinematic.index]->position = kinematic.position;
                bodies[kinematic.index]->orientation = kinematic.orientation;
            }
            for (const std::size_t i : members) ReapplyVelocityLimits(*bodies[i], config);
            continue;
        }
        for (const auto* c : group.contacts) beforeSolve(c);
        for (const auto& joint : group.joints) joint->warmStart(config.warmStartFactor);
        for (auto* c : group.contacts) CollisionResolver::WarmStart(*c);
        for (int iter = 0; iter < config.solverIterations; ++iter) {
            for (const auto& joint : group.joints) joint->solveVelocity();
            for (auto* c : group.contacts) CollisionResolver::SolveVelocity(*c);
        }
        for (const auto* c : group.contacts) { afterSolve(c); addImpulses(c); }
    }

    // Position update. A solver velocity change no larger than the step's
    // applied load (support, friction, closing a small gap) acts like a
    // force: the body moves by half of it, the trapezoid rule, which keeps
    // resting and sliding bodies on their constant-load path with no friction
    // creep. A larger change is an impact and moves the body by all of it,
    // which is what v_n >= -gap/dt assumed. In between the two blend.
    // Substepped and swung bodies have already moved.
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (!integrated[i]) continue;
        auto& body = *bodies[i];
        if (!substepped[i] && !swung[i]) {
            // A joint or contact impulse may have passed the velocity limits.
            ReapplyVelocityLimits(body, config);
            const auto& s = start[i];
            const double dvx = double(body.velocity.x) - s.predictedVelocity.x;
            const double dvy = double(body.velocity.y) - s.predictedVelocity.y;
            const double dw = double(body.angularVelocity) - s.predictedAngularVelocity;
            const double linear = ForceLike(dvx, dvy, s.ax, s.ay, Length(s.ax, s.ay), dt);
            const double angular = ForceLike(std::abs(dw + s.alpha * dt), std::abs(s.alpha), dt);
            body.IntegratePosition(deltaTime, s, dvx * (1 - 0.5 * linear), dvy * (1 - 0.5 * linear),
                                   dw * (1 - 0.5 * angular));
        }
        body.orientation = WrapAngle(body.orientation);
    }
    for (const auto& kinematic : kinematics)
        bodies[kinematic.index]->AdvanceKinematic(kinematic.position, kinematic.orientation, dt);

    for (std::size_t j = 0; j < constraints.size(); ++j) {
        if (!solved[j]) continue;
        auto& c = constraints[j];
        if (!bouncing(j)) continue;
        const bool substepContact = substeppedContact(c);
        const BodyMotion beforeA(*c.bodyA), beforeB(*c.bodyB);
        double changes[2]{};
        // The two points of a flat contact share the bodies, so bouncing one
        // moves the other: repeat until both have their speed. A single pass
        // left a face-on hit with e = 1 five percent short, and spinning.
        for (int pass = 0; pass < BouncePasses; ++pass) {
        double largest = 0;
        for (std::uint8_t i = 0; i < c.pointCount; ++i) {
            auto& p = c.points[i];
            // A substepped point counts if any substep carried it.
            if (bounces[j][i] <= 0 || (substepContact ? p.maxNormalImpulse : p.impulse.normal) <= 0) continue;
            const DPoint a = WorldAnchor(*c.bodyA, p.localAnchorA), b = WorldAnchor(*c.bodyB, p.localAnchorB);
            const DPoint point{0.5 * (a.x + b.x), 0.5 * (a.y + b.y)};
            const DPoint rA{point.x - c.bodyA->position.x, point.y - c.bodyA->position.y};
            const DPoint rB{point.x - c.bodyB->position.x, point.y - c.bodyB->position.y};
            const DPoint vA = pointVelocity(c.bodyA, rA), vB = pointVelocity(c.bodyB, rB);
            const double normalVelocity = (vB.x - vA.x) * c.normal.x + (vB.y - vA.y) * c.normal.y;
            const double total = std::max(p.impulse.normal + p.normalMass * (bounces[j][i] - normalVelocity), 0.0);
            const double change = total - p.impulse.normal;
            changes[i] += change;
            largest = std::max(largest, std::abs(change) - 1e-6 * total);
            p.impulse.normal = total;
            if (c.cache) c.cache->contacts[i].impulse.normal = total;
            const DPoint impulse{c.normal.x * change, c.normal.y * change};
            for (const auto& [body, r, sign] : {std::tuple<RigidBody*, DPoint, double>{c.bodyA, rA, -1.0},
                                                {c.bodyB, rB, 1.0}}) {
                if (body->IsStatic()) continue;
                body->velocity = {static_cast<float>(body->velocity.x + sign * body->inverseMass * impulse.x),
                                  static_cast<float>(body->velocity.y + sign * body->inverseMass * impulse.y)};
                body->angularVelocity = static_cast<float>(
                    body->angularVelocity + sign * body->inverseInertia * Cross(r, impulse));
            }
        }
        if (c.pointCount < 2 || largest <= 0) break;
        }
        if (changes[0] == 0 && changes[1] == 0) continue;
        stepImpulses[j] += changes[0] + changes[1];
        const BodyMotion afterA(*c.bodyA), afterB(*c.bodyB);
        // Kinetic energy that part of the bounce adds.
        const auto gain = [&](double part) {
            double energy = 0;
            for (const auto& [body, from, to] : {std::tuple<const RigidBody*, const BodyMotion*, const BodyMotion*>{
                     c.bodyA, &beforeA, &afterA}, {c.bodyB, &beforeB, &afterB}}) {
                if (body->IsStatic()) continue;
                const RigidBody* other = body == c.bodyA ? c.bodyB : c.bodyA;
                // In the frame of a static partner, which may move.
                const Vector2 frame = other->IsStatic() ? other->velocity : Vector2{};
                const double dx = double(to->velocity.x) - from->velocity.x, dy = double(to->velocity.y) - from->velocity.y;
                const double dw = double(to->angularVelocity) - from->angularVelocity;
                energy += part * body->mass * (dx * (double(from->velocity.x) - frame.x + 0.5 * part * dx)
                                               + dy * (double(from->velocity.y) - frame.y + 0.5 * part * dy))
                    + part * body->inertia * dw * (from->angularVelocity + 0.5 * part * dw);
            }
            return energy;
        };
        const double budget = std::max(-work[j], 0.0), all = gain(1);
        if (all <= budget * (1 + BounceTolerance)) continue;
        const double part = BounceFraction(budget, gain(0.5), all);
        stepImpulses[j] -= (1 - part) * (changes[0] + changes[1]);
        for (const auto& [body, from, to] : {std::tuple<RigidBody*, const BodyMotion*, const BodyMotion*>{
                 c.bodyA, &beforeA, &afterA}, {c.bodyB, &beforeB, &afterB}}) {
            if (body->IsStatic()) continue;
            body->velocity = from->velocity + (to->velocity - from->velocity) * static_cast<float>(part);
            body->angularVelocity = static_cast<float>(
                from->angularVelocity + part * (double(to->angularVelocity) - from->angularVelocity));
        }
        for (std::uint8_t i = 0; i < c.pointCount; ++i) {
            c.points[i].impulse.normal -= (1 - part) * changes[i];
            if (c.cache) c.cache->contacts[i].impulse.normal = c.points[i].impulse.normal;
        }
    }

    if (useCcd) impacts = advanceCcd(deltaTime, statistics);
    // Bounces, CCD impacts and the substeps' contact impulses come after the
    // limits as well; the next step starts inside them.
    for (std::size_t i = 0; i < bodies.size(); ++i)
        if (integrated[i]) ReapplyVelocityLimits(*bodies[i], config);

    // Position correction and the contact lifecycle use the integrated poses,
    // as the legacy order did. The start-of-step manifold has done its job
    // (the velocity solve); for spinning bodies its normal and points are
    // stale.
    // The start-of-step entry of a contact of candidate pair n, if any.
    const auto entryOf = [&](std::size_t n, const ContactKey& key) {
        for (std::size_t j = firstEntry[n]; j < firstEntry[n + 1]; ++j)
            if (entries[j].key == key) return j;
        return StepScratch::NoEntry;
    };
    auto& ended = scratch->ended;
    auto& endCaches = scratch->endCaches;
    auto& endConstraints = scratch->endConstraints;
    ended.clear();
    endCaches.clear();
    endConstraints.clear();
    manifolds.clear();
    pieces.clear();
    for (std::size_t n = 0; n < potentialCollisions.size(); ++n) {
        const auto& pair = potentialCollisions[n];
        const std::size_t first = pieces.size();
        if (!pair.first->IsAwake() && !pair.second->IsAwake()) {
            // Nothing moved: sleeping contacts keep their start-of-step manifolds.
            for (std::size_t j = firstEntry[n]; j < firstEntry[n + 1]; ++j)
                if (touchingStart[j]) ended.push_back({entries[j].key, entries[j].manifold, &pair, j});
            continue;
        }
        AddPieces(pair, n, touchTolerance, pieces);
        for (std::size_t p = first; p < pieces.size(); ++p) {
            manifolds.push_back(CheckPiece(pair, pieces[p], touchTolerance));
            CollisionManifold& manifold = manifolds.back();
            if (manifold.hasCollision && manifold.penetration < -touchTolerance) manifold.hasCollision = false;
            if (manifold.hasCollision) CanonicalizeManifold(manifold);
        }
    }
    endCaches.reserve(pieces.size()); // the constraints point into it
    endConstraints.reserve(pieces.size());
    const std::vector<char> endSeams = seamContacts(manifolds);
    for (std::size_t m = 0; m < pieces.size(); ++m) {
        const auto& pair = potentialCollisions[pieces[m].pair];
        RigidBody* a = pair.first.get();
        RigidBody* b = pair.second.get();
        const CollisionManifold& manifold = manifolds[m];
        if (!manifold.hasCollision || endSeams[m]) continue;
        ContactSettings settings;
        if (!resolveContact(manifold, settings)) continue;
        const ContactKey key = ContactKey::From(manifold);
        ended.push_back({key, manifold, &pair, entryOf(pieces[m].pair, key)});
        const RigidBody* dynamic = a->IsAwake() ? a : b;
        const RigidBody* other = dynamic == a ? b : a;
        if (!other->IsStatic() && !other->IsAwake()) continue; // Woken next step via its Begin event.
        // A CCD impact can wake a sleeping body after the solve groups were
        // formed; its island has no group, so it joins its partner's group,
        // or (both woken that way) is left to next step's solve.
        std::size_t group = groupOfRoot[root(islandOf(dynamic))];
        if (group == none && !other->IsStatic()) group = groupOfRoot[root(islandOf(other))];
        if (group == none) continue;
        endCaches.emplace_back();
        endConstraints.push_back(CollisionResolver::PrepareConstraint(manifold, endCaches.back(), config, true, &settings));
        groups[group].positionContacts.push_back(&endConstraints.back());
    }

    for (std::size_t g = 0; g < groups.size(); ++g) {
        for (int iter = 0; iter < config.solverIterations; ++iter) {
            bool done = true;
            for (auto* c : groups[g].positionContacts) done = CollisionResolver::SolvePosition(*c) && done;
            // A soft joint's separation under load stays with its soft rows
            // up to half the slop; projecting it away would make the next
            // step's rows pull it back, a jitter at rest.
            for (const auto& joint : groups[g].joints)
                done = (groupSubstepped[g]
                    ? joint->solveSubstepPosition(0.5f * config.penetrationSlop, config.penetrationSlop,
                                                  config.maxPositionCorrection)
                    : joint->solvePosition(config.penetrationSlop, config.maxPositionCorrection)) && done;
            if (done) break;
        }
    }
    if (useCcd) sweepCcdCorrections(deltaTime);
    // Where each body would be without contacts and joints.
    for (std::size_t i = 0; i < bodies.size(); ++i)
        guardFree[i] = guardPositions[i] + start[i].predictedVelocity * deltaTime;
    if (deltaTime > 0) stopAtStatics(guardPositions, guardAngles, guardFree);

    for (std::size_t k = 0; k < islands.size(); ++k) {
        if (!awakeIsland[k] || !config.enableSleeping || deltaTime <= 0) continue;
        auto& island = islands[k];
        bool canSleep = std::none_of(island.joints.begin(), island.joints.end(),
            [](const IJoint* joint) { return joint->preventsSleeping(); });
        for (auto* body : island.bodies) {
            const float specificEnergy = 0.5f*(body->velocity.magnitudeSquared()
                + body->inertia*body->inverseMass*body->angularVelocity*body->angularVelocity);
            if (specificEnergy <= config.sleepEnergyThreshold) body->sleepTime += deltaTime;
            else body->sleepTime = 0;
            canSleep = canSleep && body->sleepTime >= config.sleepTimeThreshold;
        }
        if (canSleep) {
            for (auto* body : island.bodies) {
                body->awake = false; body->velocity = {}; body->angularVelocity = 0;
                body->force = {}; body->torque = 0;
            }
            statistics.sleepingBodyCount += static_cast<std::uint32_t>(island.bodies.size());
        }
    }

    for (auto& contact : ended) {
        // Listeners see touching contacts only; a residual gap reads as zero.
        auto& manifold = contact.manifold;
        manifold.penetration = 0;
        for (std::uint8_t i = 0; i < manifold.contactCount; ++i) {
            manifold.contacts[i].penetration = std::max(manifold.contacts[i].penetration, 0.0f);
            manifold.penetration = std::max(manifold.penetration, manifold.contacts[i].penetration);
        }
        statistics.resolvedContactCount += std::max<std::uint32_t>(manifold.contactCount, 1);
        publishContact(contact.key, manifold, contact.pair->first, contact.pair->second, false);
        if (contact.entry != StepScratch::NoEntry)
            reportImpact(contact.key, approachSpeeds[contact.entry], stepImpulses[contact.entry]);
    }
}

bool World::pairCollides(const CollisionPair& pair) const {
    // Sensor pairs never become contacts or CCD sweeps; SplitCandidates
    // routes them to the end-of-step overlap test instead.
    return passesFilter(pair) && !HasSensor(pair);
}

bool World::passesFilter(const CollisionPair& pair) const {
    if (!pair.first || !pair.second || !pair.first->CanCollideWith(*pair.second)) return false;
    if (!jointedPairs.empty() || !passingPairs.empty()) {
        const ContactKey key = ContactKey::From(pair.first.get(), pair.second.get());
        if (jointedPairs.count(key) || passingPairs.count(key)) return false;
    }
    return !contactFilter || contactFilter(*pair.first, *pair.second);
}

void World::findPassingPairs() {
    passingPairs.clear();
    // A body rests a little inside what holds it up, so it counts as above
    // the platform down to two slops below its face. Once held up it stays
    // so until the contact ends, however deep a load presses it.
    const double tolerance = std::max(2.0 * simulationConfig.penetrationSlop, 1e-4);
    for (const auto& platform : bodies) {
        if (!platform->IsOneWay() || platform->IsSensor()) continue;
        const Vector2 up = platform->GetWorldVector(platform->GetOneWayNormal());
        const double face = Support(*platform, up);
        for (const auto& other : bodies) {
            if (other == platform || other->IsSensor() || (platform->IsStatic() && other->IsStatic())) continue;
            const ContactKey key = ContactKey::From(platform.get(), other.get());
            if (!other->IgnoresOneWay()
                && (heldPairs.count(key) || -Support(*other, up * -1.0f) >= face - tolerance)) continue;
            passingPairs.insert(key);
        }
    }
}

bool World::resolveContact(const CollisionManifold& manifold, ContactSettings& settings) {
    const bool oneWay = manifold.A->IsOneWay() || manifold.B->IsOneWay();
    for (const RigidBody* platform : {manifold.A, manifold.B}) {
        if (!platform->IsOneWay()) continue;
        // Its ends and its underside never block, only its face.
        const Vector2 outward = platform == manifold.A ? manifold.normal : manifold.normal * -1.0f;
        if (outward.dot(platform->GetWorldVector(platform->GetOneWayNormal())) < 0.5f) return false;
    }
    if (preSolve) {
        const auto [known, inserted] = resolvedContacts.try_emplace(ContactKey::From(manifold));
        if (inserted) {
            ContactSettings chosen = DefaultContactSettings(*manifold.A, *manifold.B);
            preSolve(manifold, chosen);
            const auto valid = [](float value) { return std::isfinite(value) && value >= 0; };
            if (!valid(chosen.staticFriction) || !valid(chosen.dynamicFriction) || !valid(chosen.restitution)
                || chosen.restitution > 1 || !std::isfinite(chosen.surfaceSpeed))
                throw std::invalid_argument("Pre-solve contact settings are invalid.");
            known->second = chosen;
        }
        settings = known->second;
    } else {
        settings = DefaultContactSettings(*manifold.A, *manifold.B);
    }
    if (settings.enabled && oneWay) heldNow.insert(ContactKey::From(manifold.A, manifold.B));
    return settings.enabled;
}

void World::addKinematicSensorPairs(std::vector<CollisionPair>& sensorPairs) const {
    std::vector<const RigidBodyPtr*> kinematics, sensors;
    for (const auto& body : bodies) {
        if (body->IsKinematic()) kinematics.push_back(&body);
        else if (body->IsStatic() && body->IsSensor()) sensors.push_back(&body);
    }
    if (kinematics.empty()) return;
    const auto add = [&](const RigidBodyPtr& a, const RigidBodyPtr& b) {
        const CollisionPair pair(a, b);
        if (a->IsSensor() == b->IsSensor() || !a->GetAABB().IsOverlapping(b->GetAABB()) || !passesFilter(pair)) return;
        sensorPairs.push_back(pair);
    };
    for (std::size_t i = 0; i < kinematics.size(); ++i) {
        const RigidBodyPtr& mover = *kinematics[i];
        for (std::size_t j = i + 1; j < kinematics.size(); ++j) add(mover, *kinematics[j]);
        if (!mover->IsSensor()) for (const auto* sensor : sensors) add(mover, *sensor);
        else for (const auto& body : bodies) if (body->IsStatic() && !body->IsKinematic()) add(mover, body);
    }
}

void World::reportImpact(const ContactKey& key, double approachSpeed, double impulse) {
    const auto found = contactEvents.find(key);
    if (found == contactEvents.end() || found->second.activeStep != stepStamp) return;
    // Impulses are kept in double and may pass the float range.
    const auto stored = [](double value) {
        return static_cast<float>(std::clamp(value, 0.0, double(std::numeric_limits<float>::max())));
    };
    CollisionEvent& event = found->second.event;
    event.approachSpeed = std::max(event.approachSpeed, stored(approachSpeed));
    event.impulse = stored(double(event.impulse) + impulse);
    CollisionEvent& waiting = pendingEvents[found->second.pendingIndex].event;
    waiting.approachSpeed = event.approachSpeed;
    waiting.impulse = event.impulse;
}

void World::breakJoints() {
    for (std::size_t i = 0; i < joints.size();) {
        const JointPtr joint = joints[i];
        const Vector2 reaction = joint->getReactionForce();
        const double force = std::hypot(double(reaction.x), double(reaction.y)), torque = std::abs(joint->getReactionTorque());
        if (force <= joint->getBreakForce() && torque <= joint->getBreakTorque()) { ++i; continue; }
        joint->getBodyA()->Wake(); joint->getBodyB()->Wake();
        joints.erase(joints.begin() + static_cast<std::ptrdiff_t>(i));
        pendingBreaks.push_back({joint, static_cast<float>(force), static_cast<float>(torque)});
    }
}

std::size_t World::searchBodyIndex(const RigidBody* body) const {
    for (std::size_t i = 0; i < bodies.size(); ++i)
        if (bodies[i].get() == body) return i;
    return bodies.size();
}

void World::throwUnknownBody() {
    throw std::out_of_range("Body is not in this world.");
}

bool World::publishContact(const ContactKey& key, const CollisionManifold& manifold,
    const RigidBodyPtr& bodyA, const RigidBodyPtr& bodyB, bool skipIfActive) {
    const bool sensor = bodyA && bodyB && (bodyA->IsSensor() || bodyB->IsSensor());
    auto [it, inserted] = contactEvents.try_emplace(key);
    PendingEvent& event = it->second;
    if (!inserted && skipIfActive && event.activeStep == stepStamp) return false;
    bool begins = inserted;
    if (!inserted && event.event.sensor != sensor) {
        // SetSensor changed the pair's kind: end the old lifecycle first.
        event.phase = EventPhase::End;
        pendingEvents.push_back(event);
        begins = true;
    }
    event.phase = begins ? EventPhase::Begin : EventPhase::Persist;
    event.event = {key.first, key.second, manifold.normal, manifold.penetration,
        manifold.contacts, manifold.contactCount};
    event.event.sensor = sensor;
    event.event.partA = manifold.partA;
    event.event.partB = manifold.partB;
    event.manifold = manifold;
    event.bodyA = bodyA;
    event.bodyB = bodyB;
    event.activeStep = stepStamp;
    event.pendingIndex = pendingEvents.size();
    pendingEvents.push_back(event);
    return true;
}

namespace {
// Exact translational sweep of a pair that includes a circle, from the bodies'
// current poses; the normal points from a to b. The other body must not
// rotate over the sweep (advanceCcd sends rotating pairs to TimeOfImpact).
// core < 1 sweeps each circle's core, a circle of core times its radius.
SweepHit SweepPair(const RigidBody& a, Vector2 da, const RigidBody& b, Vector2 db, float core = 1) {
    SweepHit hit;
    const auto typeA = a.shape->type, typeB = b.shape->type;
    const auto radius = [core](const RigidBody& circle) {
        return core == 1 ? circle.shape->GetRadius() : core * circle.shape->GetRadius();
    };
    if (typeA == ShapeType::CAPSULE || typeB == ShapeType::CAPSULE) {
        const bool firstCircle = typeA == ShapeType::CIRCLE;
        const RigidBody& circle = firstCircle ? a : b;
        const RigidBody& capsuleBody = firstCircle ? b : a;
        const auto& capsule = static_cast<const Capsule&>(*capsuleBody.shape);
        const Vector2 axis = Matrix2x2::rotation(capsuleBody.orientation) * Vector2{1, 0};
        hit = SweepCircleCapsule(circle.position, firstCircle ? da : db, radius(circle),
            capsuleBody.position - axis*capsule.GetHalfLength(),
            capsuleBody.position + axis*capsule.GetHalfLength(), capsule.GetRadius(),
            firstCircle ? db : da);
        if (!firstCircle) hit.normal = hit.normal*-1.0f;
    } else if (typeA == ShapeType::CIRCLE && typeB == ShapeType::CIRCLE) {
        hit = SweepCircleCircle(a.position, da, radius(a), b.position, db, radius(b));
    } else {
        const bool firstCircle = typeA == ShapeType::CIRCLE;
        const RigidBody& circle = firstCircle ? a : b;
        const RigidBody& polygon = firstCircle ? b : a;
        std::vector<Vector2> vertices;
        const auto rotation = Matrix2x2::rotation(polygon.orientation);
        const auto& local = static_cast<const Polygon*>(polygon.shape.get())->getVertices();
        vertices.reserve(local.size());
        for (const auto& v : local)
            vertices.push_back(polygon.position + rotation*v);
        // The local outline was validated when the Polygon was built; the
        // rounded world copy may not pass that check again (it is swept as is).
        hit = Detail::SweepCirclePolygonRounded(circle.position, firstCircle ? da : db, radius(circle),
            vertices, firstCircle ? db : da);
        if (!firstCircle) hit.normal = hit.normal*-1.0f;
    }
    return hit;
}

bool HasCircle(const RigidBody& a, const RigidBody& b) {
    return !a.IsCompound() && !b.IsCompound()
        && (a.shape->type == ShapeType::CIRCLE || b.shape->type == ShapeType::CIRCLE);
}

// The distance a touching pair that is not closing may fall to before CCD
// acts on it (a rotation or a change of motion can close it later in the
// sweep). A shallow pair may sink to touchTolerance of overlap; a deeper one
// (held there by the contact solve) only by a small step, so that the
// allowance cannot add up from step to step.
// The signed distance a touching pair may fall to before CCD stops it: two
// slops of overlap, or three quarters of the thinner shape's smallest
// half-width if that is less, so that it never reaches the far side.
double AllowedDepth(const Detail::CcdProxy& a, const Detail::CcdProxy& b, double slop) {
    return -std::min(0.75 * std::min(a.thickness, b.thickness), 2.0 * slop);
}

double TouchingGoal(double distance, double touchTolerance) {
    const double step = 0.5 * touchTolerance;
    return distance > step - touchTolerance ? -touchTolerance : distance - step;
}

constexpr double kTwoPi = 6.283185307179586;
}

void World::recordCcdStart() {
    if (!scratch) scratch = std::make_unique<StepScratch>();
    scratch->ccdStarts.resize(bodies.size());
    scratch->ccdStartAngles.resize(bodies.size());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        scratch->ccdStarts[i] = bodies[i]->position;
        scratch->ccdStartAngles[i] = bodies[i]->orientation;
    }
}

std::vector<CollisionManifold> World::advanceCcd(float deltaTime, SimulationStatistics& statistics) {
    if (!scratch) scratch = std::make_unique<StepScratch>();
    const std::size_t count = bodies.size();
    const auto& starts = scratch->ccdStarts;
    const auto& startAngles = scratch->ccdStartAngles;
    // Every return leaves the poses sweepCcdCorrections starts from. Sized
    // here so that the recording itself cannot throw.
    scratch->ccdPositions.resize(count);
    scratch->ccdAngles.resize(count);
    // Rotation over the rest of the step. A body that turns this step is
    // swept from its start orientation (turning); unless an impact or a
    // freeze changes its spin, it ends at its integrated orientation exactly.
    // A circle's orientation does not change its outline, so it is never
    // swept (its spin stays 0 here and the exact circle sweeps apply). It
    // only tracks the angle its spin has reached (rollAngle): an impact that
    // changes the spin leaves it at the old spin's angle up to the impact
    // plus the new spin's after it.
    std::vector<double> spin(count, 0.0), angle(count, 0.0);
    std::vector<float> endAngle(count, 0.0f);
    std::vector<char> turning(count, 0), changed(count, 0);
    std::vector<double> rollSpin(count, 0.0), rollAngle(count, 0.0);
    std::vector<char> rolling(count, 0), rollChanged(count, 0);
    // Likewise a body whose motion no impact or freeze changed ends a
    // completed sweep at its integrated position exactly, rather than at the
    // sum of the pieces it was advanced by.
    std::vector<Vector2> endPosition(count);
    std::vector<char> moved(count, 0);
    bool complete = false;
    struct RecordPoses {
        World& world;
        const std::vector<char>& turning;
        const std::vector<char>& changed;
        const std::vector<char>& rollChanged;
        const std::vector<double>& angle;
        const std::vector<double>& rollAngle;
        const std::vector<float>& endAngle;
        const std::vector<Vector2>& endPosition;
        const std::vector<char>& moved;
        const bool& complete;
        ~RecordPoses() {
            for (std::size_t i = 0; i < world.bodies.size(); ++i) {
                if (turning[i])
                    world.bodies[i]->orientation = changed[i]
                        ? std::remainder(static_cast<float>(angle[i]), 6.283185307179586f) : endAngle[i];
                else if (rollChanged[i])
                    world.bodies[i]->orientation = std::remainder(static_cast<float>(rollAngle[i]), 6.283185307179586f);
                // Nothing stops a kinematic body, not even a spent budget.
                if ((complete && !moved[i]) || world.bodies[i]->IsKinematic()) world.bodies[i]->position = endPosition[i];
                world.scratch->ccdPositions[i] = world.bodies[i]->position;
                world.scratch->ccdAngles[i] = world.bodies[i]->orientation;
            }
        }
    } record{*this, turning, changed, rollChanged, angle, rollAngle, endAngle, endPosition, moved, complete};
    auto& proxies = scratch->ccdProxies;
    auto& sweepable = scratch->ccdSweepable;
    // Everything below that is about outlines goes by part; a body that is
    // not a compound has one.
    auto& firstPart = scratch->ccdFirstPart;
    firstPart.assign(count + 1, 0);
    for (std::size_t i = 0; i < count; ++i) firstPart[i + 1] = firstPart[i] + bodies[i]->GetPartCount();
    const std::size_t partCount = firstPart[count];
    std::vector<std::size_t> owner(partCount);
    proxies.resize(partCount);
    sweepable.assign(partCount, 0);
    std::vector<Vector2> motion(count);
    for (std::size_t i=0; i<count; ++i) {
        RigidBody& body = *bodies[i];
        for (std::size_t p = firstPart[i]; p < firstPart[i + 1]; ++p) {
            owner[p] = i;
            sweepable[p] = Detail::MakePartProxy(*body.shape, p - firstPart[i], proxies[p]);
        }
        motion[i] = (body.position-starts[i])/deltaTime;
        endPosition[i] = body.position;
        body.position = starts[i];
        // The integrated turn, on the branch nearest angularVelocity * dt.
        double turn = std::remainder(double(body.orientation) - startAngles[i], kTwoPi);
        turn += kTwoPi * std::round((double(body.angularVelocity) * deltaTime - turn) / kTwoPi);
        if (turn == 0 || !std::isfinite(turn)) continue;
        if (body.shape->type == ShapeType::CIRCLE) {
            rolling[i] = 1;
            rollSpin[i] = turn / deltaTime;
            rollAngle[i] = startAngles[i];
            continue;
        }
        turning[i] = 1;
        spin[i] = turn / deltaTime;
        angle[i] = startAngles[i];
        endAngle[i] = body.orientation;
        body.orientation = startAngles[i];
    }
    std::vector<CollisionManifold> impacts;
    // Pairs given an impulse so far this step, by part index, and those given
    // a second one (pressed back after their first).
    std::vector<std::pair<std::size_t, std::size_t>> impulsed, pressed;
    // Pairs whose impact was at a seam of static bodies (see seamContacts).
    // They get no impulse and are only kept from passing through each other.
    std::vector<std::pair<std::size_t, std::size_t>> seamed;
    const auto isSeamed = [&](std::size_t i, std::size_t j) {
        return !seamed.empty() && std::find(seamed.begin(), seamed.end(), std::make_pair(i, j)) != seamed.end();
    };
    // A pair this close (or closer) to contact is touching, the same
    // tolerance at which the step's contacts count as touching.
    const float touchTolerance = std::max(0.25f * simulationConfig.penetrationSlop, 1e-6f);
    // TimeOfImpact stops a pair between target and target + tolerance apart,
    // inside the touching band.
    const double target = 0.5 * touchTolerance, tolerance = 0.25 * touchTolerance;
    const auto motionOf = [&](std::size_t i) {
        const RigidBody& body = *bodies[i];
        return Detail::CcdMotion{{body.position.x, body.position.y, turning[i] ? angle[i] : double(body.orientation)},
                                 motion[i].x, motion[i].y, spin[i]};
    };
    // Impact: an impulse at the contact. Freeze: a pair pressed together past
    // its allowed depth stops moving for the rest of the step. Advance: time
    // moves to a contact that is not closing (nothing to resolve there).
    enum class Kind { Impact, Freeze, Advance };
    float remaining = deltaTime;
    std::vector<char> frozen(count, 0);
    // Impacts and advances so far; freezes are free (see below).
    int used = 0;
    // Candidate pairs, sorted by (i, j): every pair the loop below could act
    // on, so that it scans these rather than all pairs. A body's bounds hold
    // it over the rest of the step from its pose when they were taken (a
    // turning body by its bounding circle), grown by a margin that covers the
    // touching band, float drift and the distance from which TimeOfImpact
    // could still use up its iterations (each one advances at least
    // (gap - target) / closing-speed bound). A pair whose bounds stay apart
    // can then never be offered. An impact changes the motion of its two
    // bodies, so their bounds are taken again and their pairs rescanned; a
    // freeze only stops bodies, which the old bounds still hold.
    struct Bounds { double minX, minY, maxX, maxY; };
    // Those of a part that is never swept are empty and overlap nothing.
    constexpr double endless = std::numeric_limits<double>::infinity();
    std::vector<Bounds> bounds(partCount, Bounds{endless, endless, -endless, -endless});
    const auto takeBounds = [&](std::size_t p) {
        const std::size_t i = owner[p];
        const RigidBody& body = *bodies[i];
        const Detail::CcdProxy& proxy = proxies[p];
        const double px = body.position.x, py = body.position.y;
        const double ex = px + double(motion[i].x) * remaining, ey = py + double(motion[i].y) * remaining;
        double lowX = std::min(px, ex), lowY = std::min(py, ey), highX = std::max(px, ex), highY = std::max(py, ey);
        if (turning[i]) {
            const double r = proxy.reach + proxy.radius;
            lowX -= r; lowY -= r; highX += r; highY += r;
        } else {
            const Detail::CosSin rotation = Detail::CachedCosSin(double(body.orientation));
            const double c = rotation.cosine, s = rotation.sine;
            double minX = std::numeric_limits<double>::infinity(), minY = minX, maxX = -minX, maxY = -minX;
            for (std::size_t k = 0; k < proxy.count; ++k) {
                const Vector2& v = proxy.vertex(k);
                const double x = c * v.x - s * v.y, y = s * v.x + c * v.y;
                minX = std::min(minX, x); maxX = std::max(maxX, x);
                minY = std::min(minY, y); maxY = std::max(maxY, y);
            }
            lowX += minX - proxy.radius; lowY += minY - proxy.radius;
            highX += maxX + proxy.radius; highY += maxY + proxy.radius;
        }
        const double speed = std::hypot(double(motion[i].x), double(motion[i].y)) + std::abs(spin[i]) * proxy.reach;
        const double scale = std::max({std::abs(lowX), std::abs(lowY), std::abs(highX), std::abs(highY)});
        const double margin = 2.0 * touchTolerance + 1e-5 * (1.0 + scale) + double(remaining) * speed / 16.0;
        Bounds b{lowX - margin, lowY - margin, highX + margin, highY + margin};
        if (!(std::isfinite(b.minX) && std::isfinite(b.minY) && std::isfinite(b.maxX) && std::isfinite(b.maxY))) {
            const double inf = std::numeric_limits<double>::infinity();
            b = {-inf, -inf, inf, inf};
        }
        bounds[p] = b;
    };
    const auto apart = [](const Bounds& p, const Bounds& q) {
        return p.maxX < q.minX || q.maxX < p.minX || p.maxY < q.minY || q.maxY < p.minY;
    };
    // The loop's own filters, less the closing tests (it repeats all of them).
    // Asked only of the few parts whose bounds meet.
    const auto candidate = [&](std::size_t p1, std::size_t p2) {
        const std::size_t i = owner[p1], j = owner[p2];
        const auto& a = bodies[i]; const auto& b = bodies[j];
        if ((!a->IsCcdEnabled() && !b->IsCcdEnabled()) ||
            (a->IsStatic() && b->IsStatic()) || !sweepable[p1] || !sweepable[p2]) return false;
        const auto still = [&](std::size_t k) { return motion[k].x == 0 && motion[k].y == 0 && spin[k] == 0; };
        if (still(i) && still(j)) return false;
        return pairCollides({a, b});
    };
    std::vector<std::pair<std::size_t, std::size_t>> candidates;
    for (std::size_t p = 0; p < partCount; ++p)
        if (sweepable[p]) takeBounds(p);
    for (std::size_t p = 0; p < partCount; ++p) {
        if (!sweepable[p] || !bodies[owner[p]]->IsCcdEnabled()) continue;
        const Bounds box = bounds[p];
        for (std::size_t q = 0; q < partCount; ++q) {
            if (apart(box, bounds[q])) continue;
            // A pair of two CCD bodies is found from its lower index only.
            if (owner[q] == owner[p] || (q < p && bodies[owner[q]]->IsCcdEnabled())) continue;
            if (candidate(std::min(p, q), std::max(p, q))) candidates.emplace_back(std::min(p, q), std::max(p, q));
        }
    }
    std::sort(candidates.begin(), candidates.end());
    const auto rescan = [&](std::size_t k) {
        const std::size_t before = candidates.size();
        for (std::size_t p = firstPart[k]; p < firstPart[k + 1]; ++p) {
            if (!sweepable[p]) continue;
            takeBounds(p);
            const Bounds box = bounds[p];
            for (std::size_t q = 0; q < partCount; ++q)
                if (!apart(box, bounds[q]) && owner[q] != k && candidate(std::min(p, q), std::max(p, q)))
                    candidates.emplace_back(std::min(p, q), std::max(p, q));
        }
        if (candidates.size() == before) return;
        std::sort(candidates.begin(), candidates.end());
        candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
    };
    // Pairs that touch without a contact: a one-way platform's ends, or what
    // the pre-solve callback turned off.
    std::vector<std::pair<std::size_t, std::size_t>> ignored;
    while (used < simulationConfig.maximumCcdImpacts) {
        bool found = false, exact = true;
        float earliest = 1;
        Kind kind = Kind::Impact;
        SweepHit exactHit;
        Detail::CcdSeparation separation;
        std::size_t hitP = 0, hitQ = 0;
        const auto offer = [&](float fraction, Kind k, std::size_t p, std::size_t q) {
            if (found && !(fraction < earliest)) return false;
            found = true; earliest = fraction; kind = k; hitP = p; hitQ = q;
            return true;
        };
        for (const auto& pair : candidates) {
            {
                const std::size_t p = pair.first, q = pair.second, i = owner[p], j = owner[q];
                if (!ignored.empty() && std::find(ignored.begin(), ignored.end(), pair) != ignored.end()) continue;
                const auto& a = bodies[i]; const auto& b = bodies[j];
                if ((!a->IsCcdEnabled() && !b->IsCcdEnabled()) ||
                    (a->IsStatic() && b->IsStatic()) || !sweepable[p] || !sweepable[q] || !pairCollides({a, b})) continue;
                const auto still = [&](std::size_t k) { return motion[k].x == 0 && motion[k].y == 0 && spin[k] == 0; };
                if (still(i) && still(j)) continue;
                // A frozen body cannot be stopped again; a kinematic one never is.
                if ((frozen[i] && b->IsStatic()) || (frozen[j] && a->IsStatic())) continue;
                const bool impulsedPair =
                    std::find(impulsed.begin(), impulsed.end(), std::make_pair(p, q)) != impulsed.end();
                if (HasCircle(*a, *b) && spin[i] == 0 && spin[j] == 0) {
                    // The exact circle sweeps, where nothing rotates.
                    const Vector2 da = motion[i]*remaining, db = motion[j]*remaining;
                    SweepHit hit = SweepPair(*a, da, *b, db);
                    // Ignore separating pairs and pairs resting in contact.
                    const Vector2 relative = motion[j]-motion[i];
                    if (!hit.hit || relative.dot(hit.normal) >= -1e-6f) continue;
                    // A pair that still approaches while touching after its own
                    // impulse is held by a neighbour: a body pressed between two
                    // others, or resting in a stack. Pairwise impulses only pass
                    // the approach back and forth between such contacts (each
                    // round removes a share set by the mass ratio), so they would
                    // spend the whole budget without advancing time. The step's
                    // contact solve, which sees all of them together, owns that
                    // approach; here only the circles' cores (a quarter of their
                    // radius) are swept, so the pair cannot pass through each
                    // other unnoticed. A pair whose cores touch as well is frozen
                    // for the rest of the step: an impulse there has already
                    // failed to stop the approach (it acts at the contact point,
                    // where the bodies' spin may already separate them, while
                    // the sweep only sees the centres' motion), so repeating it
                    // would loop, and letting the pair move on lets it through.
                    Kind k = Kind::Impact;
                    const double travel = (db-da).magnitude();
                    if (isSeamed(p, q)) {
                        hit = SweepPair(*a, da, *b, db, 0.25f);
                        if (!hit.hit || relative.dot(hit.normal) >= -1e-6f) continue;
                        if (offer(hit.fraction, Kind::Freeze, p, q)) exact = true;
                        continue;
                    }
                    if (hit.fraction * travel <= touchTolerance && impulsedPair) {
                        hit = SweepPair(*a, da, *b, db, 0.25f);
                        if (!hit.hit || relative.dot(hit.normal) >= -1e-6f) continue;
                        if (hit.fraction * travel <= touchTolerance) { k = Kind::Freeze; hit.fraction = 0; }
                    }
                    if (offer(hit.fraction, k, p, q)) { exact = true; exactHit = hit; }
                    continue;
                }
                // Every other pair: conservative advancement on the signed
                // distance, with rotation.
                const Detail::CcdMotion ma = motionOf(i), mb = motionOf(j);
                const Detail::CcdSeparation now = Detail::ComputeSeparation(proxies[p], ma.pose, proxies[q], mb.pose);
                const bool approaching = Detail::ClosingSpeed(now, ma, ma.pose, mb, mb.pose) < -1e-6;
                // A touching pair is a contact that the step's contact solve
                // owns (as in Box2D, CCD guards these against tunnelling only):
                // it may sink to a set depth before CCD acts, two slops or
                // three quarters of the thinner shape's half-width if that is
                // less, so it never reaches the far side. There it gets an
                // impulse; pressed in again, one more; after that it is frozen
                // (otherwise two contacts of a wedged body take turns, each
                // impulse passing part of the approach to the other, and a
                // pile of resting CCD bodies spends the budget every step).
                const double deep = AllowedDepth(proxies[p], proxies[q], simulationConfig.penetrationSlop);
                double goal = target;
                if (isSeamed(p, q)) {
                    if (now.distance <= deep + tolerance) {
                        if (approaching && offer(0, Kind::Freeze, p, q)) exact = false;
                        continue;
                    }
                    goal = deep;
                } else if (now.distance <= touchTolerance) {
                    if (approaching) {
                        // Already that deep and still closing: frozen at once.
                        if (now.distance <= deep + tolerance
                            || std::find(pressed.begin(), pressed.end(), std::make_pair(p, q)) != pressed.end()) {
                            if (offer(0, Kind::Freeze, p, q)) exact = false;
                            continue;
                        }
                        goal = deep;
                    } else {
                        // Touching but not closing (resting or sliding): act
                        // when rotation or the motion closes it further. A
                        // pair at its set depth after an impulse still gets a
                        // little room, so that a later closing (a spinning
                        // body's other end) is caught rather than missed.
                        goal = TouchingGoal(now.distance, touchTolerance);
                        if (impulsedPair) goal = std::max(goal, deep);
                        goal = std::min(goal, now.distance - 2 * tolerance);
                    }
                }
                const Detail::CcdToi toi =
                    Detail::TimeOfImpact(proxies[p], ma, proxies[q], mb, remaining, goal, tolerance);
                if (toi.state == Detail::CcdToi::State::Separated) continue;
                const float fraction = static_cast<float>(std::min(toi.time / remaining, 1.0));
                const Detail::CcdPose pa = Detail::PoseAt(ma, toi.time), pb = Detail::PoseAt(mb, toi.time);
                const bool closing = Detail::ClosingSpeed(toi.separation, ma, pa, mb, pb) < -1e-6;
                Kind k = closing ? Kind::Impact : Kind::Advance;
                // At or past the set depth the pair is frozen, except for the
                // first impulse of a pair that has just sunk there: a pair may
                // not creep deeper by small steps, whether it closes there or
                // not.
                if (toi.separation.distance <= deep + tolerance
                    && !(closing && !impulsedPair && now.distance > deep + tolerance)) k = Kind::Freeze;
                if (offer(fraction, k, p, q)) { exact = false; separation = toi.separation; }
            }
        }
        const std::size_t hitA = owner[hitP], hitB = owner[hitQ];
        const float advance = remaining*(found ? earliest : 1.0f);
        for (std::size_t i=0; i<count; ++i) {
            bodies[i]->position = bodies[i]->position + motion[i]*advance;
            if (turning[i]) {
                angle[i] += spin[i] * advance;
                bodies[i]->orientation = static_cast<float>(angle[i]);
            }
            if (rolling[i]) rollAngle[i] += rollSpin[i] * advance;
        }
        remaining -= advance;
        if (!found) { complete = true; return impacts; }
        if (kind == Kind::Freeze) {
            // Frozen bodies stay put for the rest of the step. Each freeze
            // stops at least one moving body, so freezes are bounded by the
            // body count and do not use the impact budget.
            for (const std::size_t k : {hitA, hitB}) {
                if (bodies[k]->IsStatic()) continue;
                frozen[k] = 1;
                moved[k] = 1;
                motion[k] = {};
                if (turning[k]) { spin[k] = 0; changed[k] = 1; }
            }
            if (remaining <= 0) { complete = true; return impacts; }
            continue;
        }
        ++used;
        if (kind == Kind::Advance) {
            if (remaining <= 0) { complete = true; return impacts; }
            continue;
        }
        RigidBody* const bodyA = bodies[hitA].get();
        RigidBody* const bodyB = bodies[hitB].get();
        CollisionManifold manifold;
        if (exact) {
            manifold.A = bodyA; manifold.B = bodyB;
            manifold.hasCollision = true;
            manifold.normal = exactHit.normal;
            manifold.contactPoint = exactHit.point;
            manifold.contactCount = 1;
            manifold.contacts[0] = {exactHit.point, 0, 0x60000001u};
        } else {
            // The narrow phase at the impact pose gives a face contact both
            // of its points; a lone corner falls back to the witness points.
            manifold = Detail::CheckParts(bodyA, hitP - firstPart[hitA], bodyB, hitQ - firstPart[hitB], 2 * touchTolerance);
            const Vector2 normal{static_cast<float>(separation.normalX), static_cast<float>(separation.normalY)};
            if (!manifold.hasCollision || manifold.contactCount == 0 || manifold.normal.dot(normal) <= 0) {
                const Vector2 point{static_cast<float>(0.5 * (separation.ax + separation.bx)),
                                    static_cast<float>(0.5 * (separation.ay + separation.by))};
                manifold = CollisionManifold{};
                manifold.A = bodyA; manifold.B = bodyB;
                manifold.hasCollision = true;
                manifold.normal = normal;
                manifold.contactPoint = point;
                manifold.contactCount = 1;
                manifold.contacts[0] = {point, 0, 0x60000001u};
                manifold.partA = static_cast<std::uint16_t>(hitP - firstPart[hitA]);
                manifold.partB = static_cast<std::uint16_t>(hitQ - firstPart[hitB]);
            }
        }
        if (bodyA->IsStatic() != bodyB->IsStatic()) {
            const std::size_t mover = bodyA->IsStatic() ? hitB : hitA;
            auto& around = scratch->ccdSurroundings;
            around.assign(1, manifold);
            for (const auto& pair : candidates) {
                if ((owner[pair.first] != mover && owner[pair.second] != mover) || pair == std::make_pair(hitP, hitQ)) continue;
                const std::size_t mine = owner[pair.first] == mover ? pair.first : pair.second;
                const std::size_t theirs = owner[pair.first] == mover ? pair.second : pair.first, other = owner[theirs];
                if (bodies[other]->IsStatic())
                    around.push_back(Detail::CheckParts(bodies[mover].get(), mine - firstPart[mover],
                                                        bodies[other].get(), theirs - firstPart[other], 2 * touchTolerance));
            }
            if (around.size() > 1 && seamContacts(around)[0]) {
                // Each pair is set aside once per step, so this is bounded.
                if (!isSeamed(hitP, hitQ)) {
                    seamed.emplace_back(hitP, hitQ);
                    --used;
                }
                if (remaining <= 0) { complete = true; return impacts; }
                continue;
            }
        }
        ContactSettings settings;
        CollisionManifold ordered = manifold;
        CanonicalizeManifold(ordered);
        if (!resolveContact(ordered, settings)) {
            ignored.emplace_back(hitP, hitQ);
            --used;
            if (remaining <= 0) { complete = true; return impacts; }
            continue;
        }
        bodyA->Wake(); bodyB->Wake();
        const float spinBefore[2] = {bodyA->angularVelocity, bodyB->angularVelocity};
        ContactImpulseCache cache;
        auto constraint = CollisionResolver::PrepareConstraint(manifold, cache, simulationConfig, true, &settings);
        const BodyMotion beforeA(*bodyA), beforeB(*bodyB);
        const PointSpeeds approach = MeasureSpeeds(constraint);
        for (int i=0; i<simulationConfig.solverIterations; ++i)
            CollisionResolver::SolveVelocity(constraint);
        if (constraint.points[0].velocityBias > 0 || constraint.points[1].velocityBias > 0) {
            const double full = ContactWork(constraint, approach, MeasureSpeeds(constraint));
            double absorbed = 0;
            for (std::uint8_t i = 0; i < constraint.pointCount; ++i)
                absorbed += std::abs(constraint.points[i].impulse.normal * approach.normal[i]);
            if (full > BounceTolerance * absorbed) {
                // The bounce would add energy. Blend it with the impact
                // without restitution, which never does, to break even.
                const BodyMotion bounceA(*bodyA), bounceB(*bodyB);
                const PointSpeeds bounceSpeeds = MeasureSpeeds(constraint);
                const auto bounce = constraint.points;
                for (auto& [body, motionBefore] : {std::pair<RigidBody*, const BodyMotion*>{bodyA, &beforeA}, {bodyB, &beforeB}}) {
                    body->velocity = motionBefore->velocity;
                    body->angularVelocity = motionBefore->angularVelocity;
                }
                ContactImpulseCache plainCache;
                auto plain = CollisionResolver::PrepareConstraint(manifold, plainCache, simulationConfig, true, &settings);
                for (auto& p : plain.points) p.velocityBias = 0;
                for (int i=0; i<simulationConfig.solverIterations; ++i)
                    CollisionResolver::SolveVelocity(plain);
                const PointSpeeds plainSpeeds = MeasureSpeeds(plain);
                const double least = ContactWork(plain, approach, plainSpeeds);
                PointSpeeds halfSpeeds;
                for (std::uint8_t i = 0; i < plain.pointCount; ++i) {
                    halfSpeeds.normal[i] = 0.5 * (plainSpeeds.normal[i] + bounceSpeeds.normal[i]);
                    halfSpeeds.tangent[i] = 0.5 * (plainSpeeds.tangent[i] + bounceSpeeds.tangent[i]);
                    plain.points[i].impulse.normal = 0.5 * (plain.points[i].impulse.normal + bounce[i].impulse.normal);
                    plain.points[i].impulse.tangent = 0.5 * (plain.points[i].impulse.tangent + bounce[i].impulse.tangent);
                }
                const double half = ContactWork(plain, approach, halfSpeeds);
                const double part = BounceFraction(std::max(-least, 0.0), half - least, full - least);
                for (auto& [body, to] : {std::pair<RigidBody*, const BodyMotion*>{bodyA, &bounceA}, {bodyB, &bounceB}}) {
                    if (body->IsStatic()) continue;
                    body->velocity = body->velocity + (to->velocity - body->velocity) * static_cast<float>(part);
                    body->angularVelocity = static_cast<float>(
                        body->angularVelocity + part * (double(to->angularVelocity) - body->angularVelocity));
                }
            }
        }
        impacts.push_back(manifold);
        StepScratch::Impact report;
        for (std::uint8_t i = 0; i < constraint.pointCount; ++i) {
            report.approachSpeed = std::max(report.approachSpeed, -approach.normal[i]);
            report.impulse += constraint.points[i].impulse.normal;
        }
        scratch->impactReports.push_back(report);
        if (std::find(impulsed.begin(), impulsed.end(), std::make_pair(hitP, hitQ)) == impulsed.end())
            impulsed.emplace_back(hitP, hitQ);
        else if (std::find(pressed.begin(), pressed.end(), std::make_pair(hitP, hitQ)) == pressed.end())
            pressed.emplace_back(hitP, hitQ);
        ++statistics.ccdImpactCount;
        for (const std::size_t k : {hitA, hitB}) {
            RigidBody& body = *bodies[k];
            moved[k] = 1;
            // A frozen body's new velocity waits for the next step.
            if (body.IsKinematic()) continue;
            motion[k] = body.IsStatic() || frozen[k] ? Vector2{} : body.velocity;
            if (body.IsStatic() || frozen[k]) continue;
            if (body.shape->type == ShapeType::CIRCLE) {
                // Only a changed spin changes the orientation, so that a
                // circle whose spin the impact leaves alone ends exactly at
                // its integrated orientation.
                if (body.angularVelocity == spinBefore[k == hitA ? 0 : 1]) continue;
                if (!rolling[k]) {
                    rolling[k] = 1;
                    rollAngle[k] = body.orientation;
                }
                rollSpin[k] = body.angularVelocity;
                rollChanged[k] = 1;
                continue;
            }
            if (!turning[k]) {
                if (body.angularVelocity == 0) continue;
                turning[k] = 1;
                angle[k] = endAngle[k] = body.orientation;
            }
            spin[k] = body.angularVelocity;
            changed[k] = 1;
        }
        if (remaining <= 0) { complete = true; return impacts; }
        rescan(hitA);
        rescan(hitB);
    }
    // Stay at the last safe time when the work budget is exhausted.
    statistics.ccdIterationLimitReached = true;
    return impacts;
}

void World::sweepCcdCorrections(float deltaTime) {
    // Joint and contact position correction (and the legacy friction
    // displacement) move bodies after advanceCcd has swept the step. A rigid
    // joint pulling toward a body beyond a wall would otherwise carry a CCD
    // body through it without any velocity. Each moved body sweeps its
    // correction (translation and, except for a circle, rotation) against
    // the static bodies of its CCD pairs and stops at the first one it would
    // enter, as advanceCcd does; corrections that only separate or slide
    // along a surface pass unchanged. A CCD body also sweeps against the
    // moving (non-static) bodies it collides with, each held at the pose it
    // ends this pass in: its corrected pose, or its cut pose if it was swept
    // already (bodies go in index order, so the later of two CCD bodies sees
    // the earlier one's end pose). That is the conservative choice: the
    // target is taken to be at its end pose for the whole correction, so the
    // CCD body can neither end overlapping it nor cross it, while sweeping
    // against the target's own path would need both bodies cut together,
    // which also drops the target's corrections (its joints, its contacts)
    // for a body that did not ask for CCD. Only a CCD body's own correction
    // is cut.
    if (!scratch || deltaTime <= 0) return;
    const auto& from = scratch->ccdPositions;
    const auto& fromAngles = scratch->ccdAngles;
    const auto& proxies = scratch->ccdProxies;
    const auto& sweepable = scratch->ccdSweepable;
    const auto& firstPart = scratch->ccdFirstPart;
    if (from.size() != bodies.size() || fromAngles.size() != bodies.size() || firstPart.size() != bodies.size() + 1
        || proxies.size() != firstPart.back() || sweepable.size() != firstPart.back()) return;
    const auto reachOf = [&](std::size_t i) {
        double reach = 0;
        for (std::size_t p = firstPart[i]; p < firstPart[i + 1]; ++p)
            if (sweepable[p]) reach = std::max(reach, proxies[p].reach + proxies[p].radius);
        return reach;
    };
    const float touchTolerance = std::max(0.25f * simulationConfig.penetrationSlop, 1e-6f);
    const double target = 0.5 * touchTolerance, tolerance = 0.25 * touchTolerance;
    // A pair is swept only if one side has CCD; without a CCD static body,
    // only CCD bodies need the scan over the statics.
    bool staticCcd = false;
    for (const auto& body : bodies) staticCcd = staticCcd || (body->IsStatic() && body->IsCcdEnabled());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const auto& body = bodies[i];
        if (body->IsStatic() || (!staticCcd && !body->IsCcdEnabled())) continue;
        const Vector2 correction = body->position - from[i];
        // A circle's orientation does not move its outline.
        const double turn = body->shape->type == ShapeType::CIRCLE
            ? 0.0 : std::remainder(double(body->orientation) - fromAngles[i], kTwoPi);
        if (correction.x == 0 && correction.y == 0 && turn == 0) continue;
        const Vector2 motion = correction/deltaTime;
        bool hit = false;
        float earliest = 1;
        const Vector2 corrected = body->position;
        const float correctedAngle = body->orientation;
        body->position = from[i];
        if (turn != 0) body->orientation = fromAngles[i];
        for (std::size_t j = 0; j < bodies.size(); ++j) {
            const auto& other = bodies[j];
            if (j == i || (!other->IsStatic() && !body->IsCcdEnabled())
                || (!body->IsCcdEnabled() && !other->IsCcdEnabled())) continue;
            if (!other->IsStatic()) {
                // Skip a body the correction cannot reach: its bounding
                // circle against this body's, over the path of the origin,
                // plus the margin of the touching band.
                const double r = reachOf(i) + reachOf(j);
                const double lowX = std::min<double>(from[i].x, corrected.x), highX = std::max<double>(from[i].x, corrected.x);
                const double lowY = std::min<double>(from[i].y, corrected.y), highY = std::max<double>(from[i].y, corrected.y);
                const double scale = std::max({std::abs(lowX), std::abs(lowY), std::abs(highX), std::abs(highY),
                                               std::abs(double(other->position.x)), std::abs(double(other->position.y))});
                const double margin = r + 2.0 * touchTolerance + 1e-5 * (1.0 + scale);
                if (other->position.x < lowX - margin || other->position.x > highX + margin
                    || other->position.y < lowY - margin || other->position.y > highY + margin) continue;
            }
            if (!pairCollides({body, other})) continue;
            if (HasCircle(*body, *other) && turn == 0 && sweepable[firstPart[i]] && sweepable[firstPart[j]]) {
                const SweepHit sweep = SweepPair(*body, correction, *other, {});
                // Same approach test as advanceCcd, with the target at rest.
                if (sweep.hit && (motion*-1.0f).dot(sweep.normal) < -1e-6f && sweep.fraction < earliest) {
                    hit = true;
                    earliest = sweep.fraction;
                }
                continue;
            }
            // Other shapes and turning bodies: the correction over a unit
            // interval. A touching pair that closes stops at once; one that
            // does not may sink by the touching tolerance before it stops
            // (a rotation can close it later).
            const Detail::CcdMotion ma{{body->position.x, body->position.y, body->orientation},
                                       correction.x, correction.y, turn};
            const Detail::CcdMotion mb{{other->position.x, other->position.y, other->orientation}, 0, 0, 0};
            for (std::size_t p = firstPart[i]; p < firstPart[i + 1]; ++p)
            for (std::size_t q = firstPart[j]; q < firstPart[j + 1]; ++q) {
            if (!sweepable[p] || !sweepable[q]) continue;
            const Detail::CcdSeparation now = Detail::ComputeSeparation(proxies[p], ma.pose, proxies[q], mb.pose);
            double goal = target;
            if (now.distance <= touchTolerance) {
                if (Detail::ClosingSpeed(now, ma, ma.pose, mb, mb.pose) < -1e-6) {
                    hit = true;
                    earliest = 0;
                    continue;
                }
                goal = TouchingGoal(now.distance, touchTolerance);
            }
            const auto toi = Detail::TimeOfImpact(proxies[p], ma, proxies[q], mb, 1.0, goal, tolerance);
            if (toi.state == Detail::CcdToi::State::Separated) continue;
            const float fraction = static_cast<float>(toi.time);
            if (fraction < earliest) {
                hit = true;
                earliest = fraction;
            }
            }
        }
        body->position = hit ? from[i] + correction*earliest : corrected;
        body->orientation = !hit || turn == 0 ? correctedAngle
            : std::remainder(static_cast<float>(fromAngles[i] + turn * earliest), 6.283185307179586f);
    }
}

void World::sweepLegacyCorrections(const Island& island, const std::vector<Vector2>& fromPositions,
    const std::vector<float>& fromAngles, const std::vector<std::size_t>& statics) {
    // The legacy order detects contacts once, after integrating positions,
    // and corrects positions on those contacts alone, each by up to
    // maxPositionCorrection per iteration. A light body squeezed by heavier
    // ones is moved by all of their contacts and could be pushed into, and
    // through, a static body that it was not touching when contacts were
    // detected, since that body is not in the solve. Each moved body sweeps
    // its correction against the static bodies it has no contact with and
    // stops where it would first enter one, as sweepCcdCorrections does for
    // CCD bodies; corrections that separate or slide pass unchanged. A static
    // body it already touches has a contact row in the solve and is left to it.
    if (statics.empty()) return;
    const float touchTolerance = std::max(0.25f * simulationConfig.penetrationSlop, 1e-6f);
    const double target = 0.5 * touchTolerance, tolerance = 0.25 * touchTolerance;
    std::vector<std::pair<const RigidBody*, std::size_t>> touching; // static parts
    std::vector<std::size_t> nearParts;
    for (std::size_t n = 0; n < island.bodies.size(); ++n) {
        RigidBody& body = *island.bodies[n];
        const Vector2 correction = body.position - fromPositions[n];
        const double turn = body.shape->type == ShapeType::CIRCLE
            ? 0.0 : std::remainder(double(body.orientation) - fromAngles[n], kTwoPi);
        if (correction.x == 0 && correction.y == 0 && turn == 0) continue;
        std::vector<Detail::CcdProxy> parts;
        double furthest = 0;
        for (std::size_t p = 0; p < body.GetPartCount(); ++p) {
            Detail::CcdProxy proxy;
            if (!Detail::MakePartProxy(*body.shape, p, proxy)) continue;
            furthest = std::max(furthest, proxy.reach + proxy.radius);
            parts.push_back(proxy);
        }
        if (parts.empty()) continue;
        touching.clear();
        for (const ContactConstraint* c : island.contacts) {
            if (c->bodyA == &body && c->bodyB->IsStatic()) touching.emplace_back(c->bodyB, c->partB);
            if (c->bodyB == &body && c->bodyA->IsStatic()) touching.emplace_back(c->bodyA, c->partA);
        }
        // The body's bounding circle over the path of its origin.
        const double reach = furthest + 2.0 * touchTolerance;
        const double lowX = std::min<double>(fromPositions[n].x, body.position.x) - reach;
        const double highX = std::max<double>(fromPositions[n].x, body.position.x) + reach;
        const double lowY = std::min<double>(fromPositions[n].y, body.position.y) - reach;
        const double highY = std::max<double>(fromPositions[n].y, body.position.y) + reach;
        const Detail::CcdMotion motion{{fromPositions[n].x, fromPositions[n].y, double(fromAngles[n])},
                                       correction.x, correction.y, turn};
        bool hit = false;
        double earliest = 1;
        for (const std::size_t j : statics) {
            const RigidBody* other = bodies[j].get();
            const AABB whole = other->GetAABB();
            if (whole.max.x < lowX || whole.min.x > highX || whole.max.y < lowY || whole.min.y > highY) continue;
            Detail::PartsNear(*other, {{float(lowX), float(lowY)}, {float(highX), float(highY)}}, nearParts);
            for (const std::size_t part : nearParts)
            for (const Detail::CcdProxy& proxy : parts) {
            if (std::find(touching.begin(), touching.end(), std::make_pair(other, part)) != touching.end()) continue;
            if (!pairCollides({bodies[j], bodies[bodyIndex(&body)]})) continue;
            Detail::CcdProxy wall;
            if (!Detail::MakePartProxy(*other->shape, part, wall)) continue;
            const Detail::CcdMotion still{{other->position.x, other->position.y, double(other->orientation)}, 0, 0, 0};
            const Detail::CcdSeparation now = Detail::ComputeSeparation(proxy, motion.pose, wall, still.pose);
            double goal = target;
            if (now.distance <= touchTolerance) {
                // Within the touching band but not detected as a contact.
                if (Detail::ClosingSpeed(now, motion, motion.pose, still, still.pose) < -1e-6) {
                    hit = true;
                    earliest = 0;
                    continue;
                }
                goal = TouchingGoal(now.distance, touchTolerance);
            }
            const auto toi = Detail::TimeOfImpact(proxy, motion, wall, still, 1.0, goal, tolerance);
            if (toi.state == Detail::CcdToi::State::Separated) continue;
            if (toi.time < earliest) {
                hit = true;
                earliest = toi.time;
            }
            }
        }
        if (!hit) continue;
        body.position = fromPositions[n] + correction * static_cast<float>(earliest);
        if (turn != 0)
            body.orientation = std::remainder(static_cast<float>(fromAngles[n] + turn * earliest), 6.283185307179586f);
    }
}

void World::stopAtStatics(const std::vector<Vector2>& fromPositions, const std::vector<float>& fromAngles,
    const std::vector<Vector2>& freePositions) {
    // Speculative contacts keep a body out of a static one as long as the
    // solve converges. A very light body squeezed between a wall and a heavy
    // or fast one, or jointed to a heavy one, can be left with a velocity or a
    // position correction of several times its size, straight through the
    // wall. A body whose middle crossed the surface of a static body goes back
    // to where it first touched it. Only bodies knocked off their free path
    // are looked at, so other scenes are unchanged.
    struct StaticPart { const RigidBody* body; std::size_t part; AABB box; };
    std::vector<StaticPart> statics;
    bool collected = false;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        RigidBody& body = *bodies[i];
        if (body.IsStatic() || body.IsSensor() || body.IsCcdEnabled()) continue;
        const Vector2 from = fromPositions[i], motion = body.position - from;
        const double moved = motion.magnitudeSquared();
        const double knocked = (body.position - freePositions[i]).magnitudeSquared();
        if (moved == 0 || knocked == 0) continue;
        double earliest = 1;
        bool crossed = false;
        const double turn = body.shape->type == ShapeType::CIRCLE
            ? 0.0 : std::remainder(double(body.orientation) - fromAngles[i], kTwoPi);
        for (std::size_t part = 0; part < body.GetPartCount(); ++part) {
        Detail::CcdProxy proxy;
        if (!Detail::MakePartProxy(*body.shape, part, proxy)) continue;
        if (moved <= proxy.thickness * proxy.thickness
            || knocked <= 0.25 * proxy.thickness * proxy.thickness) continue;
        if (!collected) {
            for (const auto& other : bodies)
                if (other->IsStatic() && !other->IsSensor() && !other->MovesKinematically())
                    for (std::size_t p = 0; p < other->GetPartCount(); ++p)
                        statics.push_back({other.get(), p, other->IsCompound() ? Detail::PartBounds(*other)[p] : other->GetAABB()});
            collected = true;
        }
        // The middle of the outline, as a point. A polygon's outline need not
        // be centred on the body's origin.
        Detail::CcdProxy centre;
        centre.count = 1;
        for (std::size_t v = 0; v < proxy.count; ++v)
            centre.own[0] = centre.own[0] + proxy.vertex(v) * (1.0f / static_cast<float>(proxy.count));
        centre.reach = centre.own[0].magnitude();
        const double lowX = std::min(from.x, body.position.x) - centre.reach;
        const double highX = std::max(from.x, body.position.x) + centre.reach;
        const double lowY = std::min(from.y, body.position.y) - centre.reach;
        const double highY = std::max(from.y, body.position.y) + centre.reach;
        const Detail::CcdMotion whole{{from.x, from.y, double(fromAngles[i])}, motion.x, motion.y, turn};
        const float touchTolerance = std::max(0.25f * simulationConfig.penetrationSlop, 1e-6f);
        for (const auto& [other, otherPart, box] : statics) {
            if (box.max.x < lowX || box.min.x > highX || box.max.y < lowY || box.min.y > highY) continue;
            if (!pairCollides({bodies[i], bodies[bodyIndex(other)]})) continue;
            Detail::CcdProxy wall;
            if (!Detail::MakePartProxy(*other->shape, otherPart, wall)) continue;
            const Detail::CcdMotion still{{other->position.x, other->position.y, double(other->orientation)}, 0, 0, 0};
            // A middle that starts inside is being pushed out, not carried in.
            if (Detail::ComputeSeparation(centre, whole.pose, wall, still.pose).distance <= 0) continue;
            if (Detail::TimeOfImpact(centre, whole, wall, still, 1.0, 0.0, 0.25 * touchTolerance).state
                == Detail::CcdToi::State::Separated) continue;
            const Detail::CcdSeparation now = Detail::ComputeSeparation(proxy, whole.pose, wall, still.pose);
            double time = 0;
            if (now.distance > touchTolerance)
                time = Detail::TimeOfImpact(proxy, whole, wall, still, 1.0, 0.5 * touchTolerance,
                                            0.25 * touchTolerance).time;
            crossed = true;
            earliest = std::min(earliest, time);
        }
        }
        if (!crossed) continue;
        body.position = from + motion * static_cast<float>(earliest);
        if (turn != 0)
            body.orientation = std::remainder(static_cast<float>(fromAngles[i] + turn * earliest), 6.283185307179586f);
    }
}

void World::endContacts(std::uint64_t bodyId) {
    const std::size_t firstEnd = pendingEvents.size();
    for (auto it = contactEvents.begin(); it != contactEvents.end();) {
        if (it->first.contains(bodyId)) {
            // A sensor overlap holds nothing up, so ending it wakes nobody.
            if (!it->second.event.sensor) { it->second.bodyA->Wake(); it->second.bodyB->Wake(); }
            it->second.phase = EventPhase::End;
            it->second.event.approachSpeed = it->second.event.impulse = 0;
            pendingEvents.push_back(it->second);
            it = contactEvents.erase(it);
        } else {
            ++it;
        }
    }
    SortByPair(pendingEvents, firstEnd);
}

void World::dispatchEvents() {
    if (dispatchingEvents) return;
    dispatchingEvents = true;
    try {
        for (std::size_t i = 0; i < pendingEvents.size(); ++i) {
            // Copy before calling user code: callbacks may append end events.
            const PendingEvent event = pendingEvents[i];
            const auto listeners = collisionListeners;
            for (ICollisionListener* listener : listeners) {
                if (std::find(collisionListeners.begin(), collisionListeners.end(),
                        listener) == collisionListeners.end()) continue;
                switch (event.phase) {
                case EventPhase::Begin: listener->onCollisionBegin(event.event); break;
                case EventPhase::Persist: listener->onCollisionPersist(event.event); break;
                case EventPhase::End: listener->onCollisionEnd(event.event); break;
                }
                if (event.phase != EventPhase::End &&
                    std::find(collisionListeners.begin(), collisionListeners.end(),
                        listener) != collisionListeners.end()) {
                    listener->onCollision(event.manifold);
                }
            }
        }
        for (std::size_t i = 0; i < pendingBreaks.size(); ++i) {
            const JointBreakEvent event = pendingBreaks[i];
            const auto listeners = collisionListeners;
            for (ICollisionListener* listener : listeners)
                if (std::find(collisionListeners.begin(), collisionListeners.end(), listener) != collisionListeners.end())
                    listener->onJointBreak(event);
        }
        pendingBreaks.clear();
    } catch (...) {
        pendingBreaks.clear();
        pendingEvents.clear();
        dispatchingEvents = false;
        throw;
    }
    pendingEvents.clear();
    dispatchingEvents = false;
}

void World::addJoint(JointPtr joint) {
    requireMutationAllowed();
    if (!joint) throw std::invalid_argument("Joint cannot be null.");
    for (const auto& body : {joint->getBodyA(), joint->getBodyB()}) {
        if (std::find(bodies.begin(), bodies.end(), body) == bodies.end())
            throw std::invalid_argument("Joint bodies must belong to this world.");
    }
    if (std::find(joints.begin(), joints.end(), joint) == joints.end()) {
        joint->getBodyA()->Wake(); joint->getBodyB()->Wake();
        joints.push_back(std::move(joint));
    }
}

void World::removeJoint(const JointPtr& joint) {
    requireMutationAllowed();
    if (std::find(joints.begin(), joints.end(), joint) != joints.end()) {
        joint->getBodyA()->Wake(); joint->getBodyB()->Wake();
        joints.erase(std::remove(joints.begin(), joints.end(), joint), joints.end());
    }
}

void World::buildIslands(std::vector<Island>& result, std::vector<ContactConstraint>& constraints,
    bool previousContacts, const std::vector<char>* connects) {
    const auto included = [&](const ContactConstraint& c) {
        return !connects || (*connects)[static_cast<std::size_t>(&c - constraints.data())];
    };
    // Dynamic-body index of each body (by its index in `bodies`).
    constexpr std::size_t none = std::numeric_limits<std::size_t>::max();
    auto& dynamicIndex = Filled(scratch->dynamicIndex, bodies.size(), none);
    auto& dynamicBodies = scratch->dynamicBodies;
    dynamicBodies.clear();
    for (std::size_t i = 0; i < bodies.size(); ++i) if (!bodies[i]->IsStatic()) {
        dynamicIndex[i] = dynamicBodies.size(); dynamicBodies.push_back(bodies[i].get());
    }
    const auto indexOf = [&](const RigidBody* body) {
        const std::size_t i = findBodyIndex(body);
        return i < bodies.size() ? dynamicIndex[i] : none;
    };
    auto& parents = Sized(scratch->parents, dynamicBodies.size());
    std::iota(parents.begin(), parents.end(), 0);
    auto root = [&](std::size_t i) {
        while (parents[i] != i) { parents[i] = parents[parents[i]]; i = parents[i]; }
        return i;
    };
    auto connect = [&](RigidBody* a, RigidBody* b) {
        const std::size_t ia = indexOf(a), ib = indexOf(b);
        if (ia != none && ib != none) parents[root(ib)] = root(ia);
    };
    for (auto& c : constraints) if (included(c)) connect(c.bodyA, c.bodyB);
    for (const auto& joint : joints) connect(joint->getBodyA().get(), joint->getBodyB().get());
    // Sensor overlaps never link islands.
    if (previousContacts) for (const auto& entry : contactEvents)
        if (!entry.second.event.sensor) connect(entry.second.bodyA.get(), entry.second.bodyB.get());
    auto& islandIndex = Filled(scratch->islandIndex, dynamicBodies.size(), none); // by root
    std::size_t count = 0;
    for (std::size_t i=0; i<dynamicBodies.size(); ++i) {
        auto& slot = islandIndex[root(i)];
        if (slot == none) {
            slot = count++;
            if (result.size() < count) result.emplace_back();
            result[slot].bodies.clear();
            result[slot].contacts.clear();
            result[slot].joints.clear();
        }
        result[slot].bodies.push_back(dynamicBodies[i]);
    }
    result.resize(count);
    auto islandFor = [&](RigidBody* a, RigidBody* b) -> Island& {
        const auto index = indexOf(a->IsStatic() ? b : a);
        if (index == none) throw std::out_of_range("Constraint has no dynamic body in this world.");
        return result[islandIndex[root(index)]];
    };
    for (auto& c : constraints) if (included(c) && (!c.bodyA->IsStatic() || !c.bodyB->IsStatic()))
        islandFor(c.bodyA, c.bodyB).contacts.push_back(&c);
    for (const auto& joint : joints)
        // Two bodies can both have been made static (RigidBody::SetStatic).
        if (!joint->getBodyA()->IsStatic() || !joint->getBodyB()->IsStatic()) islandFor(joint->getBodyA().get(), joint->getBodyB().get()).joints.push_back(joint.get());
}

void World::wakeIsland(Island& island) {
    const bool wake = !simulationConfig.enableSleeping || std::any_of(island.bodies.begin(),
        island.bodies.end(), [](const RigidBody* body) { return body->IsAwake(); });
    if (wake) for (auto* body : island.bodies) if (!body->IsAwake()) body->Wake();
}

const std::vector<RigidBodyPtr>& World::getBodies() const {
    return bodies;
}

const std::vector<CollisionPair>& World::getPotentialCollisions() const {
    return potentialCollisions;
}

const std::vector<ForceRegistration>& World::getForceRegistry() const {
    return forceRegistry;
}

const std::vector<std::unique_ptr<IForceGenerator>>& World::getUniversalForceRegistry() const {
    return universalForceRegistry;
}

const std::vector<ParticleSystemPtr>& World::getParticleSystems() const {
    return particleSystems;
}

std::size_t World::getPersistentContactCount() const {
    return touchingCount;
}

const SimulationConfig& World::getSimulationConfig() const {
    return simulationConfig;
}

const SimulationStatistics& World::getLastStepStatistics() const {
    return lastStepStatistics;
}

}
