#ifndef WORLD_H
#define WORLD_H

#include <vector>
#include <memory>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include "rigidbody.h"
#include "force_generator.h"
#include "particles/particle_system.h"
#include "collisions/broad_phase/aabb.h"
#include "collisions/collision_manifold.h"
#include "collisions/collision_dispatcher.h"
#include "collisions/collision_resolver.h"
#include "collisions/contact_settings.h"
#include "collisions/collision_listener.h"
#include "collisions/broad_phase/ibroad_phase.h"
#include "types.h"
#include "simulation_config.h"
#include "simulation_statistics.h"
#include "joints.h"

namespace PhysicsEngine {
namespace Detail { struct IntegrationStrategy; struct ExperimentalWorldStep; }

struct ForceRegistration {
    RigidBodyPtr body;
    std::unique_ptr<IForceGenerator> generator;
};

// What World::saveState returns: everything a step reads and changes. Cheap to
// copy; valid for the world that made it for as long as either lives.
class WorldState {
public:
    WorldState() = default;
    bool empty() const { return !data; }
private:
    friend class World;
    struct Data;
    std::shared_ptr<const Data> data;
};

class World {
public:
    // Whether two bodies may touch at all, asked after the category, mask and
    // group rules. It may be asked several times a step and must give the
    // same answer each time within one.
    using ContactFilter = std::function<bool(const RigidBody&, const RigidBody&)>;
    // Called once per step for each contact before it is solved, touching or
    // about to touch, with its geometry (normal from A to B) and settings it
    // may change. Neither callback may add or remove bodies or joints.
    using PreSolve = std::function<void(const CollisionManifold&, ContactSettings&)>;

    World();
    explicit World(const SimulationConfig& config);
    ~World();

    void addBody(RigidBodyPtr body);
    void removeBody(RigidBodyPtr body);
    void clearBodies();
    void addJoint(JointPtr joint);
    void removeJoint(const JointPtr& joint);
    const std::vector<JointPtr>& getJoints() const { return joints; }

    void addForce(RigidBodyPtr body, std::unique_ptr<IForceGenerator> generator);
    void addUniversalForce(std::unique_ptr<IForceGenerator> generator);

    void addParticleSystem(ParticleSystemPtr system);
    void removeParticleSystem(const ParticleSystemPtr& system);
    void clearParticleSystems();

    void addCollisionListener(ICollisionListener* listener);
    void removeCollisionListener(ICollisionListener* listener);

    // An empty function (the default) removes the callback.
    void setContactFilter(ContactFilter filter);
    void setPreSolve(PreSolve callback);
    // What touches now, as after the last step: solid contacts and sensor
    // overlaps, in order of body ids. The second lists one body's.
    std::vector<CollisionEvent> getContacts() const;
    std::vector<CollisionEvent> getContacts(const RigidBody& body) const;

    // Saves the bodies and joints in the world, their motion and the solver's
    // memory of their contacts, so that restoreState followed by the same
    // steps repeats them exactly: rollback, rewind, quick saves. Settings
    // (masses, filters, motors, ...), forces and particle systems are not
    // part of it and stay as they are. Restoring raises no events. Throws
    // std::invalid_argument for an empty state or one of another world.
    WorldState saveState() const;
    void restoreState(const WorldState& state);

    void setBroadPhase(std::unique_ptr<IBroadPhase> bp);
    void setSimulationConfig(const SimulationConfig& config);

    void step();
    void step(float deltaTime);
    
    const std::vector<RigidBodyPtr>& getBodies() const;
    const std::vector<ForceRegistration>& getForceRegistry() const;
    const std::vector<std::unique_ptr<IForceGenerator>>& getUniversalForceRegistry() const;
    const std::vector<CollisionPair>& getPotentialCollisions() const;
    const std::vector<ParticleSystemPtr>& getParticleSystems() const;
    std::size_t getPersistentContactCount() const;
    const SimulationConfig& getSimulationConfig() const;
    const SimulationStatistics& getLastStepStatistics() const;

private:
    friend struct Detail::ExperimentalWorldStep;
    friend class WorldState;
    bool stepInternal(float deltaTime, Detail::IntegrationStrategy* strategy);
    void requireMutationAllowed() const;
    struct ContactKey {
        std::uint64_t first;
        std::uint64_t second;
        // The touching parts of compound bodies: first's in the high half.
        std::uint32_t parts = 0;

        static ContactKey From(const CollisionManifold& manifold);
        static ContactKey From(const RigidBody* bodyA, const RigidBody* bodyB);
        bool contains(std::uint64_t bodyId) const;
        bool operator==(const ContactKey& other) const;
    };

    struct ContactKeyHash {
        std::size_t operator()(const ContactKey& key) const;
    };

    struct Island {
        std::vector<RigidBody*> bodies;
        std::vector<ContactConstraint*> contacts;
        std::vector<IJoint*> joints; // the world owns them
    };
    // connects, when given, selects the constraints that link and join islands.
    // They replace those in islands, whose buffers are reused.
    void buildIslands(std::vector<Island>& islands, std::vector<ContactConstraint>& constraints,
        bool previousContacts = false, const std::vector<char>* connects = nullptr);
    using ContactKeySet = std::unordered_set<ContactKey, ContactKeyHash>;
    // Speculative-contact step after loads are applied. Publishes the
    // touching (event) contacts, stamps the cache entries to keep and fills
    // the swept CCD impacts.
    void stepSpeculative(float deltaTime, SimulationStatistics& statistics,
        std::vector<CollisionManifold>& impacts);
    // Whether a contact is solved this step, and how: one-way platforms, then
    // the pre-solve callback, whose answers are kept for the step.
    bool resolveContact(const CollisionManifold& manifold, ContactSettings& settings);
    // Fills passingPairs: bodies on the far side of a one-way platform.
    void findPassingPairs();
    // Sensor pairs of two static bodies, one of them kinematic, which the
    // broad phase leaves out.
    void addKinematicSensorPairs(std::vector<CollisionPair>& sensorPairs) const;
    bool passesFilter(const CollisionPair& pair) const;
    // Adds what a contact did to its event of this step.
    void reportImpact(const ContactKey& key, double approachSpeed, double impulse);
    void breakJoints();
    // Position of body in `bodies` (O(1) through the index each step
    // records), or bodies.size() when the body is not in this world.
    std::size_t findBodyIndex(const RigidBody* body) const {
        if (!body) return bodies.size();
        const std::size_t hint = body->worldIndex;
        return hint < bodies.size() && bodies[hint].get() == body ? hint : searchBodyIndex(body);
    }
    std::size_t searchBodyIndex(const RigidBody* body) const;
    // As findBodyIndex, but a body outside this world throws std::out_of_range.
    std::size_t bodyIndex(const RigidBody* body) const {
        const std::size_t index = findBodyIndex(body);
        if (index == bodies.size()) throwUnknownBody();
        return index;
    }
    [[noreturn]] static void throwUnknownBody();
    // Records a touching contact for this step and queues its Begin/Persist
    // event. Returns false, doing nothing, if the key was already recorded.
    bool publishContact(const ContactKey& key, const CollisionManifold& manifold,
        const RigidBodyPtr& bodyA, const RigidBodyPtr& bodyB, bool skipIfActive);
    void wakeIsland(Island& island);
    // Broad-phase pair filter: collision bits, then joints that disable
    // collision between their bodies (jointedPairs, rebuilt every step).
    bool pairCollides(const CollisionPair& pair) const;
    std::vector<JointPtr> joints;
    enum class EventPhase { Begin, Persist, End };
    struct PendingEvent {
        EventPhase phase;
        CollisionEvent event;
        CollisionManifold manifold;
        RigidBodyPtr bodyA;
        RigidBodyPtr bodyB;
        // Step stamp of the last step in which this contact was touching.
        std::uint64_t activeStep = 0;
        // Where this step's event waits in pendingEvents.
        std::size_t pendingIndex = 0;
    };
    void dispatchEvents();
    // Records the start-of-step poses that advanceCcd sweeps from.
    void recordCcdStart();
    // Sweeps the step from those poses (every shape pair, translation and
    // rotation) and resolves the impacts in time order.
    std::vector<CollisionManifold> advanceCcd(float deltaTime, SimulationStatistics& statistics);
    // Position correction runs after advanceCcd and is not part of its sweep.
    // Sweeps each body's correction from its advanceCcd pose and stops it at a
    // static body it would otherwise be moved into (CCD pairs only).
    void sweepCcdCorrections(float deltaTime);
    // Legacy order: cuts each island body's position correction (since the
    // given poses) where it would first enter a static body that it had no
    // contact with this step.
    void sweepLegacyCorrections(const Island& island, const std::vector<Vector2>& fromPositions,
        const std::vector<float>& fromAngles, const std::vector<std::size_t>& statics);
    // Stops a body without CCD that the solve or the position correction
    // carried into a static body it was outside of (default order only).
    void stopAtStatics(const std::vector<Vector2>& fromPositions, const std::vector<float>& fromAngles,
        const std::vector<Vector2>& freePositions);
    // Marks (nonzero) the contacts between a dynamic and a static body that
    // only exist at a seam: the static body lies behind the face of another
    // static body that the dynamic one also contacts, at a point they share.
    // manifolds without a collision are ignored.
    std::vector<char> seamContacts(const std::vector<CollisionManifold>& manifolds) const;
    void endContacts(std::uint64_t bodyId);
    std::unordered_map<ContactKey, PendingEvent, ContactKeyHash> contactEvents;
    std::vector<PendingEvent> pendingEvents;
    std::vector<JointBreakEvent> pendingBreaks;
    ContactFilter contactFilter;
    PreSolve preSolve;
    bool dispatchingEvents = false;
    bool stepping = false;
    std::vector<RigidBodyPtr> bodies;
    std::vector<ForceRegistration> forceRegistry;
    std::vector<std::unique_ptr<IForceGenerator>> universalForceRegistry;
    std::vector<ParticleSystemPtr> particleSystems;
    std::vector<CollisionPair> potentialCollisions;
    std::vector<ICollisionListener*> collisionListeners;
    SimulationConfig simulationConfig;
    SimulationStatistics lastStepStatistics;
    std::unique_ptr<IBroadPhase> broadPhase;
    struct CachedContact {
        ContactImpulseCache impulses;
        std::uint64_t keptStep = 0;     // stamp of the last step that detected the pair
        std::uint64_t touchingStep = 0; // stamp of the last step it was touching
    };
    std::unordered_map<ContactKey, CachedContact, ContactKeyHash> contactCache;
    // Incremented at the start of every step; entries compare their stamps
    // against it instead of collecting per-step key sets.
    std::uint64_t stepStamp = 0;
    // Cached pairs that are actually touching (touchingStep == touchingStamp);
    // speculative-only cache entries are excluded from the persistent contact
    // count. Updated when a step finishes its contact bookkeeping.
    std::uint64_t touchingStamp = ~std::uint64_t{0};
    std::size_t touchingCount = 0;
    ContactKeySet jointedPairs;
    // Pairs with a one-way platform: those passing through it this step, and
    // those it held up in the last step and in this one.
    ContactKeySet passingPairs, heldPairs, heldNow;
    std::unordered_map<ContactKey, ContactSettings, ContactKeyHash> resolvedContacts;
    std::shared_ptr<const char> stateOwner = std::make_shared<const char>('\0');
    struct StepScratch;
    std::unique_ptr<StepScratch> scratch;
};

}

#endif // WORLD_H
