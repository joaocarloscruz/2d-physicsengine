#include "physics/core/collisions/broad_phase/sweep_and_prune.h"
#include "physics/core/types.h"
#include <algorithm>
#include <cstdint>
#include <limits>
#include <vector>
#include <stdexcept>

namespace PhysicsEngine {

    namespace {
    struct Endpoint {
        float value;
        std::uint32_t tag; // body index * 2, plus one for the start

        bool operator<(const Endpoint& other) const {
            return value < other.value;
        }
    };
    // A body whose interval is open, with what a scan reads kept together.
    struct Active {
        AABB box;
        std::uint32_t index;
        bool isStatic;
    };
    }

    std::vector<CollisionPair> SweepAndPrune::FindPotentialCollisions(const std::vector<RigidBodyPtr>& bodies) {
        return FindSpeculativeCollisions(bodies, {});
    }

    std::vector<CollisionPair> SweepAndPrune::FindSpeculativeCollisions(const std::vector<RigidBodyPtr>& bodies,
                                                                        const std::vector<float>& margins) {
        return Find(bodies, margins, nullptr, nullptr);
    }

    std::vector<CollisionPair> SweepAndPrune::FindSpeculativeCollisions(const std::vector<RigidBodyPtr>& bodies,
        const std::vector<float>& margins, const std::vector<AABB>& knownBounds, const std::vector<char>& known) {
        if (knownBounds.size() != bodies.size() || known.size() != bodies.size())
            throw std::invalid_argument("Sweep and prune needs one known bound per body.");
        return Find(bodies, margins, &knownBounds, &known);
    }

    std::vector<CollisionPair> SweepAndPrune::Find(const std::vector<RigidBodyPtr>& bodies, const std::vector<float>& margins,
                                                   const std::vector<AABB>* knownBounds, const std::vector<char>* known) {
        if (!margins.empty() && margins.size() != bodies.size())
            throw std::invalid_argument("Sweep and prune needs one margin per body.");
        std::vector<CollisionPair> potentialCollisions;
        if (bodies.empty()) {
            return potentialCollisions;
        }

        if (bodies.size() > std::numeric_limits<std::uint32_t>::max() / 2)
            throw std::length_error("Sweep and prune has too many bodies.");
        std::vector<Endpoint> endpoints;
        endpoints.reserve(bodies.size() * 2);
        std::vector<AABB> bounds;
        bounds.reserve(bodies.size());
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            if (!bodies[i])
                throw std::invalid_argument("Sweep and prune requires valid rigid bodies.");
            bounds.push_back(known && (*known)[i] ? (*knownBounds)[i] : bodies[i]->GetAABB());
            if (!margins.empty()) {
                const Vector2 grow{margins[i], margins[i]};
                bounds.back().min = bounds.back().min - grow;
                bounds.back().max = bounds.back().max + grow;
            }
            const auto tag = static_cast<std::uint32_t>(i * 2);
            endpoints.push_back({bounds.back().min.x, tag + 1});
            endpoints.push_back({bounds.back().max.x, tag});
        }

        std::sort(endpoints.begin(), endpoints.end());

        // Geometry is fixed during this call. Reuse its bounds for every pair,
        // but take fresh snapshots next time so moved bodies are never stale.
        // Insertion-ordered active set; pairs come out in the same order as
        // they would from a linked list, but scans stay contiguous.
        std::vector<Active> activeList;
        for (const auto& endpoint : endpoints) {
            const std::uint32_t index = endpoint.tag / 2;
            if (endpoint.tag & 1) {
                const auto& body = bodies[index];
                const AABB box = bounds[index];
                const bool isStatic = body->IsStatic();
                for (const Active& active : activeList)
                    if (box.IsOverlapping(active.box) && !(isStatic && active.isStatic))
                        potentialCollisions.push_back({body, bodies[active.index]});
                activeList.push_back({box, index, isStatic});
            } else {
                const auto found = std::find_if(activeList.begin(), activeList.end(),
                    [&](const Active& active) { return active.index == index; });
                if (found != activeList.end()) activeList.erase(found);
            }
        }

        return potentialCollisions;
    }
}
