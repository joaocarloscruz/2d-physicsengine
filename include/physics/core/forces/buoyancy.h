#ifndef BUOYANCY_H
#define BUOYANCY_H

#include "../force_generator.h"
#include "../types.h"

namespace PhysicsEngine {
    // A pool of still or flowing water: a box of fluid that pushes up what is
    // in it with the weight of the fluid displaced (Archimedes), acting at the
    // centre of the submerged area, so boats right themselves and logs lie
    // flat. A body floats when its density is below the fluid's. Much cheaper
    // than particles (docs/fluid-particles.md) and what most games need; the
    // surface stays flat.
    //
    // Curved outlines count as polygons of 64 sides per full turn with the
    // exact total area. Submerged bodies lose speed relative to the flow at
    // rate linearDrag (1/s) times the ratio of displaced to own mass, in
    // proportion to the submerged share; angularDrag does so for spin.
    class Buoyancy : public IForceGenerator {
    public:
        Buoyancy(const Vector2& lower, const Vector2& upper, float density,
            const Vector2& gravity = {0.0f, -9.81f}, float linearDrag = 2.0f, float angularDrag = 2.0f);
        void applyForce(RigidBody* body) override;
        void setFlow(const Vector2& velocity);
        Vector2 getFlow() const { return flow; }
        // Moves the surface, for tides and filling tanks. Like the flow, it
        // does not wake sleeping bodies: call Wake() on those that float.
        void setSurface(float height);
        float getSurface() const { return upper.y; }

        struct Submerged { double area = 0; Vector2 center; };
        // What lies in the box: area and its centre in the world.
        Submerged measure(const RigidBody& body) const;

    private:
        Vector2 lower, upper;
        float density;
        Vector2 gravity;
        float linearDrag, angularDrag;
        Vector2 flow;
    };
}

#endif // BUOYANCY_H
