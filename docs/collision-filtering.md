# Collision filtering

Each `RigidBody` has a 32-bit category and mask. A pair is eligible for
collision detection only when both bodies opt into the interaction:

```cpp
(bodyA.category & bodyB.mask) != 0
    && (bodyB.category & bodyA.mask) != 0
```

New bodies use category `0x00000001` and mask `0xFFFFFFFF`, so existing code
continues to collide with every category.

```cpp
constexpr std::uint32_t playerCategory = 0x00000001;
constexpr std::uint32_t enemyCategory = 0x00000002;

player.SetCollisionCategoryBits(playerCategory);
player.SetCollisionMaskBits(enemyCategory);

enemy.SetCollisionCategoryBits(enemyCategory);
enemy.SetCollisionMaskBits(playerCategory);
```

Setting a mask to zero disables collisions for that body. Filtered pairs do not
reach narrow-phase detection, collision listeners, resolution, or the persistent
contact cache. Changing a filter takes effect during the next `World::step`.

## Groups, pairs and a filter of your own

`SetCollisionGroup(n)` overrides the bits for two bodies in the same nonzero group. A
negative group never collides with itself, which suits the limbs of one ragdoll or a
player and their bullets. A positive one always does. Zero, the default, means no group.

For rules that bits cannot express, give the world a function:

```cpp
world.setContactFilter([&](const RigidBody& a, const RigidBody& b) {
    return !sameTeam(a.GetUserData(), b.GetUserData());
});
```

It runs after the categories and groups, possibly several times a step, and must give
the same answer each time within one. To decide per contact, with its geometry known,
use `World::setPreSolve`:

```cpp
world.setPreSolve([&](const CollisionManifold& contact, ContactSettings& settings) {
    if (isIcy(contact)) settings.staticFriction = settings.dynamicFriction = 0;
    if (isGhost(contact)) settings.enabled = false;
});
```

## One-way platforms

`SetOneWay(true, localNormal)` makes a body solid only for those that come from the side
the normal points to, by default from above. Others pass until they are wholly on that
side. `SetIgnoresOneWay(true)` on a body lets it drop through while it is set;
[`CharacterController::dropThrough`](making-a-game.md#the-player) does this for a player.

In JavaScript: `setCollisionGroup`, `setOneWay(enabled, normal)`, `setIgnoresOneWay` and
`engine.ignoreCollision(a, b, ignore)` for one pair. Functions cannot be passed in.
