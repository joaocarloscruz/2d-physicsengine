const assert = require('node:assert/strict');

const DT = 1 / 60;
const STONE = {density: 1, restitution: 0, staticFriction: 0.6, dynamicFriction: 0.5};
const EVERYTHING = {categoryBits: 0xffffffff, maskBits: 0xffffffff};
const near = (actual, expected, tolerance, what) =>
    assert.ok(Math.abs(actual - expected) <= tolerance, `${what}: ${actual}, expected ${expected}`);

// A world whose handles are all freed together.
function world(physics, gravity = -9.81) {
    const engine = new physics.Engine(), owned = [];
    if (gravity) physics.addGravity(engine, {x: 0, y: gravity});
    const keep = handle => { owned.push(handle); return handle; };
    return {
        engine, keep,
        body(shape, position, isStatic = false, material = STONE) {
            const body = physics.createRigidBody(shape, material, position, isStatic);
            shape.delete();
            engine.addBody(keep(body));
            return body;
        },
        box(w, h, position, isStatic) { return this.body(physics.Polygon.makeBox(w, h), position, isStatic); },
        ball(r, position, isStatic) { return this.body(new physics.Circle(r), position, isStatic); },
        joint(joint) { engine.addJoint(keep(joint)); return joint; },
        run(seconds, before) {
            for (let i = 0; i < Math.round(seconds / DT); ++i) { if (before) before(i * DT); engine.step(DT); }
        },
        free() { for (const handle of owned.reverse()) handle.delete(); engine.delete(); },
    };
}

function outline(physics, points) {
    const list = new physics.PointList();
    for (const [x, y] of points) list.add({x, y});
    return list;
}

function testCompounds(physics) {
    const w = world(physics);
    const ground = outline(physics, [[-10, 2], [-4, 0], [4, 0], [10, 2]]);
    assert.equal(ground.size(), 4);
    assert.deepEqual(ground.getPoint(3), {x: 10, y: 2});
    assert.throws(() => ground.getPoint(4));
    w.body(physics.createTerrain(ground, 1, false), {x: 0, y: 0}, true);
    ground.delete();

    // An L, two metres long and tall, one wide: area 3, resting on its foot.
    const l = outline(physics, [[0, 0], [2, 0], [2, 1], [1, 1], [1, 2], [0, 2]]);
    const shape = physics.createConcave(l, true), offset = shape.getOffset();
    near(shape.getArea(), 3, 1e-5, 'area of the L');
    near(offset.x, 5 / 6, 1e-5, 'centroid x');
    near(offset.y, 5 / 6, 1e-5, 'centroid y');
    assert.ok(shape.getPartCount() >= 2);
    l.delete();
    const body = w.body(shape, {x: 0, y: 1.5});
    w.run(3);
    near(body.getPosition().y, 5 / 6, 0.03, 'the L rests on its foot');
    near(body.getOrientation(), 0, 0.02, 'the L stands');

    const builder = new physics.CompoundBuilder(), ball = new physics.Circle(0.3), bar = physics.Polygon.makeBox(2, 0.2);
    builder.add(ball, {x: -1, y: 0}, 0);
    builder.add(ball, {x: 1, y: 0}, 0);
    builder.add(bar, {x: 0, y: 0}, 0);
    ball.delete(); bar.delete();
    const dumbbell = builder.build(true);
    builder.delete();
    assert.equal(dumbbell.getPartCount(), 3);
    const thrown = w.body(dumbbell, {x: 0, y: 5});
    w.run(3);
    assert.ok(thrown.getPosition().y < 3, 'the dumbbell fell');
    const box = body.getAABB();
    near(box.max.x - box.min.x, 2, 0.1, 'bounds of the L');
    w.free();

    const line = outline(physics, [[0, 0], [1, 0]]);
    assert.throws(() => physics.createConcave(line, true));
    assert.throws(() => physics.createPolygon(line));
    line.delete();
}

function testBodies(physics) {
    const w = world(physics);
    const floating = w.box(1, 1, {x: 0, y: 5}), falling = w.box(1, 1, {x: 5, y: 50});
    floating.setGravityScale(0);
    falling.setLinearDamping(2);
    falling.setAngularDamping(1);
    w.run(4);
    assert.equal(floating.getPosition().y, 5);
    near(falling.getVelocity().y, -9.81 / 2, 0.02, 'terminal speed under damping');
    floating.applyImpulseAt({x: 0, y: 1}, {x: 0.5, y: 5});
    near(floating.getVelocity().y, 1, 1e-5, 'speed from an impulse');
    near(floating.getAngularVelocity(), 0.5 * 6, 1e-4, 'spin from an off-centre impulse');
    floating.setOrientation(Math.PI / 2);
    const p = floating.getWorldPoint({x: 1, y: 0});
    near(p.y - floating.getPosition().y, 1, 1e-5, 'world point');
    near(floating.getLocalPoint(p).x, 1, 1e-5, 'local point');
    floating.setStatic(true);
    assert.ok(floating.isStatic());
    floating.setCollisionGroup(-3);
    assert.equal(floating.getCollisionGroup(), -3);
    const middle = falling.getInterpolatedPosition(0.5), last = falling.getInterpolatedPosition(0);
    near(middle.y, (last.y + falling.getPosition().y) / 2, 1e-5, 'interpolated position');
    w.free();

    // A conveyor carries, a one-way platform lets through from below only.
    const c = world(physics);
    const belt = c.box(20, 1, {x: 0, y: -0.5}, true), crate = c.box(0.5, 0.5, {x: 0, y: 0.26});
    belt.setSurfaceSpeed(2);
    const deck = c.box(4, 0.2, {x: -6, y: 2}, true);
    deck.setOneWay(true);
    assert.ok(deck.isOneWay());
    const hopper = c.ball(0.2, {x: -6, y: 1});
    hopper.setVelocity({x: 0, y: 7});
    c.run(2);
    near(crate.getVelocity().x, 2, 0.02, 'belt speed');
    near(hopper.getPosition().y, 2.3, 0.02, 'landed on the deck');
    hopper.setIgnoresOneWay(true);
    c.run(0.3);
    assert.ok(hopper.getPosition().y < 1.9, 'dropped through');
    c.free();
}

function testForces(physics) {
    // A circular orbit keeps its radius.
    const w = world(physics, 0);
    const planet = w.keep(physics.addPointGravity(w.engine, {x: 0, y: 0}, 1, 10, 0));
    const moon = w.ball(0.1, {x: 4, y: 0});
    const speed = planet.getOrbitSpeed(4);
    near(speed, Math.sqrt(10 / 4), 1e-5, 'orbit speed');
    moon.setVelocity({x: 0, y: speed});
    w.run(20);
    const p = moon.getPosition();
    near(Math.hypot(p.x, p.y), 4, 0.03, 'orbit radius');
    w.free();

    // Half as dense as the water: half under.
    const pool = world(physics);
    const water = pool.keep(physics.addBuoyancy(pool.engine, {x: -5, y: -5}, {x: 5, y: 0}, 2, {x: 0, y: -9.81}, 2, 2));
    const raft = pool.box(1, 1, {x: 0, y: 0.5});
    pool.run(10);
    near(raft.getPosition().y, 0, 0.01, 'floats half under');
    near(water.getSubmergedArea(raft), 0.5, 0.01, 'submerged area');
    water.setFlow({x: 1, y: 0});
    pool.run(2);
    assert.ok(raft.getVelocity().x > 0.3, 'carried by the flow');
    const wind = pool.keep(physics.addWind(pool.engine, {x: 0, y: 0}, 1.2, 1));
    wind.setVelocity({x: -3, y: 0});
    assert.equal(wind.getVelocity().x, -3);
    pool.free();

    const range = world(physics);
    range.box(20, 1, {x: 0, y: -0.5}, true);
    const close = range.ball(0.25, {x: 1, y: 0.25}), away = range.ball(0.25, {x: 9, y: 0.25});
    const blast = physics.explode(range.engine, {x: 0, y: 0.25}, 4, 2, true);
    assert.equal(blast.size(), 1);
    const hit = blast.getBody(0);
    assert.equal(hit.getId(), close.getId());
    assert.ok(blast.getDistance(0) < 1 && blast.getImpulse(0).x > 0);
    hit.delete(); blast.delete();
    assert.ok(close.getVelocity().x > 0);
    assert.equal(away.getVelocity().x, 0);
    range.free();
}

function testJoints(physics) {
    // Atwood: two and one kilograms accelerate at g/3.
    const w = world(physics);
    const heavy = w.box(2, 1, {x: -2, y: 0}), light = w.box(1, 1, {x: 2, y: 0}), zero = {x: 0, y: 0};
    const pulley = w.joint(physics.createPulleyJoint(heavy, light, {x: -2, y: 8}, {x: 2, y: 8}, zero, zero, 1));
    w.run(1);
    near(heavy.getVelocity().y, -9.81 / 3, 0.02, 'Atwood speed');
    near(pulley.getTension(), 2 * 9.81 * 2 / 3, 0.1, 'Atwood tension');
    const end = pulley.getBodyA();
    assert.equal(end.getId(), heavy.getId());
    end.delete();
    w.free();

    const g = world(physics, 0);
    const post = g.box(0.1, 0.1, {x: 0, y: 10}, true);
    const small = g.ball(0.5, {x: -3, y: 0}), large = g.ball(1, {x: 3, y: 0});
    const axle = g.joint(physics.createRevoluteJoint(post, small, {x: -3, y: -10}, zero));
    g.joint(physics.createRevoluteJoint(post, large, {x: 3, y: -10}, zero));
    axle.setMotor(true, 4, 100);
    const gear = g.joint(physics.createGearJoint(small, large, -2));
    g.run(2);
    near(small.getAngularVelocity(), 4, 0.05, 'driving gear');
    near(Math.abs(large.getAngularVelocity()), 2, 0.05, 'driven gear');
    near(gear.getError(), 0, 0.01, 'gear error');
    g.free();

    // A motor joint carries a lift to its offset; a joint past its limit breaks.
    const m = world(physics);
    const base = m.box(1, 1, {x: 0, y: 0}, true), lift = m.box(1, 0.2, {x: 0, y: 2});
    const motor = m.joint(physics.createMotorJoint(base, lift, 200, 200, 0.3));
    motor.setLinearOffset({x: 0, y: 4});
    const load = m.box(1, 1, {x: 5, y: 0}), hook = m.box(0.2, 0.2, {x: 5, y: 3}, true);
    const wire = m.joint(physics.createDistanceJoint(hook, load, 3, zero, zero));
    wire.setBreakLimits(30, Infinity);
    assert.equal(wire.getBreakForce(), 30);
    m.run(2);
    near(lift.getPosition().y, 4, 0.02, 'lift height');
    near(Math.abs(wire.getReactionForce().y), 9.81, 0.05, 'weight on the wire');
    let broken = m.engine.takeBrokenJoints();
    assert.equal(broken.size(), 0);
    broken.delete();
    load.applyImpulseAt({x: 0, y: -5}, load.getPosition());
    m.run(0.5);
    broken = m.engine.takeBrokenJoints();
    assert.equal(broken.size(), 1);
    assert.ok(broken.getForce(0) > 30);
    const gone = broken.getJoint(0);
    assert.ok(gone.isAliasOf(wire));
    gone.delete(); broken.delete();
    assert.ok(load.getPosition().y < -0.5, 'the load fell');
    m.free();
}

function testWorld(physics) {
    const w = world(physics);
    const ground = w.box(20, 1, {x: 0, y: -0.5}, true), crate = w.box(1, 1, {x: 0, y: 0.5}), ball = w.ball(0.5, {x: 5, y: 3});
    assert.equal(w.engine.getBodyCount(), 3);
    const third = w.engine.getBody(2);
    assert.equal(third.getId(), ball.getId());
    third.delete();
    assert.throws(() => w.engine.getBody(3));
    w.run(0.2);
    const touching = w.engine.getContacts(crate);
    assert.equal(touching.size(), 1);
    assert.equal(touching.getEvent(0).bodyAId, ground.getId());
    touching.delete();

    // The same second twice.
    const state = physics.saveState(w.engine);
    w.run(1);
    const first = ball.getPosition();
    physics.restoreState(w.engine, state);
    w.run(1);
    assert.deepEqual(ball.getPosition(), first);
    state.delete();

    // Speed and impulse of the landing. A dead stop of m*v.
    w.engine.enableCollisionEvents(true);
    const drop = w.ball(0.5, {x: -5, y: 2.5});
    let landing = null;
    w.run(1.5, () => {
        const list = w.engine.takeCollisionEvents();
        for (let i = 0; i < list.size(); ++i) {
            const e = list.getEvent(i);
            if (!landing && e.bodyBId === drop.getId()) landing = e;
        }
        list.delete();
    });
    near(landing.approachSpeed, Math.sqrt(2 * 9.81 * 2), 0.2, 'landing speed');
    near(landing.impulse, drop.getMass() * landing.approachSpeed, 0.3, 'landing impulse');

    // Queries: areas, sweeps and an ignored body.
    let found = physics.queryAABB(w.engine, {x: -1, y: 0.2}, {x: 1, y: 0.8});
    assert.equal(found.size(), 1);
    found.delete();
    const probe = new physics.Circle(0.4);
    found = physics.queryShape(w.engine, probe, {x: 0.8, y: 0.5}, 0);
    assert.equal(found.size(), 1);
    found.delete();
    let cast = physics.shapeCastNearest(w.engine, probe, {x: 0, y: 5}, 0, {x: 0, y: -10});
    assert.equal(cast.getBodyId(0), crate.getId());
    near(cast.getHit(0).position.y, 1.4, 0.01, 'where the probe stops');
    cast.delete();
    cast = physics.shapeCastNearest(w.engine, probe, {x: 0, y: 5}, 0, {x: 0, y: -10}, EVERYTHING, crate);
    assert.equal(cast.getBodyId(0), ground.getId());
    cast.delete();
    cast = physics.shapeCastAll(w.engine, probe, {x: 0, y: 5}, 0, {x: 0, y: -10});
    assert.equal(cast.size(), 2);
    cast.delete(); probe.delete();
    const corner = physics.closestPoint(crate, {x: 3, y: 0.5});
    near(corner.x, 0.5, 0.01, 'closest point');

    // One pair set apart, everything else as before.
    w.engine.ignoreCollision(crate, ground, true);
    w.run(0.5);
    assert.ok(crate.getPosition().y < 0, 'falls through the ground');
    w.engine.ignoreCollision(crate, ground, false);
    assert.ok(drop.getPosition().y > 0.4, 'the ball does not');
    w.free();
}

function testCharacter(physics) {
    const w = world(physics);
    w.box(40, 1, {x: 0, y: -0.5}, true);
    const step = w.box(4, 0.25, {x: 6, y: 0.125}, true), wall = w.box(1, 6, {x: 12, y: 3}, true);
    const settings = physics.defaultCharacterSettings();
    settings.airJumps = 1;
    const player = physics.createCharacter(w.engine, {x: 0, y: 1}, settings);
    assert.equal(player.getSettings().airJumps, 1);
    const run = (seconds, act) => w.run(seconds, t => { if (act) act(t); player.update(DT); });
    run(0.5);
    assert.ok(player.isGrounded());
    near(player.getFeet().y, 0, 0.03, 'feet on the ground');
    player.move(1);
    run(1);
    near(player.getVelocity().x, settings.walkSpeed, 1e-3, 'walking speed');
    near(player.getFeet().y, 0.25, 0.03, 'walked up the step');
    const under = player.getGround();
    assert.equal(under.getId(), step.getId());
    under.delete();
    run(1.5);
    assert.equal(player.getWall(), 1);
    assert.ok(player.getPosition().x < 11.3);
    player.move(0);
    run(0.3);
    player.jump();
    let top = 0;
    const from = player.getFeet().y;
    run(1, () => { top = Math.max(top, player.getFeet().y - from); });
    near(top, settings.jumpHeight, 0.06, 'jump height');
    assert.ok(player.isGrounded());

    // A rollback of the world and the character together.
    const state = physics.saveState(w.engine), saved = player.saveState();
    const act = t => { player.move(-1); if (t === 0) player.jump(); };
    run(0.4, act);
    const there = player.getPosition();
    physics.restoreState(w.engine, state);
    player.restoreState(saved);
    run(0.4, act);
    assert.deepEqual(player.getPosition(), there);
    const other = physics.createCharacter(w.engine, {x: -9, y: 3}, settings);
    assert.throws(() => player.restoreState(other));
    other.delete(); saved.delete(); state.delete();

    settings.airJumps = 0.5;
    assert.throws(() => player.setSettings(settings));
    settings.airJumps = 0; settings.height = 0.1;
    assert.throws(() => physics.createCharacter(w.engine, {x: 0, y: 9}, settings));
    player.delete();
    w.free();

    // The controller keeps the engine alive by itself.
    const engine = new physics.Engine(), lone = physics.createCharacter(engine, {x: 0, y: 0}, physics.defaultCharacterSettings());
    engine.delete();
    lone.update(DT);
    assert.equal(lone.isGrounded(), false);
    lone.delete();
}

function smoke(physics) {
    testCompounds(physics);
    testBodies(physics);
    testForces(physics);
    testJoints(physics);
    testWorld(physics);
    testCharacter(physics);
}

module.exports = {smoke};
