// Scenes for forces and joints a workbench does not have: water, planets,
// gears and pulleys, and things that break.
(function (root, factory) {
    if (typeof module === 'object' && module.exports) module.exports = factory();
    else root.PlaygroundToys = factory();
})(typeof self !== 'undefined' ? self : this, function () {
    'use strict';

    const FLOOR_TOP = -5;
    const material = (density, restitution, friction) =>
        ({density, restitution, staticFriction: friction, dynamicFriction: 0.8 * friction});
    const PINE = material(0.45, 0.1, 0.6), STONE = material(2.4, 0.1, 0.6), CORK = material(0.2, 0.2, 0.6);

    // ---- water --------------------------------------------------------------

    function buildHarbour(s) {
        s.arena();
        const level = -0.6;
        const water = s.own(s.physics.addBuoyancy(s.engine, {x: -10, y: FLOOR_TOP}, {x: 10, y: level}, 1, {x: 0, y: -9.81}, 1.5, 1.5));
        s.water = {left: -10, right: 10, bottom: FLOOR_TOP, at: time => level + 0.12 * Math.sin(1.6 * time)};
        // A boat is a concave outline: the cargo sits inside it.
        const hull = [[-2.6, 1], [-1.9, -0.6], [1.9, -0.6], [2.6, 1], [2.25, 1], [1.65, -0.25], [-1.65, -0.25], [-2.25, 1]];
        s.solid(hull, {x: -4, y: 0.1}, {material: PINE, name: 'Boat'});
        for (const [x, y] of [[-4.9, 0.4], [-4, 0.4], [-3.1, 0.4], [-4.4, 1.2]]) s.box(0.75, 0.75, {x, y}, {material: CORK});
        // A buoy: a float with a heavy keel, so it always rights itself.
        const tilt = 1.2;
        const buoy = s.solid([[-0.6, 0.35], [-0.6, -0.1], [-0.12, -0.35], [-0.12, -1.5], [0.12, -1.5], [0.12, -0.35], [0.6, -0.1], [0.6, 0.35], [0.1, 0.5], [0.1, 1.3], [-0.1, 1.3], [-0.1, 0.5]],
            {x: 1.2, y: 0}, {material: PINE, angle: tilt, name: 'Buoy', category: 4});
        const lead = s.ball(0.2, {x: 1.2 + 1.5 * Math.sin(tilt), y: -1.5 * Math.cos(tilt)}, {material: material(4, 0.1, 0.5), angle: tilt, art: 'weight', mask: ~4 >>> 0});
        s.weld(buoy, lead, buoy.body.getLocalPoint({x: lead.x, y: lead.y}), {x: 0, y: 0});
        s.capsule(1, 0.3, {x: 4, y: 2}, {material: PINE, angle: 0.4});
        s.ball(0.5, {x: 6, y: 3}, {material: CORK});
        s.ball(0.55, {x: 7.8, y: 2}, {material: material(0.75, 0.1, 0.5)});
        s.ball(0.4, {x: 3, y: 4.5}, {material: STONE});
        s.box(0.9, 0.9, {x: 6.5, y: 5}, {material: material(0.9, 0.1, 0.5)});
        s.controllers.push((scene, time) => {
            water.setSurface(s.water.at(time));
            water.setFlow({x: 0.7 * Math.sin(0.5 * time), y: 0});
        });
        s.status = () => 'Water at 1, pine 0.45, cork 0.2, stone 2.4 kg per square metre';
    }

    // ---- planets ------------------------------------------------------------

    function buildPlanets(s) {
        const worlds = [{x: -2.6, y: 0.4, radius: 1.9, pull: 14, moons: [[3.6, 0], [4.7, 2.4]]}, {x: 7.2, y: 3.4, radius: 0.8, pull: 9, moons: [[1.7, 1]]}];
        s.scenery = 'space';
        s.wells = worlds;
        for (const w of worlds) {
            // Beyond `range` a world does not pull, so each keeps its own.
            const well = s.own(s.physics.addPointGravity(s.engine, w, w.radius, w.pull, w.radius * 3.1));
            s.ball(w.radius, w, {isStatic: true, material: material(1, 0.1, 0.9), art: 'planet'});
            for (const [distance, angle] of w.moons) {
                const at = {x: w.x + distance * Math.cos(angle), y: w.y + distance * Math.sin(angle)}, v = well.getOrbitSpeed(distance);
                s.ball(0.17, at, {material: material(0.5, 0.4, 0.4), art: 'moon'}).body.setVelocity({x: -v * Math.sin(angle), y: v * Math.cos(angle)});
            }
        }
        const [home] = worlds;
        for (let tower = 0; tower < 5; ++tower) {
            const angle = tower * 2 * Math.PI / 5 + 0.3;
            for (let i = 0; i < 2 + tower % 2; ++i) {
                const r = home.radius + 0.21 + 0.42 * i;
                s.box(0.55 - 0.08 * i, 0.4, {x: home.x + r * Math.cos(angle), y: home.y + r * Math.sin(angle)},
                    {material: material(1, 0, 0.8), angle: angle - Math.PI / 2});
            }
        }
        s.potential = r => {
            let total = 0;
            for (const w of worlds) {
                const d = Math.hypot(r.x - w.x, r.y - w.y);
                if (d < w.radius * 3.1) total += w.pull * w.radius * w.radius * (1 / w.radius - 1 / Math.max(d, w.radius));
            }
            return total;
        };
    }

    // ---- gears and pulleys ----------------------------------------------------

    function buildGears(s) {
        s.arena();
        const {physics} = s, zero = {x: 0, y: 0}, ghost = {category: 2, mask: 0};
        const wheel = (radius, x, y, teeth, turn = 0) => {
            const post = s.anchor({x, y});
            const gear = s.ball(radius, {x, y}, {material: material(1, 0, 0.5), art: 'gear', angle: turn, ...ghost});
            gear.teeth = teeth;
            return {gear, joint: s.revolute(post, gear)};
        };
        // How far to turn gear B so that a tooth of A meets a gap of B, when B is
        // in the direction `toward` from A.
        const mesh = (turnA, teethA, teethB, toward) =>
            toward + Math.PI - (0.5 - (toward - turnA) * teethA / (2 * Math.PI)) * 2 * Math.PI / teethB;
        // Teeth counts set the ratios: 12 drives 24 drives 16.
        const pitch = 0.075, radius = teeth => pitch * teeth;
        const small = wheel(radius(12), -8.2, 3.6, 12), reach = radius(12) + radius(24);
        const large = wheel(radius(24), -8.2 + reach * 0.8, 3.6 - reach * 0.6, 24, mesh(0, 12, 24, -Math.atan2(0.6, 0.8)));
        const last = wheel(radius(16), large.gear.x + radius(24) + radius(16), large.gear.y, 16, mesh(large.gear.a, 24, 16, 0));
        small.joint.setMotor(true, 3, 400);
        const link = (a, b) => s.addJointRecord('gear', physics.createGearJoint(a.gear.body, b.gear.body, b.gear.teeth / a.gear.teeth), a.gear, b.gear, zero, zero);
        s.gears = [link(small, large), link(large, last)];
        // The last gear turns a crank, and the crank works a piston.
        const guide = s.anchor({x: last.gear.x, y: -3.4}, 0.4), rod = 2.9;
        const pin = {x: 0.85, y: 0};
        const piston = s.box(1.5, 0.5, {x: last.gear.x, y: last.gear.y - Math.sqrt(rod * rod - 0.85 * 0.85)}, {material: material(1, 0, 0.5)});
        s.prismatic(guide, piston, {x: 0, y: 1}, {category: 2});
        s.crank(last.gear, piston, rod, pin);

        // Two loads over a pulley, one a bucket that fills up.
        const beam = 6.2;
        for (const x of [3, 7]) s.ball(0.35, {x, y: beam}, {isStatic: true, mask: 0, art: 'sheave'});
        const bucket = s.solid([[-0.9, 0.8], [-0.7, -0.7], [0.7, -0.7], [0.9, 0.8], [0.74, 0.8], [0.56, -0.54], [-0.56, -0.54], [-0.74, 0.8]],
            {x: 3, y: 2.4}, {material: material(1, 0, 0.6), name: 'Bucket'});
        const block = s.box(1.3, 1.3, {x: 7, y: -3.4}, {material: material(1.4, 0, 0.6)});
        const hook = {x: 0, y: 1.1};
        const rope = physics.createPulleyJoint(bucket.body, block.body, {x: 3, y: beam}, {x: 7, y: beam}, hook, {x: 0, y: 0.65}, 1);
        const record = s.addJointRecord('pulley', rope, bucket, block, hook, {x: 0, y: 0.65});
        record.over = [{x: 3, y: beam}, {x: 7, y: beam}];
        record.bail = [0, 3].map(i => ({x: bucket.outline[i][0] * 0.94, y: bucket.outline[i][1]}));
        bucket.body.setAngularDamping(3);
        let dropped = 0;
        s.controllers.push((scene, time) => {
            if (dropped < 14 && time > 1 + 0.45 * dropped) {
                const side = dropped % 2 ? 0.25 : -0.25;
                s.ball(0.2, {x: 3 + side, y: 5.6}, {material: material(1.6, 0.05, 0.6)});
                ++dropped;
            }
        });
        s.status = () => `rope tension ${rope.getTension().toFixed(1)} N`;
    }

    // ---- demolition -----------------------------------------------------------

    function buildDemolition(s) {
        s.arena();
        s.particles = [];
        // Panels glued edge to edge: each weld holds until its limit.
        const tower = (x, floors, width) => {
            const wide = 0.5, storey = 1.5;
            let y = FLOOR_TOP;
            for (let floor = 0; floor < floors; ++floor) {
                const posts = [-1, 1].map(side => s.box(wide * 0.6, storey, {x: x + side * (width / 2 - 0.2), y: y + storey / 2}, {material: material(1, 0.05, 0.7)}));
                const slab = s.box(width, 0.3, {x, y: y + storey + 0.15}, {material: material(1, 0.05, 0.7)});
                posts.forEach((post, i) => s.glue(post, slab, {x: 0, y: storey / 2}, {x: (i ? 1 : -1) * (width / 2 - 0.2), y: -0.15}, 260));
                if (floor % 2) s.box(0.7, 0.7, {x, y: y + 0.35}, {material: PINE});
                y += storey + 0.3;
            }
            s.ball(0.45, {x, y: y + 0.46}, {material: PINE});
        };
        tower(-5.6, 4, 2.6);
        tower(0, 5, 2.8);
        tower(5.6, 3, 2.6);
        s.tap = (x, y) => { s.disturbed = true; s.blast({x, y}, 3.2, 5); };
        s.afterStep.push(time => {
            for (const p of s.particles) { p.age += s.fixedTimeStep; p.x += p.vx * s.fixedTimeStep; p.y += p.vy * s.fixedTimeStep; }
            s.particles = s.particles.filter(p => p.age < p.life);
        });
        s.status = () => `${s.joints.length} of ${s.glued} joints hold`;
    }

    return {
        TOYS: [
            {name: 'Harbour', description: 'Things of different density float, sink and right themselves. Pull the boat under and let go.',
                solverIterations: 16, build: buildHarbour},
            {name: 'Small worlds', description: 'Gravity points to the middle of each planet. The moons keep circular orbits by themselves.',
                gravity: 0, open: true, solverIterations: 16, build: buildPlanets},
            {name: 'Gears and pulleys', description: 'One motor turns three meshed gears and a piston. Balls fill the bucket until it outweighs the block.',
                solverIterations: 20, build: buildGears},
            {name: 'Demolition', description: 'The joints give way when the load on them passes their limit.',
                controls: 'Click empty space to blast', solverIterations: 16, build: buildDemolition},
        ],
    };
});
