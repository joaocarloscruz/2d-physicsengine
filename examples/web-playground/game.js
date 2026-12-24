// Goat Run: a small platform game, and the longest example of using the engine
// for one. Everything physical in it is the engine's: the goat and the beetles
// are CharacterControllers, the coins and pads are sensors, the ground is one
// terrain shape per island. What is here is the level and the rules.
//
// Like scenes.js it has no DOM dependency; game-art.js draws it, and
// scenes-test.cjs plays it to the end.
(function (root, factory) {
    if (typeof module === 'object' && module.exports) module.exports = factory();
    else root.PlaygroundGame = factory();
})(typeof self !== 'undefined' ? self : this, function () {
    'use strict';

    const material = (density, restitution, friction) =>
        ({density, restitution, staticFriction: friction, dynamicFriction: 0.8 * friction});
    const EARTH = material(1, 0, 0.8), WOOD = material(0.5, 0.05, 0.6), IRON = material(3, 0.1, 0.5);

    const GOAT = {width: 0.8, height: 1, jumpHeight: 2.3, mass: 0.35, walkSpeed: 6.5};
    const BEETLE = {width: 0.8, height: 0.8, walkSpeed: 1.6};
    const SWIM_SPEED = 3.5;
    const PIT = -6;                       // below this the goat has fallen
    const WATER = {left: 50, right: 66, bottom: -4, surface: 0.4, density: 1};
    const PAD_SPEED = 19.6;               // enough for the 6 m cliff behind it
    const FUSE = 0.7;                     // seconds from the plunger to the bang

    // Ground outlines from left to right. Gentle hills are sampled each metre.
    const hills = (from, to, height) => {
        const points = [];
        for (let x = from; x <= to; ++x) points.push([x, height(x)]);
        return points;
    };
    const ISLANDS = [
        [[-16, 9], [-8, 9], [-8, 0], ...hills(3, 19, x => 1.1 * (1 - Math.cos((x - 3) / 16 * 4 * Math.PI)) * (x < 11 ? 0.6 : 1)), [26, 0]],
        [[35, 1], [50, 1], [54, -2.6], [62, -2.6], [66, 1], [76, 1], [76, 7], [84, 7]],
        [[94, 7], [99, 7], ...hills(100, 108, x => 4.5 + 2.5 * Math.cos((x - 99) / 9 * Math.PI)), [109, 2], [128, 2], [128, 9], [136, 9]],
    ];
    const CHECKPOINTS = [[0, 0], [36.5, 1], [67, 1], [95.5, 7], [109.5, 2]];
    const COINS = [
        [5, 2.2], [7, 3], [9, 2.2], [13, 3.2], [15, 4], [17, 3.2],
        [28.5, 2], [30.5, 3], [32.5, 2],
        [40, 4.2], [43.5, 6.2], [47, 8.2], [44.8, 2],
        [54.5, 2.2], [58, 2.6], [61.5, 2.2], [58, -1.6],
        [75.1, 5], [80, 8.2], [82, 8.2],
        [87, 8.2], [89, 8.6], [91, 8.2],
        [104, 6.2], [106, 5], [121, 3], [122.5, 3],
    ];

    function build(s) {
        const {physics, engine} = s;
        s.scenery = 'mountains';
        s.particles = [];
        s.props = [];
        const spark = (x, y, count, color, speed = 3, size = 0.07) => {
            for (let i = 0; i < count; ++i) {
                const angle = (i + 0.5) / count * Math.PI, v = speed * (0.6 + 0.4 * Math.sin(12.9898 * i));
                s.particles.push({x, y, vx: v * Math.cos(angle), vy: v * Math.sin(angle), age: 0, life: 0.45 + 0.03 * (i % 7), size, color});
            }
        };

        // ---- the level ------------------------------------------------------

        const islands = ISLANDS.map(points => s.terrain(points, 5, {material: EARTH, art: 'island'}));

        const lift = s.box(2.6, 0.4, {x: 28, y: 0.4}, {isStatic: true, kinematic: true, material: EARTH, art: 'lift'});
        const liftAt = time => ({x: 30.5 - 2.7 * Math.cos(time * 1.1), y: 0.4 + 0.5 * Math.sin(time * 1.1)});
        lift.body.setPosition(liftAt(0));

        for (const [x, y] of [[40, 3], [43.5, 5], [47, 7]]) {
            s.box(2.6, 0.25, {x, y}, {isStatic: true, material: EARTH, art: 'deck'}).body.setOneWay(true);
        }

        for (const [x, y] of [[20.4, 0.42], [21.3, 0.42], [20.85, 1.23]]) s.box(0.8, 0.8, {x, y}, {material: WOOD});

        const water = s.own(physics.addBuoyancy(engine, {x: WATER.left, y: WATER.bottom}, {x: WATER.right, y: WATER.surface},
            WATER.density, {x: 0, y: -9.81}, 2, 2));
        islands[1].wet = WATER;
        s.water = {...WATER, floor: ISLANDS[1].filter(([x]) => x >= WATER.left && x <= WATER.right), at: time => WATER.surface + 0.06 * Math.sin(1.7 * time)};
        const bed = s.anchor({x: 58, y: -2.6});
        for (const x of [54.5, 58, 61.5]) {
            const raft = s.box(2.2, 0.36, {x, y: 0.4}, {material: WOOD, art: 'raft'});
            s.distance(bed, raft, 3, {range: [0, Math.hypot(x - 58, 3) + 0.4]}); // moored
        }

        const pad = s.box(1.4, 0.3, {x: 75.1, y: 1.15}, {isStatic: true, sensor: true, material: EARTH, art: 'pad'});
        const belt = s.box(5, 0.24, {x: 80.5, y: 7.12}, {isStatic: true, material: EARTH, art: 'belt'});
        belt.body.setSurfaceSpeed(-2.5);

        // A rope bridge: planks pinned end to end between the islands.
        const planks = 12, length = 10 / planks;
        let previous = islands[1], end = {x: 84, y: 6.9};
        for (let i = 0; i < planks; ++i) {
            const plank = s.box(length, 0.16, {x: 84 + length * (i + 0.5), y: 6.9}, {material: WOOD, category: 2, mask: ~2 >>> 0});
            plank.body.setAngularDamping(1.5);
            s.revolute(previous, plank, end, {x: -length / 2, y: 0});
            previous = plank;
            end = {x: length / 2, y: 0};
        }
        s.revolute(previous, islands[2], end, {x: 94, y: 6.9});

        const crane = s.anchor({x: 103, y: 12});
        const weight = s.ball(0.75, {x: 99.4, y: 9.8}, {material: IRON, art: 'weight'});
        s.distance(crane, weight, Math.hypot(3.6, 2.2));

        const plunger = s.box(0.7, 0.5, {x: 112, y: 2.25}, {isStatic: true, sensor: true, material: EARTH, art: 'plunger'});
        const barrels = [[116, 2.45], [116.8, 2.45]].map(([x, y]) => s.box(0.7, 0.9, {x, y}, {material: WOOD, art: 'barrel'}));
        for (let row = 0; row < 5; ++row) {
            for (let column = 0; column < 2; ++column) s.box(0.8, 0.8, {x: 118 + 0.82 * column, y: 2.4 + 0.81 * row}, {material: WOOD});
        }

        const coins = new Map();
        for (const [x, y] of COINS) {
            const coin = s.ball(0.32, {x, y}, {isStatic: true, sensor: true, material: EARTH, art: 'coin'});
            coins.set(coin.id, coin);
        }
        const flag = s.box(0.5, 3, {x: 125, y: 3.5}, {isStatic: true, sensor: true, material: EARTH, art: 'flag'});
        s.props.push({art: 'basin', x: 0, y: 0});
        CHECKPOINTS.slice(1).forEach(([x, y], i) => s.props.push({art: 'post', index: i + 1, x: x - 0.8, y}));

        // ---- the characters -------------------------------------------------

        const character = (settings, x, y, art) => {
            const all = {...physics.defaultCharacterSettings(), ...settings};
            const controller = s.own(physics.createCharacter(engine, {x, y}, all));
            const radius = all.width / 2;
            const record = s.adopt(controller.getBody(), {kind: 'capsule', halfLength: all.height / 2 - radius, radius,
                art, front: true, controller, settings: all, facing: 1, stride: 0});
            return record;
        };
        const goat = character(GOAT, 0, 0.6, 'goat');
        const beetles = [[41, 1, 37.5, 48.5], [70, 1, 68.5, 72]].map(([x, y, low, high]) =>
            Object.assign(character(BEETLE, x, y + 0.5, 'beetle'), {low, high}));

        const game = s.game = {
            goat, beetles, lift, water: s.water, plunger, weight,
            coins: 0, total: COINS.length, time: 0, checkpoint: 0, falls: 0, done: false, fuse: null, blown: 0, swimming: false,
        };

        const respawn = () => {
            const [x, y] = CHECKPOINTS[game.checkpoint];
            spark(goat.x, goat.y, 14, '#ffffff');
            goat.controller.teleport({x, y: y + 0.6});
            ++game.falls;
        };

        s.press = action => {
            if (action === 'jump') {
                if (game.swimming) goat.controller.setVelocity({x: goat.controller.getVelocity().x, y: 9});
                else goat.controller.jump();
            }
            if (action === 'drop') goat.controller.dropThrough();
        };
        s.release = action => { if (action === 'jump') goat.controller.releaseJump(); };
        // Ahead of the goat, and at the wall while it blows up.
        s.focus = () => ({x: goat.x + (game.fuse !== null && s.sceneTime < game.blown + 1.2 ? 5 : 2), y: Math.max(goat.y + 1.4, 1.8)});

        // ---- before each step: platforms, then characters ---------------------

        s.controllers.push((scene, time) => {
            const dt = s.fixedTimeStep;
            const next = liftAt(time + dt), at = lift.body.getPosition();
            lift.body.setVelocity({x: (next.x - at.x) / dt, y: (next.y - at.y) / dt});
            water.setSurface(s.water.at(time));

            const {controller} = goat;
            const below = s.water.at(time) - (goat.y - 0.1);
            const wet = goat.x > WATER.left && goat.x < WATER.right && below > (game.swimming ? -0.25 : 0);
            if (wet !== game.swimming) {
                game.swimming = wet;
                controller.setSettings({...goat.settings, walkSpeed: wet ? SWIM_SPEED : goat.settings.walkSpeed});
                if (wet) spark(goat.x, WATER.surface, 18, '#dff4fb', 4);
            }
            if (wet) {
                // The controller is moved by rules, not by forces, so it floats by one too.
                const v = controller.getVelocity();
                controller.setVelocity({x: v.x, y: v.y + (goat.settings.gravity + 30 * Math.max(-1, Math.min(below, 1)) - 5 * v.y) * dt});
            }
            controller.move(game.done ? 0 : s.input.throttle);
            controller.update(dt);

            for (const beetle of beetles) {
                if (beetle.beaten) continue;
                if (beetle.x > beetle.high) beetle.facing = -1;
                if (beetle.x < beetle.low) beetle.facing = 1;
                beetle.controller.move(beetle.facing);
                beetle.controller.update(dt);
            }
        });

        // ---- after each step: the rules ---------------------------------------

        s.onCollisionEvent(event => {
            if (event.phase !== physics.CollisionPhase.Begin) return;
            const other = event.bodyAId === goat.id ? event.bodyBId : event.bodyBId === goat.id ? event.bodyAId : null;
            if (other === null) return;
            const coin = coins.get(other);
            if (coin && !coin.taken) {
                coin.taken = true;
                ++game.coins;
                spark(coin.x, coin.y, 10, '#ffd75e', 2.5, 0.06);
            } else if (other === pad.id) {
                goat.controller.setVelocity({x: goat.controller.getVelocity().x, y: PAD_SPEED});
                pad.fired = s.sceneTime;
            } else if (other === plunger.id && game.fuse === null) {
                game.fuse = game.blown = s.sceneTime + FUSE;
                plunger.pressed = true;
            } else if (other === weight.id && event.approachSpeed > 1) {
                const side = Math.sign(goat.x - weight.x) || 1;
                goat.controller.setVelocity({x: 9 * side, y: 7});
            } else if (other === flag.id && !game.done) {
                game.done = true;
                for (let i = 0; i < 5; ++i) spark(124 + 0.5 * i, 5 + (i % 2), 16, ['#ffd75e', '#e2543f', '#49b8a8'][i % 3], 5, 0.09);
            }
        });

        s.afterStep.push(time => {
            const dt = s.fixedTimeStep, {controller} = goat;
            if (!game.done) game.time = time;
            for (const coin of coins.values()) {
                if (!coin.taken) continue;
                coins.delete(coin.id);
                s.removeBodyAt(s.bodies.indexOf(coin));
            }
            for (const r of [goat, ...beetles]) {
                if (r.beaten) continue;
                const v = r.controller.getVelocity(), p = r.body.getPosition();
                r.x = p.x; r.y = p.y;
                const grounded = r.controller.isGrounded(), n = grounded ? r.controller.getGroundNormal() : {x: 0, y: 1};
                if (r === goat && s.input.throttle !== 0) r.facing = Math.sign(s.input.throttle);
                r.grounded = grounded;
                r.rise = v.y;
                r.walking = Math.abs(r === goat ? s.input.throttle : 1);
                if (r.walking) r.stride += (game.swimming && r === goat ? 6 : 14) * dt;
                const lean = grounded ? Math.atan2(-n.x, n.y) : 0;
                r.lean = (r.lean || 0) + 0.25 * (lean - (r.lean || 0));
            }
            const landing = controller.getLandingSpeed();
            if (landing > 6) spark(goat.x, goat.y - 0.5, 8, '#e9dcc3', 0.2 * landing);
            goat.squash = Math.max(landing > 6 ? 1 : 0, (goat.squash || 0) - 6 * dt);

            for (const beetle of beetles) {
                if (beetle.beaten) continue;
                const dx = goat.x - beetle.x, dy = goat.y - beetle.y;
                if (Math.abs(dx) > 0.88 || Math.abs(dy) > 1) continue;
                if (dy > 0.55) {
                    // On its back. It goes, the goat bounces off.
                    beetle.beaten = true;
                    s.removeBodyAt(s.bodies.indexOf(beetle));
                    spark(beetle.x, beetle.y, 14, '#4f9f58', 4);
                    controller.setVelocity({x: controller.getVelocity().x, y: 10});
                } else respawn();
            }

            if (game.fuse !== null && game.fuse !== true && time >= game.fuse) {
                game.fuse = true;
                const center = {x: 116.4, y: 2.3};
                for (const barrel of barrels) s.removeBodyAt(s.bodies.indexOf(barrel));
                s.blast(center, 6, 6);
                const near = Math.hypot(goat.x - center.x, goat.y - center.y);
                if (near < 4) controller.setVelocity({x: -10, y: 8});
            }

            CHECKPOINTS.forEach(([x, y], i) => {
                if (i > game.checkpoint && goat.x > x - 0.8 && goat.y > y - 1) {
                    game.checkpoint = i;
                    spark(x - 0.8, y + 1.2, 10, '#49b8a8', 2.5);
                }
            });
            if (goat.y < PIT) respawn();

            for (const p of s.particles) {
                p.age += dt; p.vy -= 9 * dt;
                p.x += p.vx * dt; p.y += p.vy * dt;
            }
            s.particles = s.particles.filter(p => p.age < p.life);
        });
    }

    const SCENE = {
        name: 'Goat Run', game: true, open: true,
        description: 'A platform game on the character controller: hills, a lift, one-way decks, rafts, a springboard, a conveyor, a rope bridge and a wall to blow up.',
        controls: 'Left and Right run, Space jumps, Down drops through a deck',
        solverIterations: 12, build,
    };
    return {SCENE, ISLANDS, CHECKPOINTS, COINS, WATER};
});
