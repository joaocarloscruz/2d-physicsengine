// A small platform game to change into your own. Arrows or A/D run, Space jumps.
// Everything is in metres, and y points up.
import createPhysicsEngine from '2d-physicsengine';

const physics = await createPhysicsEngine();
const engine = new physics.Engine();
physics.addGravity(engine, {x: 0, y: -9.81});
engine.enableCollisionEvents(true);

// --- The level: change these numbers first

const GROUND = [
    [[-40, 9], [-12, 9], [-12, 0], [3, 0], [8, 1.6], [13, 0.4], [19, 0.4]],
    [[28, 0.4], [36, 0.4], [41, 2.4], [48, 2.4], [48, 11], [80, 11]],
];
const CRATES = [[14.5, 1], [15.6, 1], [15, 2.1], [31, 1], [31, 2.1], [31, 3.2]];
const COINS = [[5.5, 3], [10.5, 3], [15, 5], [23.5, 4.2], [33.5, 3], [44, 4]];
const LIFT = {from: 20.6, to: 26.4, y: 0.2, width: 2.6, height: 0.4, speed: 2};
const START = {x: -4, y: 1.2};
const FALL = -8; // lower than this is a fall

// --- Bodies. Each one keeps its look next to it, for draw()

const earth = {density: 1, restitution: 0, staticFriction: 0.8, dynamicFriction: 0.6};
const things = new Map(); // body id -> {body, kind, ...}

function add(shape, kind, x, y, {isStatic = false, ...look} = {}) {
    const body = physics.createRigidBody(shape, earth, {x, y}, isStatic);
    shape.delete(); // the body keeps its own
    engine.addBody(body);
    const thing = {body, kind, ...look};
    things.set(body.getId(), thing);
    return thing;
}

function remove(thing) {
    things.delete(thing.body.getId());
    engine.removeBody(thing.body);
    thing.body.delete();
}

for (const points of GROUND) {
    const line = new physics.PointList();
    for (const [x, y] of points) line.add({x, y});
    add(physics.createTerrain(line, 2, false), 'ground', 0, 0, {isStatic: true, points});
    line.delete();
}
for (const [x, y] of CRATES) add(physics.Polygon.makeBox(1, 1), 'crate', x, y, {width: 1, height: 1});
for (const [x, y] of COINS) add(new physics.Circle(0.35), 'coin', x, y, {isStatic: true}).body.setSensor(true);

const lift = add(physics.Polygon.makeBox(LIFT.width, LIFT.height), 'lift', LIFT.from, LIFT.y, {...LIFT, isStatic: true}).body;
lift.setKinematic(true);
lift.setVelocity({x: LIFT.speed, y: 0});

const player = physics.createCharacter(engine, START, {...physics.defaultCharacterSettings(), jumpHeight: 2.4});
const playerBody = player.getBody();
const {width: WIDTH, height: HEIGHT} = player.getSettings();

// --- Input

const held = new Set();
const JUMP = ['Space', 'ArrowUp', 'KeyW'];
addEventListener('keydown', event => {
    if (JUMP.includes(event.code)) { event.preventDefault(); if (!event.repeat) player.jump(); }
    held.add(event.code);
});
addEventListener('keyup', event => { held.delete(event.code); if (JUMP.includes(event.code)) player.releaseJump(); });
addEventListener('blur', () => held.clear());
let facing = 1;
const direction = () => (held.has('ArrowRight') || held.has('KeyD') ? 1 : 0) - (held.has('ArrowLeft') || held.has('KeyA') ? 1 : 0);

// --- Rules

let coins = 0, falls = 0;

function beforeStep(dt) {
    const x = lift.getPosition().x;
    if (x > LIFT.to) lift.setVelocity({x: -LIFT.speed, y: 0});
    if (x < LIFT.from) lift.setVelocity({x: LIFT.speed, y: 0});
    facing = direction() || facing;
    player.move(direction());
    player.update(dt);
}

function afterSteps() {
    const events = engine.takeCollisionEvents();
    for (let i = 0; i < events.size(); ++i) {
        const {phase, bodyAId, bodyBId} = events.getEvent(i);
        if (phase !== physics.CollisionPhase.Begin) continue;
        const other = bodyAId === playerBody.getId() ? bodyBId : bodyBId === playerBody.getId() ? bodyAId : null;
        const thing = things.get(other);
        if (thing?.kind === 'coin') { remove(thing); ++coins; }
    }
    events.delete();
    if (player.getPosition().y < FALL) { player.teleport(START); ++falls; }
    document.getElementById('hud').textContent = coins === COINS.length
        ? `All ${coins} coins, with ${falls} ${falls === 1 ? 'fall' : 'falls'}. Now make it yours: open game.js.`
        : `${coins} of ${COINS.length} coins`;
}

// --- Drawing: alpha is how far we are between the last step and the next

const canvas = document.getElementById('view'), pen = canvas.getContext('2d');
const COLOURS = {ground: '#5b3a4f', grass: '#8fae4b', crate: '#c9743c', edge: '#7d3f24', lift: '#3f6f7a', coin: '#ffe27a', player: '#2b2140', eye: '#fff'};
const camera = {x: START.x + 1.5, y: START.y + 3};

function draw(alpha, seconds) {
    const ratio = devicePixelRatio, width = innerWidth, height = innerHeight;
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
        canvas.width = Math.round(width * ratio); canvas.height = Math.round(height * ratio);
    }
    const at = playerBody.getInterpolatedPosition(alpha), follow = 1 - Math.exp(-5 * seconds);
    camera.x += (at.x + 1.5 - camera.x) * follow; camera.y += (at.y + 3 - camera.y) * follow;
    const scale = Math.max(width / 26, height / 15);

    const sky = pen.createLinearGradient(0, 0, 0, canvas.height);
    sky.addColorStop(0, '#f08a6b'); sky.addColorStop(1, '#fbdba0');
    pen.setTransform(1, 0, 0, 1, 0, 0);
    pen.fillStyle = sky; pen.fillRect(0, 0, canvas.width, canvas.height);
    hills(0.15, '#e39a7c', 3.4, scale * ratio); hills(0.35, '#b96f6c', 1.2, scale * ratio);
    // From here on: metres, y up.
    pen.setTransform(scale * ratio, 0, 0, -scale * ratio, (width / 2 - camera.x * scale) * ratio, (height / 2 + camera.y * scale) * ratio);

    for (const {body, kind, points, width: w, height: h} of things.values()) {
        const {x, y} = body.getInterpolatedPosition(alpha);
        pen.save(); pen.translate(x, y); pen.rotate(body.getInterpolatedOrientation(alpha));
        if (kind === 'ground') {
            const land = new Path2D();
            for (const point of points) land.lineTo(...point);
            const grass = new Path2D(land);
            land.lineTo(points.at(-1)[0], -40); land.lineTo(points[0][0], -40);
            pen.fillStyle = COLOURS.ground; pen.fill(land);
            pen.clip(land); // so that the grass ends at the surface
            pen.lineWidth = 0.6; pen.strokeStyle = COLOURS.grass; pen.stroke(grass);
        } else if (kind === 'coin') {
            pen.scale(Math.cos(performance.now() / 300 + x), 1);
            pen.beginPath(); pen.arc(0, 0, 0.35, 0, 7); pen.fillStyle = COLOURS.coin; pen.fill();
        } else {
            pen.fillStyle = COLOURS[kind]; pen.fillRect(-w / 2, -h / 2, w, h);
            if (kind === 'crate') { pen.lineWidth = 0.1; pen.strokeStyle = COLOURS.edge; pen.strokeRect(-w / 2 + 0.05, -h / 2 + 0.05, w - 0.1, h - 0.1); }
        }
        pen.restore();
    }
    pen.fillStyle = COLOURS.player;
    pen.beginPath(); pen.roundRect(at.x - WIDTH / 2, at.y - HEIGHT / 2, WIDTH, HEIGHT, WIDTH / 2); pen.fill();
    pen.fillStyle = COLOURS.eye;
    pen.beginPath(); pen.arc(at.x + 0.15 * facing, at.y + HEIGHT / 4, 0.09, 0, 7); pen.fill();
}

// A row of far hills that moves slower than the level.
function hills(depth, colour, lift, scale) {
    pen.beginPath(); pen.moveTo(0, canvas.height);
    for (let x = 0; x <= canvas.width + 8; x += 8) {
        const metres = x / scale + camera.x * depth;
        pen.lineTo(x, canvas.height / 2 - (lift - camera.y * depth + Math.sin(metres * 0.35) * 1.3 + Math.sin(metres * 0.83 + depth * 9) * 0.6) * scale);
    }
    pen.lineTo(canvas.width, canvas.height); pen.fillStyle = colour; pen.fill();
}

// --- The loop: steps of one fixed length, however fast the screen is

const dt = engine.getSimulationConfig().fixedTimeStep;
let last = performance.now(), owed = 0;

requestAnimationFrame(function frame(now) {
    const seconds = Math.min(Math.max(now - last, 0) / 1000, 0.1);
    last = now;
    for (owed += seconds; owed >= dt; owed -= dt) { beforeStep(dt); engine.stepFixed(); }
    afterSteps();
    draw(owed / dt, seconds);
    requestAnimationFrame(frame);
});
