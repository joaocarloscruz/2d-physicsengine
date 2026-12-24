// Lab scenes for the web playground: experiments with a closed-form answer.
//
// Each lab builds an ordinary engine scene and attaches `scene.lab`:
//   title, formula   what is compared, in words and symbols
//   guides           polylines the theory predicts, drawn under the bodies
//   ghosts(t)        poses the theory predicts at time t, drawn as outlines
//   rows()           {name, unit, theory, measured} (measured is null until known)
//   validUntil       seconds after which the prediction no longer applies
// The theory never reads the simulation: it is computed from the initial
// conditions only. No DOM dependency; scenes.js installs the labs.
(function (root, factory) {
    if (typeof module === 'object' && module.exports) module.exports = factory();
    else root.PlaygroundLabs = factory();
})(typeof self !== 'undefined' ? self : this, function () {
    'use strict';

    const G = 9.81, FLOOR_TOP = -5;
    const ZERO = Object.freeze({x: 0, y: 0});
    // Bodies of one experiment pass through each other, so each is alone with
    // the ground. Category 4 ignores category 4.
    const SOLO = {category: 4, mask: (~4) >>> 0};
    const material = (density, restitution, staticFriction, dynamicFriction = staticFriction) =>
        ({density, restitution, staticFriction, dynamicFriction});

    // ---- closed forms ---------------------------------------------------------

    // Arithmetic-geometric mean; converges quadratically.
    function agm(a, b) {
        for (let i = 0; i < 40 && Math.abs(a - b) > 1e-15 * a; ++i) [a, b] = [(a + b) / 2, Math.sqrt(a * b)];
        return a;
    }

    // Period of a point pendulum of any amplitude (radians): 4 sqrt(L/g) K(sin(A/2)).
    const pendulumPeriod = (length, amplitude, g = G) =>
        2 * Math.PI * Math.sqrt(length / g) / agm(1, Math.cos(amplitude / 2));

    // Jacobi sn(u, k) by descending Landen steps.
    function jacobiSn(u, k) {
        const a = [1], c = [k];
        let b = Math.sqrt(1 - k * k);
        while (c[c.length - 1] > 1e-15 && a.length < 30) {
            const last = a[a.length - 1];
            a.push((last + b) / 2);
            c.push((last - b) / 2);
            b = Math.sqrt(last * b);
        }
        let phi = 2 ** (a.length - 1) * a[a.length - 1] * u;
        for (let n = a.length - 1; n > 0; --n) phi = (phi + Math.asin(c[n] / a[n] * Math.sin(phi))) / 2;
        return Math.sin(phi);
    }

    // Angle at time t of a pendulum released at rest from `amplitude`.
    function pendulumAngle(length, amplitude, t, g = G) {
        const k = Math.sin(amplitude / 2);
        const quarter = Math.PI / (2 * agm(1, Math.cos(amplitude / 2)));
        return 2 * Math.asin(k * jacobiSn(Math.sqrt(g / length) * t + quarter, k));
    }

    // Displacement from equilibrium of a damped oscillator released at rest from x0.
    function oscillator(x0, omega, zeta, t) {
        const decay = Math.exp(-zeta * omega * t);
        if (zeta < 1) {
            const damped = omega * Math.sqrt(1 - zeta * zeta);
            return x0 * decay * (Math.cos(damped * t) + zeta * omega / damped * Math.sin(damped * t));
        }
        if (zeta === 1) return x0 * decay * (1 + omega * t);
        const s = omega * Math.sqrt(zeta * zeta - 1);
        return x0 * decay * (Math.cosh(s * t) + zeta * omega / s * Math.sinh(s * t));
    }

    // Parameter a of the catenary y = a cosh(x/a) with this span and length.
    function catenaryParameter(span, length) {
        // sinh(z)/z = length/span is monotonic in z = span / 2a.
        let low = 1e-9, high = 50;
        for (let i = 0; i < 200; ++i) {
            const z = (low + high) / 2;
            if (Math.sinh(z) / z < length / span) low = z; else high = z;
        }
        return span / (low + high);
    }

    // Speeds after a head-on collision with restitution e.
    function collide(m1, v1, m2, v2, e) {
        const mean = (m1 * v1 + m2 * v2) / (m1 + m2), closing = v1 - v2;
        return [mean - e * m2 * closing / (m1 + m2), mean + e * m1 * closing / (m1 + m2)];
    }

    const curve = (from, to, count, point) =>
        Array.from({length: count + 1}, (_, i) => point(from + (to - from) * i / count));

    // ---- experiments ----------------------------------------------------------

    function buildProjectiles(s) {
        s.arena();
        const speed = 12, radius = 0.3, start = {x: -8.4, y: FLOOR_TOP + radius};
        const shots = [30, 45, 60].map(degrees => {
            const angle = degrees * Math.PI / 180;
            const vx = speed * Math.cos(angle), vy = speed * Math.sin(angle);
            const record = s.ball(radius, start, {material: material(1, 0, 0.5), ...SOLO});
            record.body.setVelocity({x: vx, y: vy});
            const flight = 2 * vy / G;
            return {degrees, record, flight, apex: vy * vy / (2 * G), highest: 0,
                at: t => ({x: start.x + vx * t, y: start.y + vy * t - G * t * t / 2})};
        });
        let worst = 0;
        s.afterStep.push(t => {
            for (const shot of shots) {
                const p = shot.record.body.getPosition();
                shot.highest = Math.max(shot.highest, p.y - start.y);
                if (t > shot.flight - 0.02) continue;
                const q = shot.at(t);
                worst = Math.max(worst, Math.hypot(p.x - q.x, p.y - q.y));
                shot.passed = t > shot.flight / 2 + 0.02;
            }
        });
        s.lab = {
            title: 'Three shots at 12 m/s',
            formula: 'y = x tan \u03b8 \u2212 g x\u00b2 / (2 v\u00b2 cos\u00b2 \u03b8)',
            math: '<mi>y</mi><mo>=</mo><mi>x</mi><mi>tan</mi><mspace width="0.17em"/><mi>θ</mi><mo>−</mo><mfrac><mrow><mi>g</mi><msup><mi>x</mi><mn>2</mn></msup></mrow><mrow><mn>2</mn><msup><mi>v</mi><mn>2</mn></msup><msup><mi>cos</mi><mspace width="0.17em"/><mn>2</mn></msup><mi>θ</mi></mrow></mfrac>',
            note: '30\u00b0 and 60\u00b0 land on the same spot. The dashed parabolas are drawn before anything moves.',
            validUntil: Math.max(...shots.map(shot => shot.flight)),
            guides: shots.map(shot => curve(0, shot.flight, 60, shot.at)),
            ghosts: t => shots.filter(shot => t < shot.flight).map(shot => ({record: shot.record, ...shot.at(t), a: 0})),
            rows: () => [
                ...shots.map(shot => ({name: `Peak at ${shot.degrees}\u00b0`, unit: 'm', theory: shot.apex,
                    measured: shot.passed ? shot.highest : null})),
                {name: 'Furthest off the curve', unit: 'm', theory: 0, measured: worst},
            ],
        };
    }

    function buildPendulums(s) {
        s.arena();
        const length = 2.6;
        const swings = [20, 80, 140].map((degrees, i) => {
            const amplitude = degrees * Math.PI / 180;
            const pivot = {x: -6.2 + 6.2 * i, y: 0.6};
            const at = angle => ({x: pivot.x + length * Math.sin(angle), y: pivot.y - length * Math.cos(angle)});
            const record = s.ball(0.4, at(amplitude), {material: material(2, 0.1, 0.4), ...SOLO});
            s.distance(s.anchor(pivot), record, length);
            return {degrees, record, amplitude, at, period: pendulumPeriod(length, amplitude),
                before: length * Math.sin(amplitude), first: null, last: null, half: 0};
        });
        s.afterStep.push(t => {
            for (const [i, swing] of swings.entries()) {
                const x = swing.record.body.getPosition().x - (-6.2 + 6.2 * i);
                if (x * swing.before < 0) { // crossed the bottom: interpolate the instant
                    const when = t - s.fixedTimeStep * Math.abs(x) / (Math.abs(x) + Math.abs(swing.before));
                    if (swing.first === null) swing.first = when;
                    else { swing.last = when; ++swing.half; }
                }
                if (x !== 0) swing.before = x;
            }
        });
        s.lab = {
            title: 'The period grows with the swing',
            formula: 'T = 2\u03c0 \u221a(L/g) / agm(1, cos \u03b8\u2080/2)',
            math: '<mi>T</mi><mo>=</mo><mfrac><mrow><mn>2</mn><mi>π</mi><msqrt><mi>L</mi><mo>/</mo><mi>g</mi></msqrt></mrow><mrow><mi>agm</mi><mo>(</mo><mn>1</mn><mo>,</mo><mi>cos</mi><mspace width="0.17em"/><mfrac><msub><mi>θ</mi><mn>0</mn></msub><mn>2</mn></mfrac><mo>)</mo></mrow></mfrac>',
            note: 'The schoolbook 2\u03c0\u221a(L/g) gives ' + (2 * Math.PI * Math.sqrt(length / G)).toFixed(3) +
                ' s for all three. The full solution is an elliptic integral.',
            validUntil: Infinity,
            guides: swings.map(swing => curve(-swing.amplitude, swing.amplitude, 60, swing.at)),
            ghosts: t => swings.map(swing => ({record: swing.record,
                ...swing.at(pendulumAngle(length, swing.amplitude, t)), a: 0})),
            rows: () => swings.map(swing => ({name: `Period from ${swing.degrees}\u00b0`, unit: 's', theory: swing.period,
                measured: swing.half ? 2 * (swing.last - swing.first) / swing.half : null})),
        };
    }

    function buildSlopes(s) {
        s.arena();
        const angle = 10 * Math.PI / 180, length = 17, thickness = 0.2;
        const along = {x: Math.cos(angle), y: -Math.sin(angle)}, normal = {x: Math.sin(angle), y: Math.cos(angle)};
        const lanes = [
            {name: 'Slides, no friction', mu: 0, accel: G * Math.sin(angle)},
            {name: 'Ball, rolling', mu: 0.6, ball: true, accel: G * Math.sin(angle) / 1.5},
            {name: 'Slides, \u03bc = 0.1', mu: 0.1, accel: G * (Math.sin(angle) - 0.1 * Math.cos(angle))},
            {name: 'Holds, \u03bc = 0.3', mu: 0.3, accel: 0},
        ].map((lane, i) => {
            const middle = {x: -0.5, y: 4 - 2.4 * i}, half = 0.35, travel = length - 2.2;
            const grip = material(1, 0, lane.mu);
            s.box(length, thickness, middle, {material: grip, isStatic: true, angle: -angle});
            const start = {
                x: middle.x - along.x * (length / 2 - 1) + normal.x * (thickness / 2 + half),
                y: middle.y - along.y * (length / 2 - 1) + normal.y * (thickness / 2 + half),
            };
            const record = lane.ball ? s.ball(half, start, {material: grip})
                : s.box(1.1, 2 * half, start, {material: grip, angle: -angle});
            const distance = t => lane.accel * t * t / 2;
            return {...lane, record, start, travel, half, distance, measured: null,
                until: lane.accel > 0 ? Math.sqrt(2 * travel / lane.accel) : Infinity};
        });
        s.afterStep.push(t => {
            for (const lane of lanes) {
                if (t < 0.5 || t > lane.until) continue;
                const p = lane.record.body.getPosition();
                const moved = (p.x - lane.start.x) * along.x + (p.y - lane.start.y) * along.y;
                lane.measured = 2 * moved / (t * t);
            }
        });
        s.lab = {
            title: 'A race down four 10\u00b0 slopes',
            formula: 'a = g (sin \u03b8 \u2212 \u03bc cos \u03b8),  rolling: \u2154 g sin \u03b8',
            math: '<mtable columnalign="left" displaystyle="true"><mtr><mtd><mi>a</mi><mo>=</mo><mi>g</mi><mo>(</mo><mi>sin</mi><mspace width="0.17em"/><mi>θ</mi><mo>−</mo><mi>μ</mi><mspace width="0.17em"/><mi>cos</mi><mspace width="0.17em"/><mi>θ</mi><mo>)</mo></mtd></mtr><mtr><mtd><msub><mi>a</mi><mtext>roll</mtext></msub><mo>=</mo><mfrac><mn>2</mn><mn>3</mn></mfrac><mi>g</mi><mspace width="0.17em"/><mi>sin</mi><mspace width="0.17em"/><mi>θ</mi></mtd></mtr></mtable>',
            note: 'The ball loses to the frictionless block because a third of its energy goes into spin.',
            validUntil: Math.max(...lanes.filter(lane => lane.accel > 0).map(lane => lane.until)),
            guides: [],
            ghosts: t => lanes.filter(lane => t < lane.until).map(lane => {
                const d = lane.distance(t);
                return {record: lane.record, x: lane.start.x + along.x * d, y: lane.start.y + along.y * d,
                    a: lane.ball ? -d / lane.half : -angle};
            }),
            rows: () => lanes.map(lane => ({name: lane.name, unit: 'm/s\u00b2', theory: lane.accel, measured: lane.measured})),
        };
    }

    function buildCollisions(s) {
        s.arena();
        const speed = 4, height = 0.9, big = 1.8, small = 0.9, thickness = 0.3;
        const lanes = [1, 0.5, 0].map((e, i) => {
            const top = 3.6 - 4.2 * i;
            const slick = material(1, e, 0);
            s.box(20, thickness, {x: 0, y: top - thickness / 2}, {material: material(1, 0, 0), isStatic: true});
            const y = top + height / 2, x1 = -8.4, x2 = -2;
            const a = s.box(big, height, {x: x1, y}, {material: slick});
            const b = s.box(small, height, {x: x2, y}, {material: slick});
            a.body.setVelocity({x: speed, y: 0});
            const hit = (x2 - x1 - (big + small) / 2) / speed;
            const [v1, v2] = collide(big, speed, small, 0, e); // same density and height
            // Until the light glider reaches the wall at x = 10.
            const until = hit + (10 - small / 2 - x2) / v2;
            return {e, a, b, hit, v1, v2, until, y, x1, x2, measured: [null, null]};
        });
        s.afterStep.push(t => {
            for (const lane of lanes) {
                if (t > lane.hit + 0.1 && t < lane.until - 0.05) {
                    lane.measured = [lane.a.body.getVelocity().x, lane.b.body.getVelocity().x];
                }
            }
        });
        s.lab = {
            title: 'A 2 : 1 collision, from elastic to dead',
            formula: 'm\u2081v\u2081 + m\u2082v\u2082 is kept,  v\u2082\u2032 \u2212 v\u2081\u2032 = e v\u2081',
            math: '<mtable columnalign="left" displaystyle="true"><mtr><mtd><msub><mi>m</mi><mn>1</mn></msub><msub><mi>v</mi><mn>1</mn></msub><mo>=</mo><msub><mi>m</mi><mn>1</mn></msub><msubsup><mi>v</mi><mn>1</mn><mo>′</mo></msubsup><mo>+</mo><msub><mi>m</mi><mn>2</mn></msub><msubsup><mi>v</mi><mn>2</mn><mo>′</mo></msubsup></mtd></mtr><mtr><mtd><msubsup><mi>v</mi><mn>2</mn><mo>′</mo></msubsup><mo>−</mo><msubsup><mi>v</mi><mn>1</mn><mo>′</mo></msubsup><mo>=</mo><mi>e</mi><msub><mi>v</mi><mn>1</mn></msub></mtd></mtr></mtable>',
            note: 'Frictionless gliders with restitution 1, 0.5 and 0 from top to bottom.',
            validUntil: Math.max(...lanes.map(lane => lane.until)),
            guides: [],
            ghosts: t => lanes.filter(lane => t < lane.until).flatMap(lane => {
                const after = Math.max(t - lane.hit, 0), before = Math.min(t, lane.hit);
                return [
                    {record: lane.a, x: lane.x1 + speed * before + lane.v1 * after, y: lane.y, a: 0},
                    {record: lane.b, x: lane.x2 + lane.v2 * after, y: lane.y, a: 0},
                ];
            }),
            rows: () => lanes.flatMap(lane => [
                {name: `Heavy after, e = ${lane.e}`, unit: 'm/s', theory: lane.v1, measured: lane.measured[0]},
                {name: `Light after, e = ${lane.e}`, unit: 'm/s', theory: lane.v2, measured: lane.measured[1]},
            ]),
        };
    }

    function buildSprings(s) {
        s.arena();
        const frequency = 0.5, omega = 2 * Math.PI * frequency, rest = 2.4, top = 6.2, pull = 1.6;
        const sag = G / (omega * omega), middle = top - rest - sag, look = 1.8;
        const springs = [0, 0.1, 1].map((zeta, i) => {
            const x = -6 + 6 * i;
            const record = s.box(1.1, 1.1, {x, y: middle - pull}, {material: material(2, 0.1, 0.4)});
            s.distance(s.anchor({x, y: top}), record, rest, {spring: [frequency, zeta]});
            return {zeta, x, record, at: t => middle - oscillator(pull, omega, zeta, t), worst: 0};
        });
        const offsets = springs.map(() => null);
        s.afterStep.push(t => {
            springs.forEach((spring, i) => {
                const y = spring.record.body.getPosition().y;
                spring.worst = Math.max(spring.worst, Math.abs(y - spring.at(t)));
                if (Math.abs(t - look) < s.fixedTimeStep / 2) offsets[i] = middle - y;
            });
        });
        s.lab = {
            title: 'Free, damped and critical springs',
            formula: 'x\u2033 + 2\u03b6\u03c9 x\u2032 + \u03c9\u00b2 x = 0',
            math: '<mover><mi>x</mi><mo>¨</mo></mover><mo>+</mo><mn>2</mn><mi>ζ</mi><mi>ω</mi><mover><mi>x</mi><mo>˙</mo></mover><mo>+</mo><msup><mi>ω</mi><mn>2</mn></msup><mi>x</mi><mo>=</mo><mn>0</mn>',
            note: 'All three springs are 0.5 Hz. Only the damping ratio \u03b6 differs: 0, 0.1 and 1.',
            validUntil: Infinity,
            guides: springs.map(spring => [{x: spring.x - 1.4, y: middle}, {x: spring.x + 1.4, y: middle}]),
            ghosts: t => springs.map(spring => ({record: spring.record, x: spring.x, y: spring.at(t), a: 0})),
            rows: () => [
                ...springs.map((spring, i) => ({name: `Offset at ${look} s, \u03b6 = ${spring.zeta}`, unit: 'm',
                    theory: oscillator(pull, omega, spring.zeta, look), measured: offsets[i]})),
                {name: 'Furthest off, any spring', unit: 'm', theory: 0, measured: Math.max(...springs.map(x => x.worst))},
            ],
        };
    }

    function buildCatenary(s) {
        s.arena();
        const links = 24, link = 0.7, radius = 0.1, half = 6, y0 = 5.6;
        const length = links * link, a = catenaryParameter(2 * half, length);
        const lowest = y0 - a * (Math.cosh(half / a) - 1);
        const height = x => lowest + a * (Math.cosh(x / a) - 1);
        // Hung as a V, which is not an equilibrium, and left to settle in light drag.
        const depth = Math.sqrt((length / 2) ** 2 - half * half), side = length / 2;
        const chain = [];
        let previous = s.anchor({x: -half, y: y0}), previousTip = ZERO;
        for (let i = 0; i < links; ++i) {
            const along = (i + 0.5) * link, down = along < side;
            const d = down ? along / side : (length - along) / side;
            const record = s.capsule(link / 2 - radius / 2, radius,
                {x: (down ? -1 : 1) * half * (1 - d), y: y0 - depth * d},
                {material: material(4, 0.1, 0.4), ...SOLO, angle: (down ? -1 : 1) * Math.atan2(depth, half)});
            s.revolute(previous, record, previousTip, {x: -link / 2, y: 0});
            chain.push(record);
            previous = record;
            previousTip = {x: link / 2, y: 0};
        }
        s.revolute(previous, s.anchor({x: half, y: y0}), previousTip, ZERO);
        const drag = 1.2; // 1/s
        s.controllers.push(() => {
            for (const {body} of chain) {
                const v = body.getVelocity(), m = body.getMass();
                body.applyForce({x: -drag * m * v.x, y: -drag * m * v.y});
            }
        });
        let gap = null, low = null;
        s.afterStep.push(() => {
            gap = 0; low = Infinity;
            for (const {joint} of s.joints) {
                const p = joint.getAnchorA();
                gap = Math.max(gap, Math.abs(p.y - height(p.x)));
                low = Math.min(low, p.y);
            }
        });
        s.lab = {
            title: 'A hanging chain finds the catenary',
            formula: 'y = a cosh(x/a),  2a sinh(d/2a) = L',
            math: '<mtable columnalign="left" displaystyle="true"><mtr><mtd><mi>y</mi><mo>=</mo><mi>a</mi><mspace width="0.17em"/><mi>cosh</mi><mspace width="0.17em"/><mfrac><mi>x</mi><mi>a</mi></mfrac></mtd></mtr><mtr><mtd><mi>L</mi><mo>=</mo><mn>2</mn><mi>a</mi><mspace width="0.17em"/><mi>sinh</mi><mspace width="0.17em"/><mfrac><mi>d</mi><mrow><mn>2</mn><mi>a</mi></mrow></mfrac></mtd></mtr></mtable>',
            note: 'It starts as a V and settles in light drag. Drag it around: it comes back to the same curve.',
            validUntil: Infinity,
            settles: true, // the prediction is the final shape, whatever happens before
            guides: [curve(-half, half, 80, x => ({x, y: height(x)}))],
            ghosts: () => [],
            rows: () => [
                {name: 'Lowest point', unit: 'm', theory: lowest - FLOOR_TOP, measured: low === null ? null : low - FLOOR_TOP},
                {name: 'Furthest off the curve', unit: 'm', theory: 0, measured: gap},
            ],
        };
    }

    const LABS = [
        {name: 'Projectiles', description: 'Three shots against the exact parabola.', solverIterations: 10, build: buildProjectiles},
        {name: 'Pendulums', description: 'Small and huge swings against the elliptic integral.', solverIterations: 10, build: buildPendulums},
        {name: 'Slopes', description: 'Sliding, rolling and sticking against Coulomb friction.', solverIterations: 10, build: buildSlopes},
        {name: 'Collisions', description: 'Momentum and restitution on frictionless tracks.', solverIterations: 10, build: buildCollisions},
        {name: 'Springs', description: 'Undamped, damped and critically damped oscillators.', solverIterations: 10, build: buildSprings},
        {name: 'Catenary', description: 'A 24-link chain against the cosh curve.', solverIterations: 60, build: buildCatenary},
    ].map(lab => ({...lab, lab: true}));

    return {LABS, agm, pendulumPeriod, pendulumAngle, oscillator, catenaryParameter, collide};
});
