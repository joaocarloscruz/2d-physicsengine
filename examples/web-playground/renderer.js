// Canvas renderer for the web playground. It draws a scene as objects on a
// lit workbench: timber boxes, lacquered balls, steel beams, coil springs.
// One light, from the upper left, shades everything, so highlights stay put
// while bodies turn. The page and the scene thumbnails share this code.
(function (root) {
    'use strict';

    const {renderPose, anchorPoint} = root.PlaygroundScenes;
    const Art = root.PlaygroundGameArt;
    const LIGHT = {x: -0.5, y: 0.866};           // toward the light, y up
    const SHADOW = {x: 0.13, y: -0.17};          // offset on the back wall, metres
    const SHADOW_SCALE = 0.2;                    // drawn small, so scaling up blurs it
    const TAU = 2 * Math.PI;
    const LACQUER = ['#d9463b', '#1f8f86', '#eeb03c', '#3b6fc4', '#e9e2d2', '#7a4fa3', '#e07b39', '#3f9b55'];
    const TIMBER = ['#c98f52', '#b97d45', '#d6a166', '#ad7140'];
    const DOMINO = ['#d9463b', '#e07b39', '#eeb03c', '#3f9b55', '#1f8f86', '#3b6fc4', '#7a4fa3'];

    const THEMES = {
        light: {wallTop: '#f3f7f5', wallBottom: '#c3d1cc', grid: 'rgba(28,58,52,.075)', gridStrong: 'rgba(28,58,52,.15)',
            ground: ['#66757b', '#48555b', '#323c41'], groundEdge: 'rgba(255,255,255,.5)', shadow: .3,
            guide: 'rgba(20,52,48,.6)', ghost: '#0b302c', ghostHalo: 'rgba(255,255,255,.85)', accent: '#0d8a7b'},
        dark: {wallTop: '#33423f', wallBottom: '#151d1c', grid: 'rgba(214,240,232,.045)', gridStrong: 'rgba(214,240,232,.09)',
            ground: ['#4c585d', '#313a3e', '#1b2124'], groundEdge: 'rgba(255,255,255,.22)', shadow: .5,
            guide: 'rgba(222,244,238,.55)', ghost: '#ffffff', ghostHalo: 'rgba(8,20,18,.6)', accent: '#49d3bd'},
    };

    // Tileable wood grain, made once: long wavy streaks along x.
    function makeGrain() {
        const tile = document.createElement('canvas');
        tile.width = 256; tile.height = 128;
        const g = tile.getContext('2d');
        let seed = 7;
        const random = () => (seed = seed * 16807 % 2147483647) / 2147483647;
        for (let i = 0; i < 70; ++i) {
            const y = random() * 128, wave = 1 + 3 * random(), phase = random() * TAU;
            g.strokeStyle = random() < 0.6 ? `rgba(70,32,8,${0.08 + 0.2 * random()})` : `rgba(255,225,180,${0.06 + 0.14 * random()})`;
            g.lineWidth = 0.5 + 1.8 * random();
            g.beginPath();
            for (let x = 0; x <= 256; x += 16) g.lineTo(x, y + wave * Math.sin(x / 256 * TAU + phase));
            g.stroke();
        }
        return tile;
    }

    function roundedRect(ctx, x, y, w, h, r) {
        ctx.beginPath();
        ctx.roundRect(x, y, w, h, Math.min(r, w / 2, h / 2));
    }

    function shapePath(ctx, r, grow = 0) {
        ctx.beginPath();
        if (r.kind === 'compound') {
            for (const [x, y] of r.outline) ctx.lineTo(x, y);
            ctx.closePath();
        } else if (r.kind === 'circle') ctx.arc(0, 0, r.radius + grow, 0, TAU);
        else if (r.kind === 'box') ctx.roundRect(-r.width / 2 - grow, -r.height / 2 - grow, r.width + 2 * grow, r.height + 2 * grow,
            Math.min(0.045, r.width / 5, r.height / 5) + grow);
        else ctx.roundRect(-r.halfLength - r.radius - grow, -r.radius - grow, 2 * (r.halfLength + r.radius + grow), 2 * (r.radius + grow), r.radius + grow);
    }

    // What each body looks like, decided once per scene from how it is used.
    function assignLooks(scene) {
        const wheels = new Set(), linked = new Set(), hung = new Set();
        for (const j of scene.joints) {
            if (j.kind === 'wheel') wheels.add(j.b);
            if (j.kind === 'distance' || j.kind === 'rope') { hung.add(j.a); hung.add(j.b); }
            if (j.kind === 'revolute') { linked.add(j.a); linked.add(j.b); }
        }
        let index = scene.lookCount || 0;
        for (const r of scene.bodies) {
            if (r.look) continue;
            const i = index++;
            if (r.art) r.look = {type: r.art};
            else if (r.kind === 'compound') r.look = {type: 'carved', color: TIMBER[i % TIMBER.length]};
            else if (r.isStatic) r.look = {type: r.ghost ? 'mount' : r.peg ? 'pin' : 'steel'};
            else if (r.kind === 'circle') r.look = wheels.has(r) ? {type: 'tyre'} : r.radius > 1.1 ? {type: 'drum'}
                : {type: 'ball', color: LACQUER[i % LACQUER.length], striped: i % 3 !== 0, plain: hung.has(r)};
            else if (r.kind === 'capsule') r.look = {type: 'pill', color: linked.has(r) ? '#97a4a9' : LACQUER[i % LACQUER.length], plain: linked.has(r)};
            else {
                const thin = Math.min(r.width, r.height), long = Math.max(r.width, r.height);
                r.look = thin < 0.3 && r.height > r.width ? {type: 'domino', color: DOMINO[i % DOMINO.length]}
                    : long > 2.4 * thin ? {type: 'plank', color: TIMBER[i % TIMBER.length]}
                        : {type: 'crate', color: TIMBER[(i * 7) % TIMBER.length]};
            }
        }
        scene.lookCount = index;
    }

    function createRenderer() {
        let theme = THEMES.light;
        const grain = makeGrain();
        const shadowLayer = document.createElement('canvas');
        let ctx, view, alpha, zoom, scene;

        const toScreen = p => ({x: view.width / 2 + (p.x - view.x) * zoom, y: view.height / 2 - (p.y - view.y) * zoom});

        // Runs `paint` in the body's frame, in metres with y up. `light` is the
        // direction toward the light in that frame.
        function inFrame(target, pose, paint) {
            const at = toScreen(pose), c = Math.cos(pose.a), s = Math.sin(pose.a);
            target.save();
            target.translate(at.x, at.y);
            target.scale(zoom, -zoom);
            target.rotate(pose.a);
            paint({x: LIGHT.x * c + LIGHT.y * s, y: -LIGHT.x * s + LIGHT.y * c}, 1 / zoom);
            target.restore();
        }

        function shade(light, reach, bright, dark) {
            const g = ctx.createLinearGradient(light.x * reach, light.y * reach, -light.x * reach, -light.y * reach);
            g.addColorStop(0, `rgba(255,250,238,${bright})`);
            g.addColorStop(0.5, 'rgba(255,250,238,0)');
            g.addColorStop(0.5, 'rgba(12,16,28,0)');
            g.addColorStop(1, `rgba(12,16,28,${dark})`);
            return g;
        }

        // Light and dark lips along the four edges of a box.
        function bevel(w, h, light, size) {
            const sides = [[0, 1, w, h], [1, 0, h, w], [0, -1, w, h], [-1, 0, h, w]];
            ctx.lineWidth = size;
            for (const [nx, ny, length, across] of sides) {
                const lit = nx * light.x + ny * light.y;
                ctx.strokeStyle = lit > 0 ? `rgba(255,248,230,${0.6 * lit})` : `rgba(20,10,4,${-0.42 * lit})`;
                const d = across / 2 - size / 2, half = length / 2 - size * 0.6;
                ctx.beginPath();
                ctx.moveTo(nx * d - ny * half, ny * d + nx * half);
                ctx.lineTo(nx * d + ny * half, ny * d - nx * half);
                ctx.stroke();
            }
        }

        function wood(r, light, pixel, crate) {
            const w = r.width, h = r.height, big = Math.min(w, h) * zoom;
            shapePath(ctx, r);
            ctx.fillStyle = r.look.color;
            ctx.fill();
            ctx.save();
            ctx.clip();
            if (big > 7) {
                const along = w >= h || crate, scale = 1 / 110;
                ctx.save();
                if (!along) ctx.rotate(Math.PI / 2);
                ctx.scale(scale, scale);
                ctx.fillStyle = ctx.createPattern(grain, 'repeat');
                const reach = Math.max(w, h) / scale;
                ctx.translate(-reach, -reach);
                ctx.fillRect(0, 0, 2 * reach, 2 * reach);
                ctx.restore();
            }
            if (crate && big > 13) {
                const rail = 0.16 * Math.min(w, h), iw = w - 2 * rail, ih = h - 2 * rail;
                // Boards set back inside the frame, with a brace across them.
                ctx.fillStyle = 'rgba(48,22,6,.3)';
                ctx.fillRect(-iw / 2, -ih / 2, iw, ih);
                ctx.strokeStyle = 'rgba(38,16,4,.5)';
                ctx.lineWidth = Math.max(0.018, pixel * 0.8);
                const boards = Math.max(2, Math.round(ih / 0.22));
                ctx.beginPath();
                for (let i = 1; i < boards; ++i) {
                    const y = -ih / 2 + ih * i / boards;
                    ctx.moveTo(-iw / 2, y); ctx.lineTo(iw / 2, y);
                }
                ctx.stroke();
                ctx.save();
                ctx.beginPath();
                ctx.rect(-iw / 2, -ih / 2, iw, ih);
                ctx.clip();
                for (const [color, width] of [['rgba(38,16,4,.45)', rail * 1.15], [r.look.color, rail * 0.95]]) {
                    ctx.strokeStyle = color;
                    ctx.lineWidth = width;
                    ctx.beginPath();
                    ctx.moveTo(-iw / 2 - rail, -ih / 2 - rail * ih / iw);
                    ctx.lineTo(iw / 2 + rail, ih / 2 + rail * ih / iw);
                    ctx.stroke();
                }
                ctx.restore();
                ctx.strokeStyle = 'rgba(38,16,4,.45)';
                ctx.lineWidth = Math.max(0.016, pixel * 0.8);
                ctx.strokeRect(-iw / 2, -ih / 2, iw, ih);
                if (big > 24) {
                    ctx.fillStyle = 'rgba(40,30,26,.75)';
                    for (const [sx, sy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
                        ctx.beginPath();
                        ctx.arc(sx * (w - rail) / 2, sy * (h - rail) / 2, 0.022, 0, TAU);
                        ctx.fill();
                    }
                }
            }
            ctx.fillStyle = shade(light, Math.hypot(w, h) / 2, 0.24, 0.3);
            ctx.fillRect(-w / 2, -h / 2, w, h);
            bevel(w, h, light, Math.max(0.03, pixel));
            ctx.restore();
        }

        // Any outline, cut from one board.
        function carved(r, light, pixel) {
            const reach = Math.max(...r.outline.map(([x, y]) => Math.hypot(x, y))), scale = 1 / 110;
            shapePath(ctx, r);
            ctx.fillStyle = r.look.color;
            ctx.fill();
            ctx.save();
            ctx.clip();
            ctx.save();
            ctx.scale(scale, scale);
            ctx.fillStyle = ctx.createPattern(grain, 'repeat');
            ctx.fillRect(-reach / scale, -reach / scale, 2 * reach / scale, 2 * reach / scale);
            ctx.restore();
            ctx.fillStyle = shade(light, reach, 0.24, 0.3);
            ctx.fillRect(-reach, -reach, 2 * reach, 2 * reach);
            ctx.lineWidth = 0.09;
            ctx.strokeStyle = 'rgba(48,22,6,.35)';
            shapePath(ctx, r);
            ctx.stroke();
            ctx.restore();
        }

        function painted(r, light, pixel, color) {
            const w = r.width, h = r.height;
            shapePath(ctx, r);
            ctx.fillStyle = color;
            ctx.fill();
            ctx.save();
            ctx.clip();
            ctx.fillStyle = shade(light, Math.hypot(w, h) / 2, 0.32, 0.34);
            ctx.fillRect(-w / 2, -h / 2, w, h);
            bevel(w, h, light, Math.max(0.025, pixel));
            ctx.restore();
        }

        function sphere(r, light, base) {
            const R = r.radius;
            const body = ctx.createRadialGradient(light.x * R * 0.45, light.y * R * 0.45, R * 0.08, 0, 0, R * 1.02);
            body.addColorStop(0, 'rgba(255,255,255,.5)');
            body.addColorStop(0.35, 'rgba(255,255,255,.08)');
            body.addColorStop(0.7, 'rgba(10,14,30,.14)');
            body.addColorStop(1, 'rgba(10,14,30,.6)');
            shapePath(ctx, r);
            if (base) { ctx.fillStyle = base; ctx.fill(); }
            ctx.fillStyle = body;
            ctx.fill();
            // The lamp's reflection, and light coming back up off the bench.
            ctx.save();
            ctx.rotate(Math.atan2(light.y, light.x));
            const spot = ctx.createRadialGradient(R * 0.58, 0, 0, R * 0.58, 0, R * 0.26);
            spot.addColorStop(0, 'rgba(255,255,255,.95)');
            spot.addColorStop(0.4, 'rgba(255,255,255,.55)');
            spot.addColorStop(1, 'rgba(255,255,255,0)');
            ctx.fillStyle = spot;
            ctx.beginPath();
            ctx.ellipse(R * 0.58, 0, R * 0.17, R * 0.27, 0, 0, TAU);
            ctx.fill();
            ctx.restore();
        }

        function ball(r, light) {
            const R = r.radius, small = R * zoom < 7;
            shapePath(ctx, r);
            ctx.fillStyle = r.look.color;
            ctx.fill();
            if (!small && !r.look.plain) {
                ctx.save();
                ctx.clip();
                ctx.fillStyle = r.look.color === '#e9e2d2' ? '#d9463b' : '#f4eee0';
                if (r.look.striped) ctx.fillRect(-R, -R * 0.3, 2 * R, R * 0.6);
                else {
                    // Three wedges, like a beach ball.
                    ctx.beginPath();
                    for (let i = 0; i < 3; ++i) {
                        ctx.moveTo(0, 0);
                        ctx.arc(0, 0, R, i * TAU / 3, (i + 0.5) * TAU / 3);
                    }
                    ctx.fill();
                }
                ctx.restore();
            }
            sphere(r, light, null);
        }

        function tyre(r, light) {
            const R = r.radius, disc = (radius, fill) => { ctx.beginPath(); ctx.arc(0, 0, radius, 0, TAU); ctx.fillStyle = fill; ctx.fill(); };
            disc(R, '#23272a');
            ctx.strokeStyle = '#3d4448';
            ctx.lineWidth = R * 0.1;
            ctx.setLineDash([R * 0.16, R * 0.153]);
            ctx.beginPath();
            ctx.arc(0, 0, R * 0.94, 0, TAU);
            ctx.stroke();
            ctx.setLineDash([]);
            disc(R * 0.66, '#cfd6d8');
            disc(R * 0.56, '#59646a');
            ctx.strokeStyle = '#d9dfe1';
            ctx.lineWidth = R * 0.13;
            ctx.beginPath();
            for (let i = 0; i < 5; ++i) {
                ctx.moveTo(0, 0);
                ctx.lineTo(R * 0.6 * Math.cos(i * TAU / 5), R * 0.6 * Math.sin(i * TAU / 5));
            }
            ctx.stroke();
            disc(R * 0.2, '#eef1f2');
            shapePath(ctx, r);
            ctx.fillStyle = shade(light, R, 0.25, 0.4);
            ctx.fill();
        }

        function drum(r, light) {
            const R = r.radius;
            shapePath(ctx, r);
            ctx.fillStyle = '#8d9ba1';
            ctx.fill();
            ctx.fillStyle = '#5e6b71';
            for (let i = 0; i < 6; ++i) {
                ctx.beginPath();
                ctx.arc(R * 0.56 * Math.cos(i * TAU / 6), R * 0.56 * Math.sin(i * TAU / 6), R * 0.19, 0, TAU);
                ctx.fill();
            }
            ctx.strokeStyle = 'rgba(255,255,255,.35)';
            ctx.lineWidth = R * 0.03;
            ctx.beginPath();
            ctx.arc(0, 0, R * 0.86, 0, TAU);
            ctx.stroke();
            ctx.strokeStyle = '#d9463b';
            ctx.lineWidth = R * 0.07;
            ctx.beginPath();
            ctx.arc(0, 0, R * 0.95, -0.35, 0.35); // a painted mark, so its turning shows
            ctx.stroke();
            shapePath(ctx, r);
            ctx.fillStyle = shade(light, R, 0.4, 0.45);
            ctx.fill();
        }

        // Shading across the thickness of a round bar.
        function barShade(radius, light) {
            const side = light.y >= 0 ? 1 : -1, g = ctx.createLinearGradient(0, side * radius, 0, -side * radius);
            g.addColorStop(0, 'rgba(255,255,255,.1)');
            g.addColorStop(0.25, 'rgba(255,255,255,.62)');
            g.addColorStop(0.5, 'rgba(255,255,255,0)');
            g.addColorStop(1, 'rgba(10,14,30,.5)');
            return g;
        }

        function pill(r, light, color) {
            const length = r.halfLength + r.radius;
            shapePath(ctx, r);
            ctx.fillStyle = color;
            ctx.fill();
            ctx.save();
            ctx.clip();
            if (r.look.type === 'pill' && !r.look.plain) {
                ctx.fillStyle = 'rgba(255,250,238,.82)';
                ctx.fillRect(0, -r.radius, length, 2 * r.radius);
            }
            ctx.fillStyle = barShade(r.radius, light);
            ctx.fillRect(-length, -r.radius, 2 * length, 2 * r.radius);
            ctx.restore();
        }

        function steel(r, light, pixel) {
            if (r.kind === 'capsule') return pill(r, light, '#7c8a90');
            if (r.kind === 'circle') {
                shapePath(ctx, r);
                ctx.fillStyle = theme.ground[1];
                ctx.fill();
                ctx.lineWidth = 2 * pixel;
                ctx.strokeStyle = theme.groundEdge;
                ctx.stroke();
                return;
            }
            painted(r, light, pixel, r.height < 0.6 || r.width < 0.6 ? '#7c8a90' : '#5f6d73');
        }

        function mount(r, light, pixel) {
            const large = Math.max(r.width || 0, r.height || 0) > 0.6;
            shapePath(ctx, r);
            ctx.fillStyle = large ? 'rgba(98,114,120,.55)' : '#8b989d';
            ctx.fill();
            if (r.kind === 'box') bevel(r.width, r.height, light, Math.max(0.02, pixel));
        }

        function zone(r, pixel, inside) {
            shapePath(ctx, r);
            ctx.globalAlpha = inside ? 0.55 : 0.18;
            ctx.fillStyle = theme.accent;
            ctx.fill();
            ctx.globalAlpha = 1;
            ctx.setLineDash([9 * pixel, 6 * pixel]);
            ctx.lineWidth = 2 * pixel;
            ctx.strokeStyle = theme.accent;
            ctx.stroke();
            ctx.setLineDash([]);
        }

        const PAINT = {
            crate: (r, l, p) => wood(r, l, p, true), plank: (r, l, p) => wood(r, l, p, false),
            domino: (r, l, p) => painted(r, l, p, r.look.color), pill: (r, l) => pill(r, l, r.look.color),
            ball, tyre, drum, steel, mount, carved, pin: (r, l) => sphere(r, l, '#8f9ca1'),
        };
        for (const [name, paint] of Object.entries(Art.PAINT)) {
            PAINT[name] = (r, light, pixel) => paint(ctx, r, light, pixel, scene.sceneTime, theme === THEMES.dark, scene);
        }

        function drawBody(r, highlighted) {
            inFrame(ctx, renderPose(r, alpha), (light, pixel) => {
                PAINT[r.look.type](r, light, pixel);
                if (!r.art) {
                    shapePath(ctx, r);
                    ctx.lineWidth = pixel;
                    ctx.strokeStyle = 'rgba(16,14,20,.45)';
                    ctx.stroke();
                }
                if (highlighted) {
                    shapePath(ctx, r, 4 * pixel);
                    ctx.lineWidth = 2.5 * pixel;
                    ctx.strokeStyle = theme.accent;
                    ctx.stroke();
                }
            });
        }

        // ---- surroundings ---------------------------------------------------

        function drawWall() {
            const {width, height} = view;
            const base = ctx.createLinearGradient(0, 0, 0, height);
            base.addColorStop(0, theme.wallTop);
            base.addColorStop(1, theme.wallBottom);
            ctx.fillStyle = base;
            ctx.fillRect(0, 0, width, height);
            const pool = ctx.createRadialGradient(width * 0.36, height * 0.12, 0, width * 0.36, height * 0.12, Math.max(width, height) * 0.8);
            pool.addColorStop(0, theme === THEMES.dark ? 'rgba(190,232,220,.16)' : 'rgba(255,255,255,.75)');
            pool.addColorStop(1, 'rgba(255,255,255,0)');
            ctx.fillStyle = pool;
            ctx.fillRect(0, 0, width, height);
            if (view.plain) return;
            const left = view.x - width / 2 / zoom, right = view.x + width / 2 / zoom;
            const low = view.y - height / 2 / zoom, high = view.y + height / 2 / zoom;
            for (const strong of [false, true]) {
                if (!strong && zoom < 16) continue;
                ctx.strokeStyle = strong ? theme.gridStrong : theme.grid;
                ctx.lineWidth = 1;
                ctx.beginPath();
                const step = strong ? 5 : 1;
                for (let x = Math.ceil(left / step) * step; x <= right; x += step) {
                    const px = Math.round(toScreen({x, y: 0}).x) + 0.5;
                    ctx.moveTo(px, 0); ctx.lineTo(px, height);
                }
                for (let y = Math.ceil(low / step) * step; y <= high; y += step) {
                    const py = Math.round(toScreen({x: 0, y}).y) + 0.5;
                    ctx.moveTo(0, py); ctx.lineTo(width, py);
                }
                ctx.stroke();
            }
        }

        // The bench and side walls run on past the view.
        function drawSurround(scene) {
            const {width, height} = view, edges = {};
            for (const r of scene.bodies) if (r.edge) edges[r.edge] = r;
            if (!edges.floor) return;
            const corner = (r, sx, sy) => toScreen({x: r.x + sx * r.width / 2, y: r.y + sy * r.height / 2});
            const top = corner(edges.floor, 0, 1).y, left = corner(edges.left, 1, 1), right = corner(edges.right, -1, 1);
            const inner = 7;
            ctx.beginPath();
            ctx.moveTo(-9, left.y); ctx.lineTo(left.x - inner, left.y); ctx.quadraticCurveTo(left.x, left.y, left.x, left.y + inner);
            ctx.lineTo(left.x, top); ctx.lineTo(right.x, top); ctx.lineTo(right.x, right.y + inner);
            ctx.quadraticCurveTo(right.x, right.y, right.x + inner, right.y); ctx.lineTo(width + 9, right.y);
            ctx.lineTo(width + 9, Math.max(height, top) + 9); ctx.lineTo(-9, Math.max(height, top) + 9);
            ctx.closePath();
            const fill = ctx.createLinearGradient(0, left.y, 0, top + 1.6 * zoom);
            fill.addColorStop(0, theme.ground[0]);
            fill.addColorStop(0.7, theme.ground[1]);
            fill.addColorStop(1, theme.ground[2]);
            ctx.fillStyle = fill;
            ctx.fill();
            ctx.lineWidth = 2;
            ctx.strokeStyle = theme.groundEdge;
            ctx.stroke();
            if (view.plain) return;
            // Metre marks cut into the front of the bench.
            ctx.fillStyle = theme.groundEdge;
            for (let x = -9; x <= 9; ++x) {
                const p = toScreen({x, y: 0});
                ctx.fillRect(Math.round(p.x), top + 7, 1, x % 5 === 0 ? 12 : 6);
            }
        }

        function drawShadows(scene) {
            const w = Math.max(1, Math.ceil(view.width * SHADOW_SCALE)), h = Math.max(1, Math.ceil(view.height * SHADOW_SCALE));
            if (shadowLayer.width !== w || shadowLayer.height !== h) { shadowLayer.width = w; shadowLayer.height = h; }
            const s = shadowLayer.getContext('2d');
            s.setTransform(1, 0, 0, 1, 0, 0);
            s.clearRect(0, 0, w, h);
            s.setTransform(SHADOW_SCALE, 0, 0, SHADOW_SCALE, SHADOW.x * zoom * SHADOW_SCALE, -SHADOW.y * zoom * SHADOW_SCALE);
            s.fillStyle = s.strokeStyle = '#0a1412';
            for (const r of scene.bodies) {
                if (r.sensor || r.edge) continue;
                inFrame(s, renderPose(r, alpha), () => { shapePath(s, r); s.fill(); });
            }
            s.lineWidth = 4;
            for (const j of scene.joints) {
                if (['revolute', 'weld', 'wheel', 'gear', 'pulley'].includes(j.kind)) continue;
                const a = toScreen(anchorPoint(j.a, j.localA, alpha)), b = toScreen(anchorPoint(j.b, j.localB, alpha));
                s.beginPath(); s.moveTo(a.x, a.y); s.lineTo(b.x, b.y); s.stroke();
            }
            ctx.save();
            ctx.globalAlpha = theme.shadow;
            ctx.imageSmoothingEnabled = true;
            ctx.imageSmoothingQuality = 'high';
            ctx.drawImage(shadowLayer, 0, 0, w / SHADOW_SCALE, h / SHADOW_SCALE);
            ctx.restore();
        }

        // ---- joints ---------------------------------------------------------

        function line(a, b, width, color) {
            ctx.lineWidth = width;
            ctx.strokeStyle = color;
            ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
        }

        // A coil seen from the side: the far half of every turn, then the near half.
        function coil(a, b, size) {
            const dx = b.x - a.x, dy = b.y - a.y, length = Math.hypot(dx, dy) || 1;
            const ux = dx / length, uy = dy / length, turns = 11, radius = 0.17 * size, lead = 0.12 * length;
            const at = t => {
                const along = lead + (length - 2 * lead) * t / turns + 0.05 * size * Math.sin(t * TAU), out = radius * Math.cos(t * TAU);
                return [a.x + ux * along - uy * out, a.y + uy * along + ux * out];
            };
            const wire = Math.max(1.5, 0.055 * size);
            line(a, {x: a.x + ux * lead, y: a.y + uy * lead}, wire, '#9aa6ab');
            line({x: b.x - ux * lead, y: b.y - uy * lead}, b, wire, '#9aa6ab');
            ctx.lineCap = 'round';
            for (const [offset, width, color] of [[0.5, wire, '#5b676d'], [0, wire * 1.7, 'rgba(20,24,30,.5)'], [0, wire * 1.2, '#c9d2d5']]) {
                ctx.lineWidth = width;
                ctx.strokeStyle = color;
                ctx.beginPath();
                for (let i = 0; i < turns; ++i) {
                    for (let k = 0; k <= 8; ++k) {
                        const p = at(i + offset + k / 16);
                        if (k === 0) ctx.moveTo(...p); else ctx.lineTo(...p);
                    }
                }
                ctx.stroke();
            }
            ctx.lineCap = 'butt';
        }

        const ends = j => [toScreen(anchorPoint(j.a, j.localA, alpha)), toScreen(anchorPoint(j.b, j.localB, alpha))];

        // Rods, ropes, springs and struts go behind the bodies they hold.
        function drawLinks(scene) {
            for (const j of scene.joints) {
                const [a, b] = ends(j), size = Math.max(0.6, zoom / 40);
                if (j.kind === 'spring') coil(a, b, zoom);
                else if (j.kind === 'rope') {
                    line(a, b, 4.5 * size, '#5f4526');
                    ctx.setLineDash([3 * size, 3 * size]);
                    line(a, b, 2.8 * size, '#d2ae74');
                    ctx.setLineDash([]);
                } else if (j.kind === 'pulley') {
                    const [over, across] = j.over.map(toScreen);
                    for (const [from, to] of [[a, over], [over, across], [across, b]]) {
                        const up = from === over && to === across ? 0.35 * zoom : 0;
                        const p = {x: from.x, y: from.y - up}, q = {x: to.x, y: to.y - up};
                        line(p, q, 4.5 * size, '#5f4526');
                        line(p, q, 2.4 * size, '#d2ae74');
                    }
                    for (const corner of j.bail || []) line(a, toScreen(anchorPoint(j.a, corner, alpha)), 3 * size, '#7c8a90');
                } else if (j.kind === 'distance' || j.kind === 'prismatic') {
                    line(a, b, 4.5 * size, '#4d585d');
                    line(a, b, 2 * size, '#c5ced1');
                } else if (j.kind === 'wheel') {
                    const axis = j.joint.getAxis(), base = anchorPoint(j.a, j.localA, alpha), limited = j.joint.areLimitsEnabled();
                    const low = limited ? j.joint.getLowerLimit() : -0.3, high = limited ? j.joint.getUpperLimit() : 0.3;
                    line(toScreen({x: base.x + axis.x * low, y: base.y + axis.y * low}),
                        toScreen({x: base.x + axis.x * high, y: base.y + axis.y * high}), 5 * size, '#7c8a90');
                }
            }
        }

        function drawPins(scene) {
            const radius = Math.max(2, Math.min(0.09 * zoom, 7));
            for (const j of scene.joints) {
                if (j.kind === 'gear' || j.kind === 'weld' && j.b.art) continue;
                const [a, b] = ends(j);
                for (const [p, record] of j.kind === 'revolute' ? [[a, j.a]] : [[a, j.a], [b, j.b]]) {
                    if (record.look.type === 'tyre') continue;
                    ctx.beginPath();
                    if (j.kind === 'weld') for (let i = 0; i < 6; ++i) ctx.lineTo(p.x + radius * Math.cos(i * TAU / 6), p.y + radius * Math.sin(i * TAU / 6));
                    else ctx.arc(p.x, p.y, radius, 0, TAU);
                    ctx.closePath();
                    ctx.fillStyle = '#dfe5e7';
                    ctx.fill();
                    ctx.lineWidth = 1.2;
                    ctx.strokeStyle = 'rgba(16,20,26,.75)';
                    ctx.stroke();
                    ctx.beginPath();
                    ctx.arc(p.x, p.y, radius * 0.36, 0, TAU);
                    ctx.fillStyle = '#4d585d';
                    ctx.fill();
                }
            }
        }

        // ---- overlays -------------------------------------------------------

        function drawGuides(guides) {
            ctx.lineCap = 'round';
            ctx.setLineDash([0.1, 7]);
            ctx.lineWidth = 2.6;
            ctx.strokeStyle = theme.guide;
            for (const guide of guides) {
                ctx.beginPath();
                for (const point of guide) { const p = toScreen(point); ctx.lineTo(p.x, p.y); }
                ctx.stroke();
            }
            ctx.setLineDash([]);
            ctx.lineCap = 'butt';
        }

        // Where the theory puts each body now, drawn round the engine's body.
        function drawGhosts(ghosts) {
            for (const ghost of ghosts) {
                inFrame(ctx, ghost, (light, pixel) => {
                    shapePath(ctx, ghost.record, 3.5 * pixel);
                    ctx.lineWidth = 4 * pixel;
                    ctx.strokeStyle = theme.ghostHalo;
                    ctx.stroke();
                    ctx.setLineDash([5 * pixel, 4 * pixel]);
                    ctx.lineWidth = 2 * pixel;
                    ctx.strokeStyle = theme.ghost;
                    ctx.stroke();
                    ctx.setLineDash([]);
                });
            }
        }

        function drawTrails(scene) {
            ctx.lineCap = 'round';
            for (const r of scene.bodies) {
                if (!r.trail) continue;
                ctx.strokeStyle = r.look.color || '#a9b4b8';
                const width = Math.min(0.5 * zoom * (r.radius || Math.min(r.width, r.height) / 2), 12), pieces = 12;
                for (let part = 0; part < pieces; ++part) {
                    const from = Math.floor(r.trail.length * part / pieces), to = Math.floor(r.trail.length * (part + 1) / pieces);
                    ctx.globalAlpha = 0.5 * (part + 1) / pieces;
                    ctx.lineWidth = Math.max(1, width * (part + 1) / pieces);
                    ctx.beginPath();
                    for (let i = from; i <= to && i < r.trail.length; ++i) { const p = toScreen(r.trail[i]); ctx.lineTo(p.x, p.y); }
                    ctx.stroke();
                }
            }
            ctx.globalAlpha = 1;
            ctx.lineCap = 'butt';
        }

        // One arrow per moving body: 0.15 m long for each m/s.
        function drawVelocities(scene) {
            for (const r of scene.bodies) {
                if (r.isStatic) continue;
                const v = r.body.getVelocity(), speed = Math.hypot(v.x, v.y);
                if (speed < 0.15) continue;
                const pose = renderPose(r, alpha), from = toScreen(pose);
                const to = toScreen({x: pose.x + 0.15 * v.x, y: pose.y + 0.15 * v.y}), ux = v.x / speed, uy = -v.y / speed;
                for (const [color, extra] of [[theme.ghostHalo, 3], [theme.accent, 0]]) {
                    line(from, to, 2.5 + extra, color);
                    ctx.beginPath();
                    ctx.moveTo(to.x + 10 * ux, to.y + 10 * uy);
                    ctx.lineTo(to.x - 5 * uy, to.y + 5 * ux);
                    ctx.lineTo(to.x + 5 * uy, to.y - 5 * ux);
                    ctx.closePath();
                    ctx.fillStyle = color;
                    ctx.fill();
                    if (extra) { ctx.lineWidth = extra; ctx.stroke(); }
                }
            }
        }

        // `camera` is {x, y, zoom, width, height} in CSS pixels; `options` may
        // hold plain, guides, ghosts, trails, velocity and selected.
        function draw(target, camera, drawn, blend, options = {}) {
            ctx = target; scene = drawn; view = {...camera, plain: options.plain}; zoom = camera.zoom; alpha = blend;
            assignLooks(scene);
            if (scene.scenery) Art.BACKDROPS[scene.scenery](ctx, view, zoom, theme === THEMES.dark, scene, toScreen);
            else { drawWall(); drawShadows(scene); }
            for (const p of scene.props || []) inFrame(ctx, {...p, a: 0}, (light, pixel) => PAINT[p.art](p, light, pixel));
            for (const r of scene.bodies) {
                if (r.sensor && !r.art) inFrame(ctx, renderPose(r, alpha), (light, pixel) => zone(r, pixel, scene.goal && scene.goal.inside));
            }
            for (const r of scene.bodies) if (r.isStatic && (!r.sensor || r.art) && !r.edge && !r.front) drawBody(r, false);
            drawSurround(scene);
            if (options.guides) drawGuides(options.guides);
            if (options.trails) drawTrails(scene);
            drawLinks(scene);
            const held = scene.drag && scene.drag.record;
            for (const r of scene.bodies) if (!r.isStatic) drawBody(r, r === held || r === options.selected);
            drawPins(scene);
            for (const r of scene.bodies) if (r.front) drawBody(r, false);
            if (scene.water) Art.water(ctx, view, zoom, theme === THEMES.dark, scene, toScreen);
            Art.effects(ctx, view, zoom, scene, toScreen);
            if (options.ghosts) drawGhosts(options.ghosts);
            if (options.velocity) drawVelocities(scene);
            if (scene.drag) {
                const from = toScreen(anchorPoint(held, scene.drag.localAnchor, alpha));
                line(from, toScreen(scene.drag.target), 2.5, theme.accent);
            }
        }

        return {draw, setDark(dark) { theme = dark ? THEMES.dark : THEMES.light; }};
    }

    root.PlaygroundRenderer = {createRenderer};
})(window);
