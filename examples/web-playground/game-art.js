// Drawing for Goat Run and the toy scenes: scenery, characters and props.
// renderer.js calls these with the same light and the same units as its own
// materials: metres, y up, in the body's frame.
(function (root) {
    'use strict';

    const TAU = 2 * Math.PI;
    const SKY = {
        light: {top: '#8fcbe8', bottom: '#f4efdc', sun: '#fff6d8', glow: 'rgba(255,246,214,.85)',
            ridges: ['#b9d3dc', '#93b9bd', '#6d9d95'], snow: 'rgba(255,255,255,.8)', cloud: 'rgba(255,255,255,.8)',
            turf: ['#7cb84f', '#4f8f3c'], blade: '#5d9e41', earth: ['#a97a4e', '#6e4a34', '#432d27'], pebble: 'rgba(255,226,180,.16)',
            water: ['rgba(92,190,214,.45)', 'rgba(20,88,128,.7)'], foam: 'rgba(255,255,255,.85)'},
        dark: {top: '#101a35', bottom: '#5a4c6c', sun: '#f3efe0', glow: 'rgba(214,220,255,.28)',
            ridges: ['#3d4263', '#2b3352', '#1d2740'], snow: 'rgba(200,214,255,.28)', cloud: 'rgba(160,166,210,.16)',
            turf: ['#3f7d54', '#27553f'], blade: '#326a49', earth: ['#5d4640', '#3b2c30', '#201a22'], pebble: 'rgba(255,220,200,.08)',
            water: ['rgba(56,120,168,.5)', 'rgba(12,38,84,.85)'], foam: 'rgba(214,232,255,.65)'},
    };
    const noise = i => { const v = Math.sin(i * 127.1) * 43758.5453; return v - Math.floor(v); };

    function disc(ctx, x, y, r, fill) {
        ctx.beginPath(); ctx.arc(x, y, r, 0, TAU); ctx.fillStyle = fill; ctx.fill();
    }
    function oval(ctx, x, y, rx, ry, angle, fill) {
        ctx.beginPath(); ctx.ellipse(x, y, rx, ry, angle, 0, TAU); ctx.fillStyle = fill; ctx.fill();
    }
    function stroke(ctx, points, width, color) {
        ctx.beginPath();
        for (const [x, y] of points) ctx.lineTo(x, y);
        ctx.lineWidth = width; ctx.strokeStyle = color; ctx.lineCap = ctx.lineJoin = 'round'; ctx.stroke();
        ctx.lineCap = 'butt'; ctx.lineJoin = 'miter';
    }
    function gradient(ctx, x0, y0, x1, y1, ...colors) {
        const g = ctx.createLinearGradient(x0, y0, x1, y1);
        colors.forEach((color, i) => g.addColorStop(i / (colors.length - 1), color));
        return g;
    }
    function block(ctx, r, radius, fill) {
        ctx.beginPath(); ctx.roundRect(-r.width / 2, -r.height / 2, r.width, r.height, radius); ctx.fillStyle = fill; ctx.fill();
    }

    // ---- backdrops ------------------------------------------------------------

    // Three ridges at different distances, so that running past them shows depth.
    function mountains(ctx, view, zoom, dark) {
        const {width, height} = view, sky = SKY[dark ? 'dark' : 'light'];
        ctx.fillStyle = gradient(ctx, 0, 0, 0, height, sky.top, sky.bottom);
        ctx.fillRect(0, 0, width, height);
        const sx = width * 0.2, sy = height * 0.2, glow = ctx.createRadialGradient(sx, sy, 0, sx, sy, height * 0.55);
        glow.addColorStop(0, sky.glow); glow.addColorStop(1, 'rgba(255,240,210,0)');
        ctx.fillStyle = glow;
        ctx.fillRect(0, 0, width, height);
        const size = Math.max(height * 0.045, 6);
        if (!dark) disc(ctx, sx, sy, size, sky.sun);
        else {
            // A crescent: the outer edge one way, a flatter one back.
            ctx.beginPath();
            ctx.arc(sx, sy, size, 0.25 * Math.PI, 1.25 * Math.PI);
            ctx.arc(sx + 0.5 * size, sy - 0.5 * size, 1.225 * size, 1.054 * Math.PI, 0.446 * Math.PI, true);
            ctx.closePath(); ctx.fillStyle = sky.sun; ctx.fill();
            for (let i = 0; i < 70; ++i) {
                ctx.globalAlpha = 0.25 + 0.6 * noise(i + 9);
                ctx.fillStyle = '#ffffff';
                ctx.fillRect(noise(i) * width, noise(i + 200) * height * 0.55, 1.4, 1.4);
            }
            ctx.globalAlpha = 1;
        }
        const unit = height / 12;
        for (let i = 0; i < 7; ++i) {
            const span = width + 8 * unit, x = (((i + 0.6 * noise(i + 40)) / 7 * span - view.x * unit * 0.05 * (1 + noise(i))) % span + span) % span - 4 * unit;
            const y = height * (0.07 + 0.055 * (i % 4) + 0.05 * noise(i + 60)), w = unit * (0.45 + 0.6 * noise(i + 80));
            ctx.beginPath();
            for (const [dx, dy, r] of [[-1, 0.1, 0.42], [-0.35, -0.2, 0.62], [0.4, -0.08, 0.52], [1.05, 0.14, 0.36]]) {
                ctx.moveTo(x + dx * w + r * w, y + dy * w); ctx.arc(x + dx * w, y + dy * w, r * w, 0, TAU);
            }
            ctx.fillStyle = sky.cloud;
            ctx.fill();
        }
        sky.ridges.forEach((color, layer) => {
            const drift = 0.08 + 0.12 * layer, base = height * (0.60 + 0.13 * layer) + view.y * unit * drift * 0.5;
            const pitch = unit * (3.4 - 0.7 * layer), tall = unit * (3.6 - 0.9 * layer), shift = view.x * unit * drift;
            const first = Math.floor(shift / pitch) - 1, last = first + Math.ceil(width / pitch) + 3;
            const peak = i => [i * pitch - shift, base - tall * (0.35 + 0.65 * noise(i + 31 * layer))];
            const dip = i => [(i + 0.5) * pitch - shift, base - tall * 0.22 * noise(i + 77 * layer)];
            ctx.beginPath();
            ctx.moveTo(-10, height + 10);
            for (let i = first; i <= last; ++i) { ctx.lineTo(...peak(i)); ctx.lineTo(...dip(i)); }
            ctx.lineTo(width + 10, height + 10);
            ctx.closePath();
            ctx.fillStyle = gradient(ctx, 0, base - tall, 0, height, color, sky.bottom);
            ctx.fill();
            if (layer > 1) return;
            // Snow on the side of each peak that faces the light, and shade on the other.
            for (let i = first; i <= last; ++i) {
                const [px, py] = peak(i), [lx, ly] = dip(i - 1), [rx, ry] = dip(i), t = 0.3;
                ctx.beginPath();
                ctx.moveTo(px, py); ctx.lineTo(px + (rx - px), ry); ctx.lineTo(px + 0.12 * pitch, ry + 0.25 * tall); ctx.closePath();
                ctx.fillStyle = 'rgba(20,40,70,.1)';
                ctx.fill();
                ctx.beginPath();
                ctx.moveTo(px, py);
                ctx.lineTo(px + (lx - px) * t, py + (ly - py) * t);
                ctx.lineTo(px - 0.07 * pitch, py + 0.17 * tall); ctx.lineTo(px + 0.02 * pitch, py + 0.25 * tall);
                ctx.lineTo(px + 0.07 * pitch, py + 0.15 * tall);
                ctx.lineTo(px + (rx - px) * t * 0.9, py + (ry - py) * t * 0.9);
                ctx.closePath();
                ctx.fillStyle = sky.snow;
                ctx.fill();
            }
        });
    }

    function space(ctx, view, zoom, dark, scene, toScreen) {
        const {width, height} = view;
        ctx.fillStyle = gradient(ctx, 0, 0, width * 0.3, height, '#0b1026', '#1a1a3c', '#0c1a2c');
        ctx.fillRect(0, 0, width, height);
        for (let i = 0; i < 160; ++i) {
            ctx.globalAlpha = 0.2 + 0.7 * noise(i + 9);
            ctx.fillStyle = i % 9 ? '#ffffff' : '#ffd9a0';
            const size = 0.8 + 1.3 * noise(i + 400);
            ctx.fillRect(noise(i) * width, noise(i + 200) * height, size, size);
        }
        ctx.globalAlpha = 1;
        for (const well of scene.wells) {
            const at = toScreen(well), reach = well.radius * 3.1 * zoom, g = ctx.createRadialGradient(at.x, at.y, well.radius * zoom, at.x, at.y, reach);
            g.addColorStop(0, 'rgba(120,190,255,.3)'); g.addColorStop(0.25, 'rgba(110,170,255,.09)'); g.addColorStop(1, 'rgba(110,170,255,.03)');
            disc(ctx, at.x, at.y, reach, g);
            ctx.strokeStyle = 'rgba(190,215,255,.2)';
            ctx.lineWidth = 1;
            ctx.setLineDash([3, 6]);
            for (const [distance] of well.moons) { ctx.beginPath(); ctx.arc(at.x, at.y, distance * zoom, 0, TAU); ctx.stroke(); }
            ctx.setLineDash([]);
        }
    }

    // ---- ground and water -------------------------------------------------------

    function island(ctx, r, light, pixel, time, dark) {
        const sky = SKY[dark ? 'dark' : 'light'], line = r.line, first = line[0], last = line[line.length - 1], bottom = -14;
        const path = () => {
            ctx.beginPath();
            for (const [x, y] of line) ctx.lineTo(x, y);
            ctx.lineTo(last[0], bottom); ctx.lineTo(first[0], bottom);
            ctx.closePath();
        };
        path();
        ctx.fillStyle = gradient(ctx, 0, 7, 0, -8, ...sky.earth);
        ctx.fill();
        ctx.save();
        ctx.clip();
        // Layers and stones in the rock.
        for (let layer = 1; layer < 5; ++layer) {
            ctx.beginPath();
            for (let x = first[0]; x <= last[0] + 1; x += 1) ctx.lineTo(x, 6.2 - 2.9 * layer + 0.35 * Math.sin(0.55 * x + 2 * layer) + 0.15 * Math.sin(1.7 * x));
            ctx.lineWidth = 0.5; ctx.strokeStyle = 'rgba(20,8,6,.1)'; ctx.stroke();
        }
        for (let i = 0; i < (last[0] - first[0]) * 1.6; ++i) {
            const x = first[0] + i / 1.6 + noise(i), y = 7 - 13 * noise(i + 500), size = 0.08 + 0.2 * noise(i + 900);
            oval(ctx, x, y, size * 1.4, size, noise(i + 70), sky.pebble);
        }
        // Turf hangs over every top edge; steep faces stay bare rock.
        ctx.lineJoin = 'round';
        for (const [width, color, drop] of [[1.1, 'rgba(20,10,6,.22)', 0.1], [0.62, sky.turf[1], 0], [0.34, sky.turf[0], 0]]) {
            ctx.beginPath();
            let open = false;
            for (let i = 1; i < line.length; ++i) {
                const [ax, ay] = line[i - 1], [bx, by] = line[i];
                if (Math.abs(by - ay) > 1.3 * Math.abs(bx - ax)) { open = false; continue; }
                if (!open) ctx.moveTo(ax, ay - drop);
                ctx.lineTo(bx, by - drop);
                open = true;
            }
            ctx.lineWidth = width; ctx.strokeStyle = color; ctx.stroke();
        }
        ctx.restore();
        ctx.lineJoin = 'miter';
        path();
        ctx.lineWidth = Math.max(pixel, 0.02); ctx.strokeStyle = 'rgba(16,20,20,.35)'; ctx.stroke();
        // Grass blades and a few flowers.
        ctx.beginPath();
        const flowers = [];
        for (let i = 1; i < line.length; ++i) {
            const [ax, ay] = line[i - 1], [bx, by] = line[i], length = bx - ax;
            if (Math.abs(by - ay) > 0.8 * length) continue;
            for (let d = 0.1; d < length; d += 0.23) {
                const x = ax + d, y = ay + (by - ay) * d / length, h = 0.07 + 0.13 * noise(x * 3.7), sway = 0.03 * Math.sin(1.5 * time + x);
                if (r.wet && x > r.wet.left + 1 && x < r.wet.right - 1) continue;
                ctx.moveTo(x - 0.045, y - 0.02); ctx.lineTo(x + sway + 0.07 * (noise(x) - 0.5), y + h); ctx.lineTo(x + 0.045, y - 0.02);
                if (noise(x * 9.1) > 0.93) flowers.push([x + 0.1, y + 0.16, x]);
            }
        }
        ctx.fillStyle = sky.blade;
        ctx.fill();
        for (const [x, y, seed] of flowers) {
            stroke(ctx, [[x, y - 0.18], [x, y]], 0.025, sky.turf[1]);
            for (let k = 0; k < 5; ++k) disc(ctx, x + 0.05 * Math.cos(k * TAU / 5), y + 0.05 * Math.sin(k * TAU / 5), 0.035, noise(seed) > 0.5 ? '#fff4e2' : '#f4a7a0');
            disc(ctx, x, y, 0.03, '#f0b429');
        }
    }

    // In front of what floats in it, so things look dipped.
    function water(ctx, view, zoom, dark, scene, toScreen) {
        const w = scene.water, sky = SKY[dark ? 'dark' : 'light'], time = scene.sceneTime;
        const surface = x => w.at(time) + 0.05 * Math.sin(1.9 * x + 2.1 * time) + 0.03 * Math.sin(3.3 * x - 1.4 * time);
        const left = toScreen({x: w.left, y: 0}).x, right = toScreen({x: w.right, y: 0}).x;
        if (right < 0 || left > view.width) return;
        const bottom = toScreen({x: 0, y: w.bottom}).y, top = toScreen({x: 0, y: w.at(time)}).y;
        const crest = () => { for (let x = w.left; x <= w.right + 0.01; x += 0.25) { const p = toScreen({x, y: surface(x)}); ctx.lineTo(p.x, p.y); } };
        ctx.save();
        if (w.floor) {
            // Only above the bed: the basin's outline is the lower edge.
            ctx.beginPath();
            ctx.moveTo(left, top - zoom);
            for (const [x, y] of w.floor) { const p = toScreen({x, y}); ctx.lineTo(p.x, p.y); }
            ctx.lineTo(right, top - zoom);
            ctx.clip();
        }
        ctx.beginPath();
        crest();
        ctx.lineTo(right, bottom); ctx.lineTo(left, bottom);
        ctx.closePath();
        ctx.fillStyle = gradient(ctx, 0, top, 0, bottom, ...sky.water);
        ctx.fill();
        ctx.lineCap = 'round';
        for (let i = 0; i < 26; ++i) {
            const x = w.left + noise(i) * (w.right - w.left), y = w.at(time) - 0.3 - noise(i + 50) * (w.at(time) - w.bottom - 0.4);
            const p = toScreen({x: x + 0.4 * Math.sin(0.6 * time + i), y}), span = zoom * (0.15 + 0.35 * noise(i + 90));
            ctx.beginPath(); ctx.moveTo(p.x - span, p.y); ctx.quadraticCurveTo(p.x, p.y - 0.06 * zoom, p.x + span, p.y);
            ctx.lineWidth = Math.max(1, 0.03 * zoom); ctx.strokeStyle = 'rgba(255,255,255,.14)'; ctx.stroke();
        }
        ctx.beginPath(); crest();
        ctx.lineWidth = Math.max(1.5, 0.06 * zoom); ctx.strokeStyle = sky.foam; ctx.stroke();
        ctx.lineCap = 'butt';
        ctx.restore();
    }

    // ---- characters -------------------------------------------------------------

    function goat(ctx, r) {
        const swing = r.grounded && r.walking ? Math.sin(r.stride) : 0, air = r.grounded ? 0 : 1, squash = 0.12 * (r.squash || 0);
        const bob = r.grounded && r.walking ? 0.025 * Math.abs(Math.cos(r.stride)) : 0;
        ctx.save();
        ctx.rotate(-r.a); // a capsule's own axis lies along x, so an upright one is turned
        ctx.translate(0, -0.5);
        ctx.rotate(r.grounded ? r.lean || 0 : 0.12 * Math.max(-1, Math.min(1, (r.rise || 0) / 8)) * r.facing);
        ctx.scale(r.facing * (1 + squash), 1 - squash);
        const wool = '#fbf6ea', shade = '#d8cdb8', horn = '#8a6a48', hoof = '#4a3a34';
        const leg = (x, angle, color) => {
            ctx.save();
            ctx.translate(x, 0.32 + bob);
            ctx.rotate(angle);
            stroke(ctx, [[0, 0], [0, -0.23]], 0.1, color);
            ctx.beginPath(); ctx.roundRect(-0.06, -0.325, 0.125, 0.1, 0.03); ctx.fillStyle = hoof; ctx.fill();
            ctx.restore();
        };
        const tuck = air ? ((r.rise || 0) > 0 ? 0.6 : 0.25) : 0;
        leg(-0.2, -0.6 * swing - tuck, shade); leg(0.2, 0.6 * swing + tuck, shade);
        ctx.translate(0, bob);
        // Tail, woolly body, belly in shade.
        oval(ctx, -0.42, 0.6 + 0.02 * swing, 0.1, 0.06, -0.7, wool);
        const puffs = [[-0.28, 0.5, 0.17], [-0.1, 0.58, 0.18], [0.1, 0.58, 0.17], [0.26, 0.53, 0.16], [-0.17, 0.4, 0.16], [0.08, 0.38, 0.17], [0.24, 0.42, 0.14]];
        ctx.beginPath();
        for (const [x, y, q] of puffs) { ctx.moveTo(x + q, y); ctx.arc(x, y, q, 0, TAU); }
        ctx.fillStyle = gradient(ctx, -0.1, 0.76, 0.08, 0.22, '#ffffff', wool, '#c9bca6');
        ctx.fill();
        ctx.strokeStyle = 'rgba(140,120,95,.35)'; ctx.lineWidth = 0.018;
        for (const [x, y] of [[-0.2, 0.56], [0, 0.5], [-0.08, 0.4], [0.17, 0.52]]) { ctx.beginPath(); ctx.arc(x, y, 0.06, 0.4, 2.6); ctx.stroke(); }
        leg(-0.27, 0.6 * swing - tuck, wool); leg(0.27, -0.6 * swing + tuck, wool);
        // Neck, scarf, head.
        ctx.save();
        ctx.translate(0.3, 0.6);
        ctx.rotate(0.04 * swing - 0.1 * air);
        stroke(ctx, [[-0.03, -0.05], [0.09, 0.16]], 0.2, wool);
        stroke(ctx, [[-0.08, 0.05], [0.13, -0.03]], 0.09, '#d9463b');
        const flutter = 0.05 * Math.sin(r.stride * 0.9 + 1) + (r.walking || air ? 0.08 : -0.06);
        stroke(ctx, [[-0.08, 0.05], [-0.22, 0.05 + flutter], [-0.34, 0.02 + 1.5 * flutter]], 0.07, '#c23a30');
        // Horns sweep back over the neck.
        for (const [dx, color] of [[0.05, '#6d5238'], [0, horn]]) {
            ctx.beginPath(); ctx.moveTo(0.08 + dx, 0.3); ctx.quadraticCurveTo(0.03 + dx, 0.5, -0.15 + dx, 0.45);
            ctx.lineWidth = 0.062; ctx.lineCap = 'round'; ctx.strokeStyle = color; ctx.stroke(); ctx.lineCap = 'butt';
        }
        oval(ctx, 0.0, 0.23, 0.09, 0.042, 0.35, shade); // ear
        ctx.beginPath();
        ctx.moveTo(0.02, 0.27); ctx.quadraticCurveTo(0.1, 0.36, 0.2, 0.29); ctx.lineTo(0.35, 0.19);
        ctx.quadraticCurveTo(0.4, 0.11, 0.31, 0.08); ctx.quadraticCurveTo(0.14, 0.06, 0.04, 0.13); ctx.closePath();
        ctx.fillStyle = gradient(ctx, 0.1, 0.34, 0.2, 0.06, '#ffffff', '#e6dac5'); ctx.fill();
        ctx.beginPath(); ctx.moveTo(0.18, 0.09); ctx.lineTo(0.3, 0.085); ctx.lineTo(0.21, -0.07); ctx.closePath(); ctx.fillStyle = shade; ctx.fill(); // beard
        disc(ctx, 0.35, 0.155, 0.022, '#b98078');
        disc(ctx, 0.18, 0.235, 0.032, '#2a2321'); disc(ctx, 0.19, 0.247, 0.011, '#ffffff');
        ctx.restore();
        ctx.restore();
    }

    function beetle(ctx, r) {
        const step = Math.sin(1.6 * r.stride);
        ctx.save();
        ctx.rotate(-r.a);
        ctx.translate(0, -0.4);
        ctx.rotate(r.lean || 0);
        ctx.scale(r.facing, 1);
        for (const [x, k] of [[-0.22, 1], [0, -1], [0.2, 1]]) stroke(ctx, [[x, 0.17], [x + 0.06 * step * k + 0.05, 0.03]], 0.06, '#2a2f33');
        disc(ctx, 0.31, 0.25, 0.15, '#2f363b');
        stroke(ctx, [[0.36, 0.36], [0.45, 0.52]], 0.03, '#2f363b'); disc(ctx, 0.45, 0.53, 0.035, '#e2b13c');
        disc(ctx, 0.37, 0.28, 0.045, '#ffffff'); disc(ctx, 0.385, 0.28, 0.022, '#1a1a1a');
        ctx.beginPath(); ctx.moveTo(-0.4, 0.15); ctx.bezierCurveTo(-0.42, 0.85, 0.3, 0.85, 0.27, 0.15); ctx.closePath();
        ctx.fillStyle = gradient(ctx, -0.2, 0.7, 0.05, 0.12, '#8fd18a', '#3d8f56', '#1f5a3d'); ctx.fill();
        ctx.lineWidth = 0.025; ctx.strokeStyle = 'rgba(10,40,26,.6)'; ctx.stroke();
        for (const [x, y, q] of [[-0.2, 0.42, 0.07], [0.02, 0.52, 0.06], [0.08, 0.3, 0.06], [-0.13, 0.24, 0.05]]) disc(ctx, x, y, q, 'rgba(16,58,38,.75)');
        oval(ctx, -0.17, 0.56, 0.1, 0.035, 0.6, 'rgba(255,255,255,.6)');
        ctx.restore();
    }

    // ---- props --------------------------------------------------------------------

    function planksOf(ctx, r, count, colors) {
        const w = r.width / count;
        for (let i = 0; i < count; ++i) {
            ctx.beginPath(); ctx.roundRect(-r.width / 2 + i * w + 0.01, -r.height / 2, w - 0.02, r.height, 0.05);
            ctx.fillStyle = colors[i % colors.length]; ctx.fill();
        }
        ctx.fillStyle = gradient(ctx, 0, r.height / 2, 0, -r.height / 2, 'rgba(255,245,220,.4)', 'rgba(255,245,220,0)', 'rgba(30,14,6,.4)');
        ctx.fillRect(-r.width / 2, -r.height / 2, r.width, r.height);
    }

    const PAINT = {
        island, goat, beetle,
        lift(ctx, r, light, pixel, time) {
            stroke(ctx, [[-0.9, -0.1], [0, -0.75], [0.9, -0.1]], 0.09, '#5c676c');
            block(ctx, {width: 0.7, height: 0.3}, 0.06, '#5c676c');
            ctx.save(); ctx.translate(0, -0.72); ctx.rotate(6 * time);
            for (let k = 0; k < 3; ++k) { ctx.rotate(TAU / 3); oval(ctx, 0.24, 0, 0.24, 0.06, 0, 'rgba(230,238,240,.75)'); }
            ctx.restore();
            disc(ctx, 0, -0.72, 0.09, '#d9463b');
            planksOf(ctx, r, 6, ['#c98f52', '#b97d45', '#d6a166']);
            for (const side of [-1, 1]) { ctx.beginPath(); ctx.roundRect(side * 1.22 - 0.09, -0.23, 0.18, 0.46, 0.04); ctx.fillStyle = '#7c8a90'; ctx.fill(); }
        },
        deck(ctx, r) {
            for (const side of [-1, 1]) stroke(ctx, [[side * 1.1, -0.1], [side * 0.65, -0.55]], 0.09, '#6e4a34');
            planksOf(ctx, r, 5, ['#d6a166', '#c98f52', '#ad7140']);
        },
        raft(ctx, r) {
            for (let i = 0; i < 6; ++i) {
                const x = -r.width / 2 + (i + 0.5) * r.width / 6;
                disc(ctx, x, 0, r.width / 12 + 0.005, ['#a56f3f', '#b97d45'][i % 2]);
                disc(ctx, x, 0, r.width / 19, '#dcb27c'); disc(ctx, x, 0, r.width / 40, '#a56f3f');
            }
            stroke(ctx, [[-r.width / 2, 0.04], [r.width / 2, 0.04]], 0.05, '#e6d2a6');
        },
        pad(ctx, r, light, pixel, time) {
            const since = time - (r.fired ?? -9), up = since < 0.5 ? 0.5 * Math.exp(-7 * since) * Math.cos(26 * since) : 0;
            const top = 0.06 + Math.max(-0.05, up), points = [];
            for (let i = 0; i <= 12; ++i) points.push([(i % 2 ? 0.2 : -0.2), -0.1 + (top + 0.1) * i / 12]);
            stroke(ctx, points, 0.045, '#8b989d');
            ctx.beginPath(); ctx.roundRect(-0.62, -0.15, 1.24, 0.1, 0.03); ctx.fillStyle = '#4d585d'; ctx.fill();
            ctx.beginPath(); ctx.roundRect(-0.68, top, 1.36, 0.12, 0.05);
            ctx.fillStyle = gradient(ctx, 0, top + 0.12, 0, top, '#f3705c', '#a92c1d'); ctx.fill();
        },
        belt(ctx, r, light, pixel, time) {
            const h = r.height / 2, w = r.width / 2, speed = r.body.getSurfaceSpeed();
            block(ctx, r, h, '#2b3236');
            for (let x = -w + h; x <= w - h + 0.01; x += (r.width - 2 * h) / 12) {
                disc(ctx, x, 0, h * 0.72, '#8b989d');
                const a = -speed * time / h;
                stroke(ctx, [[x - 0.5 * h * Math.cos(a), -0.5 * h * Math.sin(a)], [x + 0.5 * h * Math.cos(a), 0.5 * h * Math.sin(a)]], 0.025, '#4d585d');
            }
            const shift = ((speed * time) % 0.5 + 0.5) % 0.5;
            ctx.fillStyle = '#e2b13c';
            for (let x = -w + 0.1 + shift; x < w - 0.2; x += 0.5) ctx.fillRect(x, h - 0.045, 0.2, 0.045);
        },
        weight(ctx, r) {
            const R = r.radius, g = ctx.createRadialGradient(-0.35 * R, 0.4 * R, 0.05 * R, 0, 0, R);
            g.addColorStop(0, '#a9b6bc'); g.addColorStop(0.4, '#59646a'); g.addColorStop(1, '#23282b');
            disc(ctx, 0, 0, R, g);
            ctx.lineWidth = 0.08 * R; ctx.strokeStyle = 'rgba(12,16,18,.4)'; ctx.beginPath(); ctx.arc(0, 0, 0.72 * R, 0.4, 2.7); ctx.stroke();
        },
        barrel(ctx, r) {
            const w = r.width / 2, h = r.height / 2;
            ctx.beginPath(); ctx.moveTo(-w * 0.82, -h); ctx.quadraticCurveTo(-w * 1.12, 0, -w * 0.82, h); ctx.lineTo(w * 0.82, h); ctx.quadraticCurveTo(w * 1.12, 0, w * 0.82, -h); ctx.closePath();
            ctx.fillStyle = gradient(ctx, -w, 0, w, 0, '#8e241a', '#e2543f', '#f0917f', '#c23a30', '#7a1d14'); ctx.fill();
            for (const y of [-0.55, 0.55]) stroke(ctx, [[-w * 0.9, y * h], [w * 0.9, y * h]], 0.07, '#39434a');
            ctx.fillStyle = '#ffe7a8';
            ctx.beginPath(); ctx.moveTo(0, 0.18); ctx.quadraticCurveTo(0.17, 0, 0.09, -0.1); ctx.quadraticCurveTo(0, -0.17, -0.09, -0.1); ctx.quadraticCurveTo(-0.17, 0, 0, 0.18); ctx.fill();
        },
        plunger(ctx, r) {
            const drop = r.pressed ? 0.2 : 0;
            stroke(ctx, [[0, 0], [0, 0.42 - drop]], 0.06, '#8b989d');
            stroke(ctx, [[-0.2, 0.42 - drop], [0.2, 0.42 - drop]], 0.09, '#39434a');
            ctx.beginPath(); ctx.roundRect(-0.35, -0.25, 0.7, 0.42, 0.05); ctx.fillStyle = gradient(ctx, 0, 0.2, 0, -0.25, '#e2543f', '#8e241a'); ctx.fill();
            disc(ctx, 0.2, -0.04, 0.05, r.pressed ? '#ffe45e' : '#5a1610');
        },
        coin(ctx, r, light, pixel, time) {
            const turn = Math.cos(3 * time + r.x), wide = Math.max(Math.abs(turn), 0.12), y = 0.05 * Math.sin(2.4 * time + r.x);
            ctx.save(); ctx.translate(0, y); ctx.scale(wide, 1);
            disc(ctx, 0, 0, 0.29, '#a8690f');
            disc(ctx, 0, 0, 0.265, gradient(ctx, -0.2, 0.25, 0.2, -0.25, '#fff1b0', '#f6c23c', '#c98412'));
            ctx.lineWidth = 0.025; ctx.strokeStyle = '#b8780f'; ctx.beginPath(); ctx.arc(0, 0, 0.19, 0, TAU); ctx.stroke();
            // A little horn on the face.
            ctx.beginPath(); ctx.arc(0.02, -0.02, 0.1, 0.3, 3.3); ctx.lineWidth = 0.055; ctx.strokeStyle = '#a8690f'; ctx.stroke();
            ctx.restore();
        },
        flag(ctx, r, light, pixel, time) {
            stroke(ctx, [[0, -1.5], [0, 1.6]], 0.09, '#dfe5e7'); disc(ctx, 0, 1.65, 0.1, '#e2b13c');
            const wave = x => 0.08 * Math.sin(4 * time - 4 * x) * x;
            ctx.beginPath();
            for (let x = 0; x <= 1.31; x += 0.13) ctx.lineTo(x + 0.04, 1.5 + wave(x));
            for (let x = 1.3; x >= -0.01; x -= 0.13) ctx.lineTo(x + 0.04, 0.65 + wave(x));
            ctx.closePath();
            ctx.fillStyle = gradient(ctx, 0, 0, 1.3, 0, '#b8332a', '#f0705c', '#d9463b'); ctx.fill();
            disc(ctx, 0.62, 1.07 + wave(0.6), 0.2, '#fbf6ea');
        },
        // The far bank, behind everything in the water.
        basin(ctx, r, light, pixel, time, dark, scene) {
            const {floor, bottom, at} = scene.water, level = at(time);
            ctx.save();
            ctx.beginPath(); ctx.rect(floor[0][0], bottom, floor[floor.length - 1][0] - floor[0][0], level - bottom); ctx.clip();
            ctx.beginPath();
            for (const [x, y] of floor) ctx.lineTo(x, y);
            ctx.closePath();
            ctx.fillStyle = dark ? gradient(ctx, 0, level, 0, bottom, '#27506f', '#101f3d') : gradient(ctx, 0, level, 0, bottom, '#9fd6df', '#3f86a4');
            ctx.fill();
            ctx.restore();
        },
        post(ctx, r, light, pixel, time, dark, scene) {
            const passed = scene.game.checkpoint >= r.index;
            stroke(ctx, [[0, 0], [0, 1.25]], 0.09, '#6e4a34'); disc(ctx, 0, 1.28, 0.07, '#4a3a34');
            const lift = passed ? 0 : -0.55;
            ctx.beginPath(); ctx.moveTo(0.03, 1.2 + lift); ctx.lineTo(0.6, 1.0 + lift + 0.03 * Math.sin(4 * time)); ctx.lineTo(0.03, 0.8 + lift); ctx.closePath();
            ctx.fillStyle = passed ? '#1f9f8d' : '#9aa6ab'; ctx.fill();
        },
        planet(ctx, r) {
            const R = r.radius, seed = Math.round(r.x * 10), base = R > 1 ? ['#8fd0a0', '#3d8f7d', '#173f55'] : ['#f1c08a', '#c9734a', '#5a2a3a'];
            const g = ctx.createRadialGradient(-0.4 * R, 0.5 * R, 0.1 * R, 0, 0, 1.05 * R);
            base.forEach((color, i) => g.addColorStop(i / 2, color));
            disc(ctx, 0, 0, R, g);
            ctx.save(); ctx.beginPath(); ctx.arc(0, 0, R, 0, TAU); ctx.clip();
            for (let i = 0; i < 9; ++i) {
                const a = noise(seed + i) * TAU, d = R * Math.sqrt(noise(seed + i + 20)) * 0.9, q = R * (0.08 + 0.13 * noise(seed + i + 40));
                oval(ctx, d * Math.cos(a), d * Math.sin(a), q, q * 0.85, 0, 'rgba(12,30,44,.2)');
                oval(ctx, d * Math.cos(a) + 0.12 * q, d * Math.sin(a) - 0.14 * q, q * 0.8, q * 0.68, 0, 'rgba(255,255,255,.08)');
            }
            ctx.restore();
        },
        moon(ctx, r) {
            const g = ctx.createRadialGradient(-0.4 * r.radius, 0.5 * r.radius, 0, 0, 0, r.radius);
            g.addColorStop(0, '#ffffff'); g.addColorStop(0.5, '#cfd2dc'); g.addColorStop(1, '#6d7188');
            disc(ctx, 0, 0, r.radius, g);
        },
        gear(ctx, r) {
            const R = r.radius, teeth = r.teeth, root = R - 0.09, tip = R + 0.075, half = Math.PI / teeth;
            ctx.beginPath();
            for (let i = 0; i < teeth; ++i) {
                const a = i * 2 * half;
                for (const [d, t] of [[root, -0.56], [tip, -0.26], [tip, 0.26], [root, 0.56]]) ctx.lineTo(d * Math.cos(a + t * half), d * Math.sin(a + t * half));
            }
            ctx.closePath();
            for (let k = 0; k < 5; ++k) {
                const a = k * TAU / 5, d = 0.56 * R, q = 0.2 * R;
                ctx.moveTo(d * Math.cos(a) + q, d * Math.sin(a)); ctx.arc(d * Math.cos(a), d * Math.sin(a), q, 0, TAU, true);
            }
            const brass = R > 1.5 ? ['#f0d28a', '#c08a36', '#7d5418'] : ['#d5dde0', '#8b989d', '#4d585d'];
            const c = Math.cos(-r.a), s = Math.sin(-r.a), lx = -0.6 * c - 0.8 * s, ly = -0.6 * s + 0.8 * c;
            ctx.fillStyle = gradient(ctx, lx * R, ly * R, -lx * R, -ly * R, ...brass); ctx.fill('evenodd');
            ctx.lineWidth = 0.025; ctx.strokeStyle = 'rgba(20,16,10,.55)'; ctx.stroke();
            ctx.beginPath(); ctx.arc(0, 0, 0.86 * R, 0, TAU); ctx.lineWidth = 0.03; ctx.strokeStyle = 'rgba(255,255,255,.3)'; ctx.stroke();
            disc(ctx, 0, 0, 0.2 * R, brass[2]); disc(ctx, 0, 0, 0.1 * R, brass[0]);
        },
        sheave(ctx, r) {
            disc(ctx, 0, 0, r.radius, '#4d585d'); disc(ctx, 0, 0, 0.78 * r.radius, '#c08a36'); disc(ctx, 0, 0, 0.3 * r.radius, '#39434a');
        },
    };

    // Flashes, rings and sparks, over everything.
    function effects(ctx, view, zoom, scene, toScreen) {
        for (const b of scene.blasts) {
            const t = (scene.sceneTime - b.time) / 0.45;
            if (t < 0 || t > 1) continue;
            const at = toScreen(b), reach = b.radius * zoom * (0.25 + 0.75 * Math.sqrt(t)), g = ctx.createRadialGradient(at.x, at.y, 0, at.x, at.y, reach);
            g.addColorStop(0, `rgba(255,248,214,${0.95 * (1 - t)})`); g.addColorStop(0.35, `rgba(255,190,84,${0.7 * (1 - t)})`);
            g.addColorStop(0.75, `rgba(226,84,48,${0.3 * (1 - t)})`); g.addColorStop(1, 'rgba(226,84,48,0)');
            disc(ctx, at.x, at.y, reach, g);
            ctx.beginPath(); ctx.arc(at.x, at.y, reach * 0.94, 0, TAU);
            ctx.lineWidth = 5 * (1 - t); ctx.strokeStyle = `rgba(255,255,255,${0.7 * (1 - t)})`; ctx.stroke();
        }
        for (const p of scene.particles || []) {
            const at = toScreen(p);
            ctx.globalAlpha = 1 - p.age / p.life;
            disc(ctx, at.x, at.y, Math.max(1, p.size * zoom * (1 - 0.5 * p.age / p.life)), p.color);
        }
        ctx.globalAlpha = 1;
    }

    root.PlaygroundGameArt = {PAINT, BACKDROPS: {mountains, space}, water, effects};
})(window);
