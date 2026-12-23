// Browser front end for the web playground: canvas renderer, camera, input,
// readings and the animation-frame loop. Simulation logic lives in scenes.js,
// the predictions of the lab scenes in labs.js.
(function () {
    'use strict';

    const Playground = window.PlaygroundScenes;
    const $ = id => document.getElementById(id);
    const canvas = $('view');
    const ctx = canvas.getContext('2d');
    const hud = $('hud');
    const banner = $('banner');

    const MIN_ZOOM = 10, MAX_ZOOM = 300, FIT_MAX_ZOOM = 90; // pixels per metre
    const MAX_BODIES = 500;
    // What the default view shows, in metres: the arena and a strip of ground.
    const ARENA = {width: 21.2, bottom: -5.8, top: 7.4};
    const PAN_STEP_PIXELS = 24;
    const SPEEDS = [[1, '1\u00d7'], [0.5, '\u00bd'], [0.25, '\u00bc'], [0.1, '\u2152']];
    const FIRST_SCENE = 'Pendulums';
    const TRAIL_POINTS = 120;
    const CHART_SECONDS = 8, CHART_INTERVAL = 1 / 30;
    const SPRING_TEETH = 8, SPRING_AMPLITUDE = 6; // pixels
    const COLORS = {};
    const COLOR_NAMES = ['paper', 'ink', 'soft', 'line', 'grid', 'solid', 'yellow', 'yellow-deep', 'red', 'red-deep', 'blue', 'blue-deep'];
    // Shape decides colour, and each body is two-tone so that its spin shows.
    const TONES = {circle: ['blue', 'blue-deep'], box: ['red', 'red-deep'], capsule: ['yellow', 'yellow-deep']};

    // Canvas needs resolved colours; an element resolves light-dark() for us.
    function readColors() {
        const probe = document.createElement('i');
        document.body.appendChild(probe);
        for (const name of COLOR_NAMES) {
            probe.style.color = `var(--${name})`;
            COLORS[name] = getComputedStyle(probe).color;
        }
        probe.remove();
    }

    const state = {
        physics: null,
        scene: null,
        sceneIndex: 0,
        paused: false,
        alpha: 1,
        camera: {x: 0, y: 0, zoom: 40},
        framed: true,             // the camera still shows the whole arena
        speed: 1,
        velocity: false,
        trails: false,
        selected: null,           // body record whose readings are shown
        energy: [],               // {t, kinetic, potential, spring} for the chart
        keys: new Set(),          // lower-case keys currently held, for driving
        driveButton: 0,           // -1 or 1 while an on-screen drive button is held
        pointer: null,            // last pointer position in CSS pixels, or null
        mode: null,               // 'drag' | 'pan' | 'pinch' while a button or finger is down
        contacts: new Map(),      // pointerId -> position, for the pointers driving the mode
        fps: 0,
        lastFrame: 0,
        lastHud: 0,
        failed: false,
    };

    function fail(message) {
        state.failed = true;
        banner.textContent = message;
        banner.classList.add('open');
    }

    // ---- camera ---------------------------------------------------------------

    const viewSize = () => ({width: canvas.clientWidth, height: canvas.clientHeight});

    function toWorld(px, py) {
        const {width, height} = viewSize(), c = state.camera;
        return {x: c.x + (px - width / 2) / c.zoom, y: c.y - (py - height / 2) / c.zoom};
    }

    function toScreen(point) {
        const {width, height} = viewSize(), c = state.camera;
        return {x: width / 2 + (point.x - c.x) * c.zoom, y: height / 2 - (point.y - c.y) * c.zoom};
    }

    function zoomAt(px, py, factor) {
        const c = state.camera;
        const before = toWorld(px, py);
        state.framed = false;
        c.zoom = Math.min(MAX_ZOOM, Math.max(MIN_ZOOM, c.zoom * factor));
        const after = toWorld(px, py);
        c.x += before.x - after.x;
        c.y += before.y - after.y;
    }

    // Shows the whole arena, as large as it fits.
    function frameArena() {
        const {width, height} = viewSize();
        const zoom = Math.min(FIT_MAX_ZOOM, width / ARENA.width, height / (ARENA.top - ARENA.bottom));
        // Spare height goes mostly above, so that things stand low in the view.
        const spare = Math.max(height / zoom - (ARENA.top - ARENA.bottom), 0);
        Object.assign(state.camera, {x: 0, y: (ARENA.top + ARENA.bottom) / 2 + 0.2 * spare, zoom: Math.max(MIN_ZOOM, zoom)});
        state.framed = true;
    }

    function resize() {
        const dpr = window.devicePixelRatio || 1;
        canvas.width = Math.max(1, Math.round(canvas.clientWidth * dpr));
        canvas.height = Math.max(1, Math.round(canvas.clientHeight * dpr));
        if (state.framed) frameArena();
    }

    // ---- scenes ---------------------------------------------------------------

    function loadScene(index, resetCamera) {
        const next = Playground.createScene(state.physics, index);
        if (state.scene) state.scene.dispose();
        state.scene = next;
        state.sceneIndex = index;
        state.alpha = 1;
        state.selected = null;
        state.energy.length = 0;
        if (resetCamera) frameArena();
        state.driveButton = 0;
        $('drive').classList.toggle('open', sceneDrives());
        for (const button of document.querySelectorAll('#scenes button')) {
            const current = Number(button.dataset.scene) === index;
            button.setAttribute('aria-pressed', String(current));
            if (current) button.scrollIntoView({block: 'nearest'});
        }
        $('pick').value = String(index);
        document.title = `${Playground.SCENES[index].name} \u00b7 Physics playground`;
        describeScene();
        state.lastHud = 0;
    }

    // Heading, formula and the empty theory table of the current scene.
    function describeScene() {
        const {lab} = state.scene, definition = Playground.SCENES[state.sceneIndex];
        $('title').textContent = lab ? lab.title : definition.name;
        $('formula').textContent = lab ? lab.formula : '';
        $('formula').hidden = !lab;
        $('note').textContent = lab ? lab.note : definition.description;
        $('results').hidden = !lab;
        const rows = $('results').tBodies[0];
        rows.replaceChildren();
        for (const row of lab ? lab.rows() : []) {
            const line = rows.insertRow();
            line.insertCell().textContent = row.name;
            const theory = line.insertCell();
            theory.textContent = row.theory.toFixed(3) + ' ';
            const unit = document.createElement('small');
            unit.textContent = row.unit;
            theory.append(unit);
            line.insertCell();
        }
    }

    // Keys 1-9 pick scenes 1-9; key 0 picks scene 10. Labs have no key.
    const sceneKey = index => index < 10 ? String((index + 1) % 10) : '';
    const sceneForKey = key => (key >= '0' && key <= '9' && key.length === 1)
        ? (key === '0' ? 9 : Number(key) - 1) : -1;

    // Right/D minus Left/A, while the scene has a vehicle to drive.
    function throttle() {
        const keys = state.keys;
        const held = (keys.has('arrowright') || keys.has('d') ? 1 : 0) - (keys.has('arrowleft') || keys.has('a') ? 1 : 0);
        return Math.max(-1, Math.min(1, held + state.driveButton));
    }
    const sceneDrives = () => Boolean(Playground.SCENES[state.sceneIndex].controls);

    function buildSceneButtons() {
        const groups = [['Theory against engine', true], ['Scenes', false]];
        for (const [title, lab] of groups) {
            const heading = document.createElement('h2');
            heading.textContent = title;
            const options = document.createElement('optgroup');
            options.label = title;
            $('scenes').append(heading);
            $('pick').append(options);
            Playground.SCENES.forEach((scene, index) => {
                if (Boolean(scene.lab) !== lab) return;
                const button = document.createElement('button');
                button.type = 'button';
                button.dataset.scene = String(index);
                button.title = scene.description;
                button.setAttribute('aria-pressed', 'false');
                button.textContent = scene.name;
                if (sceneKey(index)) {
                    const key = document.createElement('kbd');
                    key.textContent = sceneKey(index);
                    button.append(key);
                }
                $('scenes').append(button);
                options.append(new Option(scene.name, String(index)));
            });
        }
        $('pick').addEventListener('change', event => {
            loadScene(Number(event.target.value), true);
            event.target.blur(); // or the keys would keep changing the scene
        });
        for (const [value, label] of SPEEDS) {
            const button = document.createElement('button');
            button.type = 'button';
            button.textContent = label;
            button.dataset.speed = String(value);
            button.setAttribute('aria-label', value === 1 ? 'Real time' : `${value} times real time`);
            button.addEventListener('click', () => setSpeed(value));
            $('speeds').append(button);
        }
        setSpeed(1);
    }

    function setSpeed(value) {
        state.speed = value;
        for (const button of $('speeds').children) {
            button.setAttribute('aria-pressed', String(Number(button.dataset.speed) === value));
        }
    }

    function toggleOverlay(name) {
        state[name] = !state[name];
        $(name).setAttribute('aria-pressed', String(state[name]));
        if (name === 'trails') for (const r of state.scene.bodies) r.trail = null;
    }

    // Wide windows show the readings unless hidden; narrow ones open them on demand.
    function toggleReadings() {
        const side = $('side');
        if (matchMedia('(max-width: 1040px)').matches) {
            const open = side.classList.toggle('open');
            $('readingsButton').setAttribute('aria-expanded', String(open));
        } else {
            const hidden = side.style.display === 'none';
            side.style.display = hidden ? '' : 'none';
            document.body.style.gridTemplateColumns = hidden ? '' : '208px minmax(0, 1fr) 0';
        }
        resize();
    }

    function spawnShape(kind, world) {
        const scene = state.scene;
        if (scene.bodyCount >= MAX_BODIES) return;
        const at = world || (state.pointer ? toWorld(state.pointer.x, state.pointer.y)
            : {x: state.camera.x, y: state.camera.y});
        scene.spawn(kind, at.x, at.y);
        if (state.paused) { scene.readPoses(); scene.capturePrevious(); }
    }

    function togglePause() {
        state.paused = !state.paused;
        $('pauseLabel').textContent = state.paused ? 'Play' : 'Pause';
        $('pauseIcon').setAttribute('d', state.paused ? 'M3 1l12 7-12 7z' : 'M2 1h4v14H2zM10 1h4v14h-4z');
    }

    function stepOnce() {
        if (!state.paused) togglePause();
        state.scene.input.throttle = sceneDrives() ? throttle() : 0;
        state.scene.stepOnce();
        state.alpha = 1;
    }

    function toggleHelp(force) {
        const open = force === undefined ? !$('help').classList.contains('open') : force;
        $('help').classList.toggle('open', open);
        $('helpButton').setAttribute('aria-expanded', String(open));
    }

    // ---- input ----------------------------------------------------------------

    function localPoint(event) {
        const rect = canvas.getBoundingClientRect();
        return {x: event.clientX - rect.left, y: event.clientY - rect.top};
    }

    canvas.addEventListener('contextmenu', event => event.preventDefault());

    // Midpoint and separation of the two pinching fingers.
    function pinchGeometry() {
        const [a, b] = [...state.contacts.values()];
        return {x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, distance: Math.max(Math.hypot(b.x - a.x, b.y - a.y), 1)};
    }

    function panBy(dx, dy) {
        state.framed = false;
        state.camera.x -= dx / state.camera.zoom;
        state.camera.y += dy / state.camera.zoom;
    }

    canvas.addEventListener('pointerdown', event => {
        if (!state.scene) return;
        const p = localPoint(event);
        if (state.mode) {
            // A second finger turns a drag or pan into a pinch; anything else is ignored.
            if (event.pointerType !== 'touch' || state.contacts.size !== 1) return;
            canvas.setPointerCapture(event.pointerId);
            state.scene.endDrag();
            state.contacts.set(event.pointerId, p);
            state.mode = 'pinch';
            return;
        }
        canvas.setPointerCapture(event.pointerId);
        state.contacts.set(event.pointerId, p);
        state.pointer = p;
        state.mode = 'pan';
        if (event.button === 0) {
            const world = toWorld(p.x, p.y);
            const record = state.scene.pick(world.x, world.y);
            if (record) {
                state.scene.beginDrag(record, world.x, world.y);
                state.selected = record;
                state.mode = 'drag';
            }
        }
        canvas.classList.add('dragging');
    });

    canvas.addEventListener('pointermove', event => {
        const p = localPoint(event);
        if (!state.mode) { state.pointer = p; return; }
        const previous = state.contacts.get(event.pointerId);
        if (!previous) return;
        if (state.mode === 'pinch') {
            const before = pinchGeometry();
            state.contacts.set(event.pointerId, p);
            const after = pinchGeometry();
            panBy(after.x - before.x, after.y - before.y);
            zoomAt(after.x, after.y, after.distance / before.distance);
            state.pointer = {x: after.x, y: after.y};
            return;
        }
        state.contacts.set(event.pointerId, p);
        state.pointer = p;
        if (state.mode === 'drag') {
            const world = toWorld(p.x, p.y);
            state.scene.setDragTarget(world.x, world.y);
        } else {
            panBy(p.x - previous.x, p.y - previous.y);
        }
    });

    function endPointer(event) {
        if (!state.contacts.delete(event.pointerId)) return;
        if (state.contacts.size > 0) { state.mode = 'pan'; return; } // one pinching finger left
        if (state.scene) state.scene.endDrag();
        state.mode = null;
        canvas.classList.remove('dragging');
    }
    canvas.addEventListener('pointerup', endPointer);
    canvas.addEventListener('pointercancel', endPointer);
    canvas.addEventListener('pointerleave', () => { if (!state.mode) state.pointer = null; });

    canvas.addEventListener('wheel', event => {
        event.preventDefault();
        const p = localPoint(event);
        zoomAt(p.x, p.y, event.deltaY < 0 ? 1.1 : 1 / 1.1);
    }, {passive: false});

    window.addEventListener('keydown', event => {
        if (!state.scene || event.ctrlKey || event.metaKey || event.altKey) return;
        const key = event.key.toLowerCase();
        const scene = sceneForKey(key);
        const pan = PAN_STEP_PIXELS / state.camera.zoom;
        if (event.target.closest && event.target.closest('select')) return;
        // Tab must keep moving the focus for people who navigate by keyboard.
        if (key === 'tab' && document.activeElement !== document.body) return;
        if (key.startsWith('arrow') && (event.shiftKey || !sceneDrives() || key === 'arrowup' || key === 'arrowdown')) state.framed = false;
        // In a scene with a vehicle, Left/Right drive it; Shift+arrows still pan.
        const panHorizontally = event.shiftKey || !sceneDrives();
        if (key === 'a' || key === 'd' || ((key === 'arrowleft' || key === 'arrowright') && !event.shiftKey)) {
            state.keys.add(key);
        }
        if (key === 'arrowleft' && panHorizontally) state.camera.x -= pan;
        else if (key === 'arrowright' && panHorizontally) state.camera.x += pan;
        else if (key === 'arrowleft' || key === 'arrowright') { /* drive: handled each frame */ }
        else if (key === 'arrowup') state.camera.y += pan;
        else if (key === 'arrowdown') state.camera.y -= pan;
        else if (event.repeat) return;
        else if (scene >= 0 && scene < Playground.SCENES.length) loadScene(scene, true);
        else if (key === ' ') togglePause();
        else if (key === 'n' || key === '.') stepOnce();
        else if (key === 'r') loadScene(state.sceneIndex, false);
        else if (key === 'c') spawnShape('circle');
        else if (key === 'b') spawnShape('box');
        else if (key === 'k') spawnShape('capsule');
        else if (key === 's') setSpeed(SPEEDS[(SPEEDS.findIndex(x => x[0] === state.speed) + 1) % SPEEDS.length][0]);
        else if (key === 'v') toggleOverlay('velocity');
        else if (key === 't') toggleOverlay('trails');
        else if (key === 'tab' && !event.shiftKey) toggleReadings();
        else if (key === 'a' || key === 'd') { /* drive: handled each frame */ }
        else if (key === 'h') toggleHelp();
        else if (key === 'escape') toggleHelp(false);
        else return;
        event.preventDefault();
    });
    window.addEventListener('keyup', event => state.keys.delete(event.key.toLowerCase()));
    window.addEventListener('blur', () => { state.keys.clear(); state.driveButton = 0; });

    // Buttons must not keep focus, or Space would press them again.
    document.addEventListener('mousedown', event => {
        if (event.target.closest('button')) event.preventDefault();
    });
    $('pause').addEventListener('click', togglePause);
    $('step').addEventListener('click', () => stepOnce());
    $('reset').addEventListener('click', () => loadScene(state.sceneIndex, false));
    $('helpButton').addEventListener('click', () => toggleHelp());
    $('velocity').addEventListener('click', () => toggleOverlay('velocity'));
    $('trails').addEventListener('click', () => toggleOverlay('trails'));
    $('readingsButton').addEventListener('click', toggleReadings);
    for (const button of document.querySelectorAll('[data-spawn]')) {
        button.addEventListener('click', () => spawnShape(button.dataset.spawn,
            {x: state.camera.x + (Math.random() - 0.5) * 2, y: state.camera.y + 3}));
    }
    for (const button of document.querySelectorAll('[data-drive]')) {
        button.addEventListener('contextmenu', event => event.preventDefault());
        button.addEventListener('pointerdown', event => {
            button.setPointerCapture(event.pointerId);
            state.driveButton = Number(button.dataset.drive);
        });
        for (const type of ['pointerup', 'pointercancel']) {
            button.addEventListener(type, () => { state.driveButton = 0; });
        }
    }
    $('scenes').addEventListener('click', event => {
        const button = event.target.closest('button[data-scene]');
        if (button) loadScene(Number(button.dataset.scene), true);
    });
    const stageSize = new ResizeObserver(resize);
    stageSize.observe(canvas);
    matchMedia('(prefers-color-scheme: dark)').addEventListener('change', readColors);
    const themeChange = new MutationObserver(readColors);
    themeChange.observe(document.documentElement, {attributes: true, attributeFilter: ['data-theme']});

    // ---- drawing --------------------------------------------------------------

    function bodyPath(r) {
        ctx.beginPath();
        if (r.kind === 'circle') {
            ctx.arc(0, 0, r.radius, 0, 2 * Math.PI);
        } else if (r.kind === 'box') {
            ctx.rect(-r.width / 2, -r.height / 2, r.width, r.height);
        } else {
            // Capsule: a spine of half-length halfLength along the local x axis.
            ctx.arc(r.halfLength, 0, r.radius, -Math.PI / 2, Math.PI / 2);
            ctx.arc(-r.halfLength, 0, r.radius, Math.PI / 2, 1.5 * Math.PI);
            ctx.closePath();
        }
    }

    // World-space drawing: metres, y up, for everything except joint markers.
    function inBodyFrame(pose, paint) {
        const at = toScreen(pose), zoom = state.camera.zoom;
        ctx.save();
        ctx.translate(at.x, at.y);
        ctx.scale(zoom, -zoom);
        ctx.rotate(pose.a);
        paint(1 / zoom);
        ctx.restore();
    }

    function drawBody(r, dragged) {
        inBodyFrame(Playground.renderPose(r, state.alpha), pixel => {
            bodyPath(r);
            if (r.sensor) {
                const inside = state.scene.goal && state.scene.goal.inside;
                ctx.globalAlpha = inside ? 0.9 : 0.25;
                ctx.fillStyle = COLORS.yellow;
                ctx.fill();
                ctx.globalAlpha = 1;
                ctx.setLineDash([8 * pixel, 6 * pixel]);
                ctx.lineWidth = 2 * pixel;
                ctx.strokeStyle = COLORS.ink;
                ctx.stroke();
                return;
            }
            if (r.isStatic) {
                ctx.fillStyle = r.ghost ? COLORS.line : COLORS.solid;
                ctx.fill();
                return;
            }
            const [tone, deep] = TONES[r.kind];
            ctx.fillStyle = COLORS[tone];
            ctx.fill();
            // The darker half: half a disc, a triangle, or one end.
            ctx.save();
            ctx.clip();
            ctx.beginPath();
            if (r.kind === 'box') {
                ctx.moveTo(-r.width / 2, -r.height / 2);
                ctx.lineTo(r.width / 2, -r.height / 2);
                ctx.lineTo(r.width / 2, r.height / 2);
            } else if (r.kind === 'circle') {
                ctx.arc(0, 0, r.radius, Math.PI, 2 * Math.PI);
            } else {
                ctx.rect(0, -r.radius, r.halfLength + r.radius, 2 * r.radius);
            }
            ctx.fillStyle = COLORS[deep];
            ctx.fill();
            ctx.restore();
            bodyPath(r);
            ctx.lineWidth = (dragged || r === state.selected ? 3.5 : 1.25) * pixel;
            ctx.strokeStyle = dragged || r === state.selected ? COLORS.ink : COLORS.paper;
            ctx.stroke();
        });
    }

    function drawGrid() {
        const {width, height} = viewSize(), low = toWorld(0, height), high = toWorld(width, 0);
        const step = state.camera.zoom < 16 ? 5 : 1;
        ctx.lineWidth = 1;
        ctx.strokeStyle = COLORS.grid;
        ctx.beginPath();
        for (let x = Math.ceil(low.x / step) * step; x <= high.x; x += step) {
            const px = Math.round(toScreen({x, y: 0}).x) + 0.5;
            ctx.moveTo(px, 0); ctx.lineTo(px, height);
        }
        for (let y = Math.ceil(low.y / step) * step; y <= high.y; y += step) {
            const py = Math.round(toScreen({x: 0, y}).y) + 0.5;
            ctx.moveTo(0, py); ctx.lineTo(width, py);
        }
        ctx.stroke();
    }

    // The ground and walls run on past the view, so the arena has no far side.
    function drawEdge(r) {
        const {width, height} = viewSize();
        const from = toScreen({x: r.x - r.width / 2, y: r.y + r.height / 2}), to = toScreen({x: r.x + r.width / 2, y: 0});
        ctx.fillStyle = COLORS.solid;
        if (r.edge === 'floor') ctx.fillRect(0, from.y, width, Math.max(height - from.y, 0));
        else if (r.edge === 'left') ctx.fillRect(0, from.y, Math.max(to.x, 0), Math.max(height - from.y, 0));
        else ctx.fillRect(from.x, from.y, Math.max(width - from.x, 0), Math.max(height - from.y, 0));
    }

    // Time shown on screen: the drawn poses lag the newest step by 1 - alpha.
    const shownTime = () => Math.max(state.scene.sceneTime - (1 - state.alpha) * state.scene.fixedTimeStep, 0);
    const theoryHolds = () => state.scene.lab && (state.scene.lab.settles || !state.scene.disturbed);

    function drawTheory() {
        if (!theoryHolds()) return;
        ctx.strokeStyle = COLORS.soft;
        ctx.lineWidth = 2;
        ctx.setLineDash([3, 6]);
        for (const guide of state.scene.lab.guides) {
            ctx.beginPath();
            for (const point of guide) { const p = toScreen(point); ctx.lineTo(p.x, p.y); }
            ctx.stroke();
        }
        ctx.setLineDash([]);
    }

    // Where the theory puts each body now, drawn over the engine's body.
    function drawGhosts() {
        if (!theoryHolds()) return;
        for (const ghost of state.scene.lab.ghosts(shownTime())) {
            inBodyFrame(ghost, pixel => {
                bodyPath(ghost.record);
                ctx.lineWidth = (state.camera.zoom < 25 ? 1.5 : 2.5) * pixel;
                ctx.setLineDash(state.camera.zoom < 25 ? [3 * pixel, 3 * pixel] : [6 * pixel, 5 * pixel]);
                ctx.strokeStyle = COLORS.ink;
                ctx.stroke();
            });
        }
    }

    function drawTrails() {
        ctx.lineWidth = 2.5;
        ctx.lineJoin = 'round';
        for (const r of state.scene.bodies) {
            if (r.isStatic) continue;
            const pose = Playground.renderPose(r, state.alpha);
            const trail = r.trail || (r.trail = []);
            if (!state.paused) {
                trail.push(pose);
                if (trail.length > TRAIL_POINTS) trail.shift();
            }
            ctx.strokeStyle = COLORS[TONES[r.kind][0]];
            // Four pieces, fading toward the past.
            for (let part = 0; part < 4; ++part) {
                const from = Math.floor(trail.length * part / 4), to = Math.floor(trail.length * (part + 1) / 4);
                ctx.globalAlpha = 0.15 + 0.2 * part;
                ctx.beginPath();
                for (let i = from; i <= to && i < trail.length; ++i) { const p = toScreen(trail[i]); ctx.lineTo(p.x, p.y); }
                ctx.stroke();
            }
            ctx.globalAlpha = 1;
        }
    }

    // One arrow per moving body: 0.15 m long for each m/s.
    function drawVelocities() {
        ctx.strokeStyle = ctx.fillStyle = COLORS.ink;
        ctx.lineWidth = 2.5;
        for (const r of state.scene.bodies) {
            if (r.isStatic) continue;
            const v = r.body.getVelocity(), speed = Math.hypot(v.x, v.y);
            if (speed < 0.15) continue;
            const pose = Playground.renderPose(r, state.alpha), from = toScreen(pose);
            const to = toScreen({x: pose.x + 0.15 * v.x, y: pose.y + 0.15 * v.y});
            const ux = v.x / speed, uy = -v.y / speed;
            ctx.beginPath();
            ctx.moveTo(from.x, from.y);
            ctx.lineTo(to.x, to.y);
            ctx.stroke();
            ctx.beginPath();
            ctx.moveTo(to.x + 9 * ux, to.y + 9 * uy);
            ctx.lineTo(to.x - 5 * uy, to.y + 5 * ux);
            ctx.lineTo(to.x + 5 * uy, to.y - 5 * ux);
            ctx.fill();
        }
    }

    // A zig-zag between two screen points, for spring-like joints.
    function zigzag(a, b) {
        const dx = b.x - a.x, dy = b.y - a.y, length = Math.hypot(dx, dy);
        ctx.beginPath();
        ctx.moveTo(a.x, a.y);
        if (length >= 2 * SPRING_AMPLITUDE) {
            const nx = -dy / length, ny = dx / length;
            for (let i = 0; i < 2 * SPRING_TEETH; ++i) {
                const t = (i + 0.5) / (2 * SPRING_TEETH), offset = i % 2 === 0 ? SPRING_AMPLITUDE : -SPRING_AMPLITUDE;
                ctx.lineTo(a.x + dx * t + nx * offset, a.y + dy * t + ny * offset);
            }
        }
        ctx.lineTo(b.x, b.y);
        ctx.stroke();
    }

    function drawJoints() {
        const alpha = state.alpha;
        for (const j of state.scene.joints) {
            const a = toScreen(Playground.anchorPoint(j.a, j.localA, alpha));
            const b = toScreen(Playground.anchorPoint(j.b, j.localB, alpha));
            ctx.lineWidth = 2;
            ctx.strokeStyle = COLORS.ink;
            if (j.kind === 'wheel') {
                // The suspension stroke along the axis through the chassis anchor.
                const axis = j.joint.getAxis();
                const lower = j.joint.areLimitsEnabled() ? j.joint.getLowerLimit() : -0.3;
                const upper = j.joint.areLimitsEnabled() ? j.joint.getUpperLimit() : 0.3;
                const base = Playground.anchorPoint(j.a, j.localA, alpha);
                const low = toScreen({x: base.x + axis.x * lower, y: base.y + axis.y * lower});
                const high = toScreen({x: base.x + axis.x * upper, y: base.y + axis.y * upper});
                ctx.save();
                ctx.lineWidth = 7;
                ctx.strokeStyle = COLORS.line;
                ctx.beginPath();
                ctx.moveTo(low.x, low.y);
                ctx.lineTo(high.x, high.y);
                ctx.stroke();
                ctx.restore();
            }
            if (j.kind === 'spring') {
                zigzag(a, b);
            } else {
                ctx.beginPath();
                ctx.moveTo(a.x, a.y);
                ctx.lineTo(b.x, b.y);
                ctx.stroke();
            }
            // Round markers for revolute and wheel joints, hexagons for welds, squares otherwise.
            for (const p of [a, b]) {
                ctx.beginPath();
                if (j.kind === 'revolute' || j.kind === 'wheel') {
                    ctx.arc(p.x, p.y, 3.5, 0, 2 * Math.PI);
                } else if (j.kind === 'weld') {
                    for (let i = 0; i < 6; ++i) {
                        const t = i * Math.PI / 3;
                        ctx.lineTo(p.x + 3.5 * Math.cos(t), p.y + 3.5 * Math.sin(t));
                    }
                    ctx.closePath();
                } else {
                    ctx.rect(p.x - 3.5, p.y - 3.5, 7, 7);
                }
                ctx.fillStyle = COLORS.paper;
                ctx.fill();
                ctx.stroke();
            }
        }
    }

    function drawDragLine() {
        const drag = state.scene.drag;
        if (!drag) return;
        const from = toScreen(Playground.anchorPoint(drag.record, drag.localAnchor, state.alpha));
        const to = toScreen(drag.target);
        ctx.strokeStyle = COLORS.ink;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(from.x, from.y);
        ctx.lineTo(to.x, to.y);
        ctx.stroke();
    }

    function draw() {
        const dpr = canvas.width / Math.max(canvas.clientWidth, 1);
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        ctx.fillStyle = COLORS.paper;
        ctx.fillRect(0, 0, canvas.clientWidth, canvas.clientHeight);
        const scene = state.scene;
        const dragged = scene.drag && scene.drag.record;
        drawGrid();
        // Sensor zones first, then fixed bodies, so dynamic ones are never hidden behind them.
        for (const r of scene.bodies) if (r.sensor) drawBody(r, false);
        for (const r of scene.bodies) if (r.edge) drawEdge(r);
        for (const r of scene.bodies) if (r.isStatic && !r.sensor && !r.edge) drawBody(r, false);
        drawTheory();
        if (state.trails) drawTrails();
        for (const r of scene.bodies) if (!r.isStatic) drawBody(r, r === dragged);
        drawJoints();
        drawGhosts();
        if (state.velocity) drawVelocities();
        drawDragLine();
    }

    // ---- readings -------------------------------------------------------------

    const joules = value => value >= 1000 ? `${(value / 1000).toFixed(2)} kJ` : `${value.toFixed(1)} J`;

    function sampleEnergy() {
        const {energy, scene} = state, t = scene.sceneTime, last = energy[energy.length - 1];
        if (last && t - last.t < CHART_INTERVAL) return;
        energy.push({t, ...scene.energy()});
        while (energy[0].t < t - CHART_SECONDS) energy.shift();
    }

    // Stacked areas: motion, height and spring energy; the top edge is the total.
    function drawChart() {
        const chart = $('chart'), {energy} = state;
        const width = chart.clientWidth, height = chart.clientHeight, dpr = window.devicePixelRatio || 1;
        if (width === 0 || energy.length === 0) return;
        if (chart.width !== Math.round(width * dpr) || chart.height !== Math.round(height * dpr)) {
            chart.width = Math.round(width * dpr);
            chart.height = Math.round(height * dpr);
        }
        const c = chart.getContext('2d');
        c.setTransform(dpr, 0, 0, dpr, 0, 0);
        c.clearRect(0, 0, width, height);
        const total = e => e.kinetic + e.potential + e.spring;
        const top = Math.max(1, ...energy.map(total)) * 1.08, start = Math.max(0, state.scene.sceneTime - CHART_SECONDS);
        const x = e => (e.t - start) / CHART_SECONDS * width, y = value => height - 1 - value / top * (height - 4);
        const layers = [['blue', () => 0, e => e.potential], ['red', e => e.potential, e => e.potential + e.kinetic],
            ['yellow', e => e.potential + e.kinetic, total]];
        for (const [color, low, high] of layers) {
            c.beginPath();
            for (const e of energy) c.lineTo(x(e), y(high(e)));
            for (let i = energy.length - 1; i >= 0; --i) c.lineTo(x(energy[i]), y(low(energy[i])));
            c.fillStyle = COLORS[color];
            c.fill();
        }
        c.beginPath();
        for (const e of energy) c.lineTo(x(e), y(total(e)));
        c.lineWidth = 2.5;
        c.strokeStyle = COLORS.ink;
        c.stroke();
        c.beginPath();
        c.moveTo(0, height - 0.5);
        c.lineTo(width, height - 0.5);
        c.lineWidth = 1;
        c.stroke();
    }

    function updateLab(lab) {
        const holds = theoryHolds();
        const rows = $('results').tBodies[0].rows;
        if (!state.scene.disturbed || lab.settles) lab.rows().forEach((row, i) => {
            rows[i].cells[2].textContent = row.measured === null ? '\u2013' : row.measured.toFixed(3).replace(/^-(0\.0+)$/, '$1');
        });
        $('note').textContent = !holds ? 'You changed the setup, so the prediction no longer applies. Reset to compare again.'
            : state.scene.sceneTime > lab.validUntil ? 'The run is over. Reset to watch it again.' : lab.note;
    }

    function updateHud(now) {
        if (now - state.lastHud < 100) return;
        state.lastHud = now;
        const {scene} = state, e = scene.energy();
        if (scene.lab) updateLab(scene.lab);
        $('total').textContent = joules(e.kinetic + e.potential + e.spring);
        for (const part of ['kinetic', 'potential', 'spring']) $(part).textContent = joules(e[part]);
        $('springPart').hidden = !scene.joints.some(j => j.kind === 'spring');
        const picked = state.selected;
        $('body').hidden = !picked;
        if (picked) {
            const v = picked.body.getVelocity();
            $('bodyName').textContent = {circle: 'Circle', box: 'Box', capsule: 'Capsule'}[picked.kind];
            $('bodyMass').textContent = `${picked.body.getMass().toFixed(2)} kg`;
            $('bodySpeed').textContent = `${Math.hypot(v.x, v.y).toFixed(2)} m/s`;
            $('bodySpin').textContent = `${picked.body.getAngularVelocity().toFixed(2)} rad/s`;
        }
        const facts = [`${scene.bodies.filter(r => !r.isStatic).length} moving bodies`, `${scene.jointCount} joints`,
            `${scene.stepMilliseconds.toFixed(2)} ms per step`, `${state.fps.toFixed(0)} fps`];
        if (scene.status) facts.unshift(scene.status());
        $('hud').replaceChildren(...facts.map(fact => Object.assign(document.createElement('span'), {textContent: fact})));
        drawChart();
    }

    // ---- loop -----------------------------------------------------------------

    function frame(now) {
        if (state.failed) return;
        try {
            const elapsed = state.lastFrame ? (now - state.lastFrame) / 1000 : 0;
            state.lastFrame = now;
            if (elapsed > 0) {
                const instant = 1 / Math.max(elapsed, 1e-3);
                state.fps = state.fps === 0 ? instant : state.fps + 0.1 * (instant - state.fps);
            }
            if (!state.paused) {
                state.scene.input.throttle = sceneDrives() ? throttle() : 0;
                state.alpha = state.scene.advanceFrame(Math.min(elapsed, 0.1) * state.speed).alpha;
                state.scene.cull();
                if (state.selected && !state.scene.bodies.includes(state.selected)) state.selected = null;
                sampleEnergy();
            }
            draw();
            updateHud(now);
            requestAnimationFrame(frame);
        } catch (error) {
            console.error(error);
            fail('The simulation stopped: ' + (error && error.message ? error.message : String(error)));
        }
    }

    function start(physics) {
        state.physics = physics;
        readColors();
        resize();
        buildSceneButtons();
        loadScene(Playground.SCENES.findIndex(scene => scene.name === FIRST_SCENE), true);
        // Read-only view of the running state, for debugging from the console.
        window.playgroundDebug = () => ({
            scene: Playground.SCENES[state.sceneIndex].name, bodies: state.scene.bodyCount,
            joints: state.scene.jointCount, paused: state.paused, stepMs: state.scene.stepMilliseconds,
            fps: state.fps, sceneTime: state.scene.sceneTime, camera: {...state.camera},
            speed: state.speed, disturbed: state.scene.disturbed, rows: state.scene.lab ? state.scene.lab.rows() : [],
            mode: state.mode, dragging: Boolean(state.scene.drag), failed: state.failed,
            throttle: state.scene.input.throttle, status: state.scene.status ? state.scene.status() : '',
        });
        requestAnimationFrame(frame);
    }

    if (window.playgroundLoadFailed || typeof window.createPhysicsEngineModule !== 'function') {
        fail('Could not load physics_engine.js. Serve this folder over HTTP (for example ' +
            '"python -m http.server" from build-wasm/wasm) after building the WebAssembly target; ' +
            'opening the file directly cannot load the .wasm module.');
    } else {
        window.createPhysicsEngineModule().then(start).catch(error => {
            console.error(error);
            fail('Could not start the physics module: ' + (error && error.message ? error.message : String(error)));
        });
    }
}());
