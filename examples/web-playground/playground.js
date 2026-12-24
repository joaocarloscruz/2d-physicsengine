// Browser front end for the web playground: camera, input, readings and the
// animation-frame loop. Drawing lives in renderer.js. Simulation logic lives in scenes.js,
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
    const FIRST_SCENE = 'Goat Run';
    const GAME_HEIGHT = 13; // metres shown while the camera follows someone
    const ACTIONS = {' ': 'jump', arrowup: 'jump', w: 'jump', arrowdown: 'drop', s: 'drop'};
    const TRAIL_POINTS = 120;
    const CHART_SECONDS = 8, CHART_INTERVAL = 1 / 30;
    const CHART_COLORS = {};
    const THUMB = {width: 116, height: 72, steps: 50};
    const renderer = window.PlaygroundRenderer.createRenderer();
    const darkTheme = matchMedia('(prefers-color-scheme: dark)');

    // The chart needs resolved colours; an element resolves light-dark() for us.
    function readTheme() {
        const forced = document.documentElement.dataset.theme;
        renderer.setDark(forced ? forced === 'dark' : darkTheme.matches);
        const probe = document.createElement('i');
        document.body.appendChild(probe);
        for (const name of ['motion', 'height', 'springs', 'ink', 'line']) {
            probe.style.color = `var(--${name})`;
            CHART_COLORS[name] = getComputedStyle(probe).color;
        }
        probe.remove();
        if (state.scene) drawThumbnails();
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
        state.framed = true;
        if (state.scene && state.scene.focus) {
            Object.assign(state.camera, state.scene.focus(), {zoom: Math.max(MIN_ZOOM, Math.min(height / GAME_HEIGHT, width / 11))});
            return;
        }
        const zoom = Math.min(FIT_MAX_ZOOM, width / ARENA.width, height / (ARENA.top - ARENA.bottom));
        // Spare height goes mostly above, so that things stand low in the view.
        const spare = Math.max(height / zoom - (ARENA.top - ARENA.bottom), 0);
        Object.assign(state.camera, {x: 0, y: (ARENA.top + ARENA.bottom) / 2 + 0.36 * spare, zoom: Math.max(MIN_ZOOM, zoom)});
    }

    // Glides after whoever the scene is about, ahead of the way they run.
    function followFocus(seconds) {
        const target = state.scene.focus(), blend = 1 - Math.exp(-5 * seconds), c = state.camera;
        if (Math.hypot(target.x - c.x, target.y - c.y) > 14) Object.assign(c, target);
        c.x += blend * (target.x - c.x);
        c.y += blend * (target.y - c.y);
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
        $('drive').classList.toggle('keys', Boolean(next.press)); // a mouse has a keyboard beside it
        $('jump').hidden = !next.press;
        $('score').hidden = !next.game;
        $('energy').hidden = Boolean(next.game);
        $('won').hidden = true;
        for (const button of document.querySelectorAll('#scenes button')) {
            const current = Number(button.dataset.scene) === index;
            button.setAttribute('aria-pressed', String(current));
            if (current) button.scrollIntoView({block: 'nearest', inline: 'center'});
        }
        document.title = `${Playground.SCENES[index].name} \u00b7 Physics playground`;
        describeScene();
        state.lastHud = 0;
    }

    // Heading, formula and the empty theory table of the current scene.
    function describeScene() {
        const {lab} = state.scene, definition = Playground.SCENES[state.sceneIndex];
        $('title').textContent = lab ? lab.title : definition.name;
        // Constant markup from labs.js, never user input.
        $('formula').innerHTML = lab ? `<math display="block">${lab.math}</math>` : '';
        $('formula').setAttribute('aria-label', lab ? lab.formula : '');
        $('formula').hidden = !lab;
        $('note').textContent = lab ? lab.note : definition.description + (definition.controls ? ` ${definition.controls}.` : '');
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
    const sceneDrives = () => /^Left/.test(Playground.SCENES[state.sceneIndex].controls || '');

    function buildSceneButtons() {
        // The opening scene leads its shelf; the rest keep their key order.
        const groups = [['Theory against engine', true], ['Scenes', false]];
        for (const [title, lab] of groups) {
            const heading = document.createElement('h2'), shelf = document.createElement('div');
            heading.textContent = title;
            shelf.className = 'shelf';
            if (lab) $('scenes').append(heading, shelf); else $('scenes').prepend(heading, shelf);
            Playground.SCENES.forEach((scene, index) => {
                if (Boolean(scene.lab) !== lab) return;
                const button = document.createElement('button'), name = document.createElement('span');
                button.type = 'button';
                button.dataset.scene = String(index);
                button.title = scene.description + (sceneKey(index) ? ` (${sceneKey(index)})` : '');
                button.setAttribute('aria-pressed', 'false');
                name.textContent = scene.name;
                const picture = document.createElement('canvas');
                picture.setAttribute('aria-hidden', 'true');
                button.append(picture, name);
                if (scene.name === FIRST_SCENE) shelf.prepend(button); else shelf.append(button);
            });
        }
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

    // Pictures for the scene list: each scene is built, run for a moment, drawn
    // and disposed, one per task so that the page stays responsive.
    let thumbnailRun = 0;
    function drawThumbnails() {
        const run = ++thumbnailRun, buttons = [...document.querySelectorAll('#scenes button')];
        const next = () => {
            const button = buttons.shift();
            if (!button || run !== thumbnailRun || state.failed) return;
            const index = Number(button.dataset.scene), picture = button.querySelector('canvas');
            const {width, height, steps} = THUMB, dpr = 2;
            picture.width = width * dpr;
            picture.height = height * dpr;
            const scene = Playground.createScene(state.physics, index);
            try {
                for (let i = 0; i < (Playground.SCENES[index].previewSteps || steps); ++i) scene.stepOnce();
                const context = picture.getContext('2d');
                context.scale(dpr, dpr);
                const at = scene.focus ? {x: 5.4, y: 2.6, zoom: height / 8} : {x: 0, y: 0.3, zoom: height / 12.4};
                renderer.draw(context, {...at, width, height}, scene, 1,
                    {plain: true, guides: scene.lab && scene.lab.guides});
            } finally {
                scene.dispose();
            }
            setTimeout(next, 0);
        };
        setTimeout(next, 0);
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
        if (matchMedia('(max-width: 1040px)').matches) {
            const open = $('side').classList.toggle('open');
            $('readingsButton').setAttribute('aria-expanded', String(open));
        } else {
            document.body.classList.toggle('wide');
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
        $('pause').setAttribute('aria-label', $('pauseLabel').textContent);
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
            } else if (state.scene.tap) state.scene.tap(world.x, world.y);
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
        // A game takes its keys first: Space jumps there, and P pauses anywhere.
        if (state.scene.press && ACTIONS[key] && !event.shiftKey) {
            if (!event.repeat && !state.paused) state.scene.press(ACTIONS[key]);
            state.framed = true;
            event.preventDefault();
            return;
        }
        const scene = sceneForKey(key);
        const pan = PAN_STEP_PIXELS / state.camera.zoom;
        // Tab must keep moving the focus for people who navigate by keyboard.
        if (key === 'tab' && document.activeElement !== document.body) return;
        if (key.startsWith('arrow') && (event.shiftKey || !sceneDrives() || key === 'arrowup' || key === 'arrowdown')) state.framed = false;
        // In a scene with a vehicle, Left/Right drive it; Shift+arrows still pan.
        const panHorizontally = event.shiftKey || !sceneDrives();
        if (key === 'a' || key === 'd' || ((key === 'arrowleft' || key === 'arrowright') && !event.shiftKey)) {
            state.keys.add(key);
            if (state.scene.focus) state.framed = true;
        }
        if (key === 'arrowleft' && panHorizontally) state.camera.x -= pan;
        else if (key === 'arrowright' && panHorizontally) state.camera.x += pan;
        else if (key === 'arrowleft' || key === 'arrowright') { /* drive: handled each frame */ }
        else if (key === 'arrowup') state.camera.y += pan;
        else if (key === 'arrowdown') state.camera.y -= pan;
        else if (event.repeat) return;
        else if (scene >= 0 && scene < Playground.SCENES.length) loadScene(scene, true);
        else if (key === ' ' || key === 'p') togglePause();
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
    window.addEventListener('keyup', event => {
        const key = event.key.toLowerCase();
        state.keys.delete(key);
        if (state.scene && state.scene.release && ACTIONS[key]) state.scene.release(ACTIONS[key]);
    });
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
    $('jump').addEventListener('contextmenu', event => event.preventDefault());
    $('jump').addEventListener('pointerdown', event => {
        $('jump').setPointerCapture(event.pointerId);
        if (!state.paused) state.scene.press('jump');
        state.framed = true;
    });
    for (const type of ['pointerup', 'pointercancel']) $('jump').addEventListener(type, () => state.scene.release('jump'));
    $('again').addEventListener('click', () => loadScene(state.sceneIndex, true));
    $('scenes').addEventListener('click', event => {
        const button = event.target.closest('button[data-scene]');
        if (button) loadScene(Number(button.dataset.scene), true);
    });
    const stageSize = new ResizeObserver(resize);
    stageSize.observe(canvas);
    darkTheme.addEventListener('change', readTheme);
    const themeChange = new MutationObserver(readTheme);
    themeChange.observe(document.documentElement, {attributes: true, attributeFilter: ['data-theme']});

    // ---- drawing --------------------------------------------------------------

    // Time shown on screen: the drawn poses lag the newest step by 1 - alpha.
    const shownTime = () => Math.max(state.scene.sceneTime - (1 - state.alpha) * state.scene.fixedTimeStep, 0);
    const theoryHolds = () => state.scene.lab && (state.scene.lab.settles || !state.scene.disturbed);

    function recordTrails() {
        if (state.paused) return;
        for (const r of state.scene.bodies) {
            if (r.isStatic && !r.front) continue;
            const trail = r.trail || (r.trail = []);
            trail.push(Playground.renderPose(r, state.alpha));
            if (trail.length > TRAIL_POINTS) trail.shift();
        }
    }

    function draw() {
        const dpr = canvas.width / Math.max(canvas.clientWidth, 1), {scene} = state;
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        if (state.trails) recordTrails();
        const holds = theoryHolds();
        renderer.draw(ctx, {...state.camera, ...viewSize()}, scene, state.alpha, {
            guides: holds ? scene.lab.guides : null, ghosts: holds ? scene.lab.ghosts(shownTime()) : null,
            trails: state.trails, velocity: state.velocity, selected: state.selected,
        });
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
        c.strokeStyle = CHART_COLORS.line;
        c.lineWidth = 1;
        c.beginPath();
        for (let second = Math.ceil(start); second < start + CHART_SECONDS; ++second) {
            const px = Math.round((second - start) / CHART_SECONDS * width) + 0.5;
            c.moveTo(px, 0); c.lineTo(px, height);
        }
        for (const part of [0.25, 0.5, 0.75]) { const py = Math.round(height * part) + 0.5; c.moveTo(0, py); c.lineTo(width, py); }
        c.stroke();
        const layers = [['height', () => 0, e => e.potential], ['motion', e => e.potential, e => e.potential + e.kinetic],
            ['springs', e => e.potential + e.kinetic, total]];
        for (const [color, low, high] of layers) {
            c.beginPath();
            for (const e of energy) c.lineTo(x(e), y(high(e)));
            for (let i = energy.length - 1; i >= 0; --i) c.lineTo(x(energy[i]), y(low(energy[i])));
            c.fillStyle = CHART_COLORS[color];
            c.fill();
        }
        c.beginPath();
        for (const e of energy) c.lineTo(x(e), y(total(e)));
        c.lineWidth = 2;
        c.lineJoin = 'round';
        c.strokeStyle = CHART_COLORS.ink;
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

    const clock = seconds => `${Math.floor(seconds / 60)}:${(seconds % 60).toFixed(1).padStart(4, '0')}`;
    function updateScore(game) {
        $('coins').textContent = `${game.coins} of ${game.total}`;
        $('clock').textContent = clock(game.time);
        if (!game.done || !$('won').hidden) return;
        $('won').querySelector('strong').textContent = `Home in ${clock(game.time)}`;
        $('won').querySelector('p').textContent = `${game.coins} of ${game.total} coins, ${game.falls === 0 ? 'no falls' : game.falls === 1 ? '1 fall' : `${game.falls} falls`}.`;
        $('won').hidden = false;
    }

    function updateHud(now) {
        if (now - state.lastHud < 100) return;
        state.lastHud = now;
        const {scene} = state, e = scene.energy();
        if (scene.game) updateScore(scene.game);
        if (scene.lab) updateLab(scene.lab);
        $('total').textContent = joules(e.kinetic + e.potential + e.spring);
        for (const part of ['kinetic', 'potential', 'spring']) $(part).textContent = joules(e[part]);
        $('springPart').hidden = !scene.joints.some(j => j.kind === 'spring');
        const picked = state.selected;
        $('body').hidden = !picked;
        if (picked) {
            const v = picked.body.getVelocity();
            $('bodyName').textContent = picked.name || {circle: 'Ball', box: 'Box', capsule: 'Capsule', compound: 'Cut-out'}[picked.kind];
            $('bodyMass').textContent = `${picked.body.getMass().toFixed(2)} kg`;
            $('bodySpeed').textContent = `${Math.hypot(v.x, v.y).toFixed(2)} m/s`;
            $('bodySpin').textContent = `${picked.body.getAngularVelocity().toFixed(2)} rad/s`;
        }
        const facts = [`${scene.bodies.filter(r => !r.isStatic).length} moving bodies`, `${scene.jointCount} joint${scene.jointCount === 1 ? '' : 's'}`,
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
                if (state.framed && state.scene.focus) followFocus(Math.min(elapsed, 0.1));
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
        readTheme();
        resize();
        buildSceneButtons();
        loadScene(Playground.SCENES.findIndex(scene => scene.name === FIRST_SCENE), true);
        drawThumbnails();
        // For debugging from the console: the scene, and a summary of the state.
        window.playgroundScene = () => state.scene;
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
