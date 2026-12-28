// Browser test for the web playground page: rendering, layout, mouse, keyboard
// and touch. Needs Playwright (resolvable by require) and a built module.
//   node build-wasm/wasm/browser-test.cjs [screenshot-directory]
// PLAYWRIGHT_BROWSER is chromium (the default), firefox or webkit, the engine of
// Safari. PLAYWRIGHT_CHANNEL=chrome uses an installed Chrome instead of
// Playwright's own Chromium.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const http = require('node:http');
const path = require('node:path');
const playwright = require('playwright');

const engine = process.env.PLAYWRIGHT_BROWSER || 'chromium';

const root = fs.existsSync(path.join(__dirname, 'physics_engine.js'))
    ? __dirname : path.resolve(__dirname, '../../build-wasm/wasm');
const shots = process.argv[2];
const TYPES = {'.html': 'text/html', '.js': 'text/javascript', '.wasm': 'application/wasm',
    '.woff2': 'font/woff2'};

function serve() {
    const server = http.createServer((request, response) => {
        const name = path.basename(new URL(request.url, 'http://localhost').pathname);
        const file = path.join(root, name);
        if (!TYPES[path.extname(name)] || !fs.existsSync(file)) { response.writeHead(404).end(); return; }
        response.writeHead(200, {'Content-Type': TYPES[path.extname(name)]});
        fs.createReadStream(file).pipe(response);
    });
    return new Promise(resolve => server.listen(0, '127.0.0.1', () => resolve(server)));
}

const debug = page => page.evaluate(() => window.playgroundDebug());

async function open(browser, url, options, errors) {
    const context = await browser.newContext(options);
    const page = await context.newPage();
    page.on('pageerror', error => errors.push(String(error)));
    page.on('console', message => {
        // The browser asks for a favicon the page does not have.
        if (message.type() === 'error' && !message.location().url.endsWith('favicon.ico')) errors.push(message.text());
    });
    await page.goto(url);
    await page.waitForFunction(() => window.playgroundDebug && window.playgroundDebug().sceneTime > 0.2);
    return page;
}

// Counts canvas pixels in the colours of the bodies or the ground.
const drawnPixels = page => page.evaluate(() => {
    const canvas = document.getElementById('view');
    const {data} = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height);
    let count = 0;
    for (let i = 0; i < data.length; i += 4) if (Math.min(data[i], data[i + 1], data[i + 2]) < 100) ++count;
    return count;
});

// Every visible panel is inside the window and no two of them overlap.
async function checkLayout(page, label) {
    const problems = await page.evaluate(() => {
        const boxes = [...document.querySelectorAll('.panel, #stage')]
            .filter(e => getComputedStyle(e).display !== 'none')
            .map(e => ({id: e.id, r: e.getBoundingClientRect()}));
        const found = [];
        for (const {id, r} of boxes) {
            if (r.left < 0 || r.top < 0 || r.right > innerWidth + 0.5 || r.bottom > innerHeight + 0.5) found.push(`${id} leaves the window`);
        }
        for (let i = 0; i < boxes.length; ++i) for (let j = i + 1; j < boxes.length; ++j) {
            const a = boxes[i].r, b = boxes[j].r;
            if (a.left < b.right && b.left < a.right && a.top < b.bottom && b.top < a.bottom) found.push(`${boxes[i].id} covers ${boxes[j].id}`);
        }
        return found;
    });
    assert.deepEqual(problems, [], `${label} layout`);
}

async function testDesktop(browser, url, errors) {
    const page = await open(browser, url, {viewport: {width: 1280, height: 720}}, errors);
    assert.equal(await page.evaluate(() => document.fonts.check('16px "Instrument Sans"')), true, 'the typeface loads');
    for (let index = 0; index < 22; ++index) {
        // Only the first ten have a key.
        if (index < 10) await page.keyboard.press(String((index + 1) % 10));
        else await page.click(`[data-scene="${index}"]`);
        await page.waitForFunction(() => window.playgroundDebug().sceneTime > 0.5);
        const now = await debug(page);
        assert.ok(now.bodies > 3 && !now.failed, `scene ${index + 1} runs`);
        assert.ok(await drawnPixels(page) > 5000, `scene ${index + 1} draws`);
        await page.waitForTimeout(250); // let the HUD refresh
        await checkLayout(page, `desktop scene ${index + 1}`);
        if (shots) await page.screenshot({path: path.join(shots, `desktop-${index + 1}.png`)});
    }

    // A lab shows the engine's result next to the prediction, until the user interferes.
    await page.click('[data-scene="13"]');
    await page.waitForFunction(() => window.playgroundDebug().sceneTime > 2);
    await page.waitForTimeout(150);
    const cells = await page.$$eval('#results tbody tr', rows => rows.map(row => [...row.cells].map(cell => cell.textContent)));
    assert.equal(cells.length, 6);
    for (const [name, theory, engine] of cells) assert.equal(engine, theory.split(' ')[0], name);
    await page.keyboard.press('c');
    await page.waitForFunction(() => document.getElementById('note').textContent.startsWith('You changed'));

    // Slow motion: a tenth of the speed takes ten times as long.
    await page.click('[data-speed="0.1"]');
    const slow = await debug(page);
    await page.waitForTimeout(500);
    const passed = (await debug(page)).sceneTime - slow.sceneTime;
    assert.ok(passed > 0 && passed < 0.2, `slow motion ran ${passed} s in half a second`);
    await page.keyboard.press('s');
    assert.equal((await debug(page)).speed, 1, 'S goes round to real time');

    await page.keyboard.press('1');
    await page.keyboard.press('Space');
    const paused = await debug(page);
    await page.waitForTimeout(200);
    assert.equal((await debug(page)).sceneTime, paused.sceneTime, 'Space pauses');
    await page.keyboard.press('n');
    assert.ok((await debug(page)).sceneTime > paused.sceneTime, 'N steps once');
    await page.click('#pause');
    assert.equal((await debug(page)).paused, false, 'the Pause button resumes');

    // Spawn a box under the pointer, grab it and let it go.
    await page.mouse.move(900, 200);
    const before = (await debug(page)).bodies;
    await page.keyboard.press('Space');
    await page.keyboard.press('b');
    assert.equal((await debug(page)).bodies, before + 1, 'B spawns a box');
    await page.mouse.down();
    assert.equal((await debug(page)).mode, 'drag', 'the mouse grabs the spawned box');
    await page.waitForFunction(() => document.getElementById('bodyName').textContent === 'Box');
    await page.keyboard.press('Space');
    await page.mouse.move(700, 150, {steps: 5});
    await page.waitForTimeout(400);
    assert.equal((await debug(page)).dragging, true, 'the box stays grabbed');
    await page.mouse.up();
    assert.equal((await debug(page)).dragging, false, 'releasing the mouse drops it');

    // Empty space pans, the wheel zooms.
    const camera = (await debug(page)).camera;
    await page.mouse.move(640, 60);
    await page.mouse.down({button: 'right'});
    await page.mouse.move(740, 60);
    await page.mouse.up({button: 'right'});
    const panned = (await debug(page)).camera;
    assert.ok(Math.abs(panned.x - (camera.x - 100 / camera.zoom)) < 1e-6, 'right drag pans');
    await page.mouse.wheel(0, -100);
    await page.waitForFunction(zoom => window.playgroundDebug().camera.zoom > zoom, panned.zoom);
    await page.keyboard.press('h');
    assert.ok(await page.isVisible('#help'), 'H opens the help');
    await page.context().close();
}

// Goat Run with real keys: it opens first, runs, jumps and keeps its own Space.
async function testGame(browser, url, errors) {
    const page = await open(browser, url, {viewport: {width: 1280, height: 720}}, errors);
    const goat = () => page.evaluate(() => {
        const {goat, coins, done} = window.playgroundScene().game;
        return {x: goat.x, y: goat.y, grounded: goat.grounded, coins, done};
    });
    assert.equal((await debug(page)).scene, 'Goat Run');
    assert.equal(await page.isVisible('#energy'), false);
    await page.waitForFunction(() => window.playgroundScene().game.goat.grounded);
    const start = await goat(), camera = (await debug(page)).camera;
    await page.keyboard.down('ArrowRight');
    await page.waitForFunction(x => window.playgroundScene().game.goat.x > x + 2, start.x);
    await page.keyboard.down('Space');
    await page.waitForFunction(y => window.playgroundScene().game.goat.y > y + 1.5, start.y);
    await page.keyboard.up('Space');
    await page.keyboard.up('ArrowRight');
    assert.equal((await debug(page)).paused, false, 'Space jumps instead of pausing');
    assert.ok((await debug(page)).camera.x > camera.x + 1, 'the camera follows');
    await page.waitForFunction(() => window.playgroundScene().game.goat.grounded);
    await page.waitForTimeout(400);
    const rest = await goat();
    await page.waitForTimeout(200);
    assert.ok(Math.abs((await goat()).x - rest.x) < 1e-6, 'the goat stands still on the hill');
    await page.keyboard.press('p');
    assert.equal((await debug(page)).paused, true, 'P pauses');
    await page.keyboard.press('p');

    // The end of the level.
    await page.evaluate(() => window.playgroundScene().game.goat.controller.teleport({x: 122.4, y: 3}));
    await page.keyboard.down('d');
    await page.waitForSelector('#won:not([hidden])');
    await page.keyboard.up('d');
    assert.match(await page.textContent('#won'), /^Home in \d+:\d\d\.\d/);
    if (shots) await page.screenshot({path: path.join(shots, 'game-won.png')});
    await page.click('#again');
    assert.equal(await page.isVisible('#won'), false);
    assert.equal((await goat()).done, false, 'Run again starts over');

    // Demolition: a click on empty space is a blast.
    await page.click('[data-scene="20"]');
    await page.waitForFunction(() => window.playgroundDebug().sceneTime > 0.3);
    const joints = (await debug(page)).joints, box = await page.locator('#view').boundingBox();
    const {camera: c} = await debug(page);
    await page.mouse.click(box.x + box.width / 2 + (1.9 - c.x) * c.zoom, box.y + box.height / 2 - (-4 - c.y) * c.zoom);
    await page.waitForFunction(n => window.playgroundDebug().joints < n, joints);
    await page.context().close();
}

async function testTouch(browser, url, errors) {
    const page = await open(browser, url,
        {viewport: {width: 390, height: 844}, hasTouch: true, deviceScaleFactor: 1,
            ...(engine !== 'firefox' && {isMobile: true})}, errors); // Firefox has no such mode
    for (const [width, height] of [[844, 390], [768, 1024], [390, 844]]) {
        await page.setViewportSize({width, height});
        await page.tap('[data-scene="8"]');
        await page.waitForTimeout(400); // let the HUD refresh
        await checkLayout(page, `touch ${width}x${height}`);
        const {camera} = await debug(page);
        assert.ok(20 * camera.zoom <= width + 1e-6, `the arena fits ${width}x${height}`);
        if (shots) await page.screenshot({path: path.join(shots, `touch-${width}x${height}.png`)});
    }
    // Only Chromium can be sent fingers that stay down or move.
    if (engine !== 'chromium') {
        await page.tap('[data-scene="21"]');
        await page.waitForFunction(() => window.playgroundScene().game.goat.grounded);
        await page.tap('#jump');
        await page.waitForFunction(() => window.playgroundScene().game.goat.y > 0.8); // a tap is a small hop
        await page.context().close();
        return;
    }
    const client = await page.context().newCDPSession(page);
    const touch = (type, ...points) => client.send('Input.dispatchTouchEvent',
        {type, touchPoints: points.map(([x, y], id) => ({x, y, id}))});

    // Holding a drive button moves the car, and letting go stops the motor.
    const button = await page.locator('[data-drive="1"]').boundingBox();
    await touch('touchStart', [button.x + button.width / 2, button.y + button.height / 2]);
    await page.waitForFunction(() => window.playgroundDebug().throttle === 1);
    await page.waitForFunction(() => parseFloat(window.playgroundDebug().status.split('speed')[1]) > 0.5);
    await touch('touchEnd');
    await page.waitForFunction(() => window.playgroundDebug().throttle === 0);
    await page.tap('[data-scene="0"]');
    assert.equal(await page.isVisible('#drive'), false, 'other scenes have no drive buttons');

    // Goat Run has a jump button as well.
    await page.tap('[data-scene="21"]');
    await page.waitForFunction(() => window.playgroundScene().game.goat.grounded);
    if (shots) await page.screenshot({path: path.join(shots, 'touch-game.png')});
    const up = await page.locator('#jump').boundingBox();
    await touch('touchStart', [up.x + up.width / 2, up.y + up.height / 2]);
    await page.waitForFunction(() => window.playgroundScene().game.goat.y > 1.8);
    await touch('touchEnd');
    await page.tap('[data-scene="0"]');

    // The readings open below the simulation, which shrinks to make room.
    assert.equal(await page.isVisible('#side'), false);
    await page.tap('#readingsButton');
    assert.equal(await page.isVisible('#side'), true, 'the Readings button opens the panel');
    await checkLayout(page); // beside the simulation, not over it
    await page.tap('#readingsButton');

    // Spreading two fingers from 100 to 200 pixels doubles the zoom and keeps
    // the world point under their midpoint.
    const start = (await debug(page)).camera;
    const middle = await page.evaluate(() => {
        const view = document.getElementById('view'); // the page works with the rounded clientHeight
        return view.getBoundingClientRect().top + view.clientHeight / 2;
    });
    const worldAt = (camera, x, y) => ({x: camera.x + (x - 195) / camera.zoom, y: camera.y - (y - middle) / camera.zoom});
    const anchor = worldAt(start, 195, 200);
    await touch('touchStart', [145, 200]);
    await touch('touchStart', [145, 200], [245, 200]);
    assert.equal((await debug(page)).mode, 'pinch');
    for (let i = 1; i <= 5; ++i) await touch('touchMove', [145 - 10 * i, 200], [245 + 10 * i, 200]);
    await page.waitForTimeout(100);
    const zoomed = (await debug(page)).camera;
    assert.ok(Math.abs(zoomed.zoom / start.zoom - 2) < 1e-6, `pinch doubles the zoom (${zoomed.zoom / start.zoom})`);
    const held = worldAt(zoomed, 195, 200);
    assert.ok(Math.hypot(held.x - anchor.x, held.y - anchor.y) < 1e-6, 'pinch keeps its midpoint');

    // The finger left over pans without a jump.
    await touch('touchEnd', [95, 200]);
    assert.equal((await debug(page)).mode, 'pan', 'one finger left pans');
    assert.deepEqual((await debug(page)).camera, zoomed, 'lifting a finger does not move the camera');
    await touch('touchEnd');
    assert.equal((await debug(page)).mode, null);

    // A second finger releases a dragged body instead of moving it.
    await page.tap('#reset');
    await page.tap('#pause');
    await page.tap('[data-scene="1"]');
    await page.waitForTimeout(100); // draw the new scene
    const box = await page.evaluate(() => {
        const c = window.playgroundDebug().camera, canvas = document.getElementById('view');
        for (let y = 100; y < canvas.clientHeight - 100; y += 4) {
            const [r, g, b] = canvas.getContext('2d').getImageData(187, y, 1, 1).data;
            if (r - b > 50 && r > g) return {y: y + 4 + canvas.getBoundingClientRect().top, zoom: c.zoom};
        }
        return null;
    });
    assert.ok(box, 'the Tower scene shows a box above the panels');
    await touch('touchStart', [195, box.y]);
    assert.equal((await debug(page)).dragging, true, 'one finger drags a body');
    await touch('touchStart', [195, box.y], [300, 200]);
    const pinching = await debug(page);
    assert.equal(pinching.dragging, false, 'a second finger lets go of the body');
    assert.equal(pinching.mode, 'pinch');
    await touch('touchEnd');
    assert.equal((await debug(page)).mode, null, 'lifting both fingers ends the gesture');
    await page.context().close();
}

(async () => {
    if (shots) fs.mkdirSync(shots, {recursive: true});
    const server = await serve();
    const browser = await playwright[engine].launch({channel: engine === 'chromium' && process.env.PLAYWRIGHT_CHANNEL || undefined});
    const errors = [];
    try {
        const url = `http://127.0.0.1:${server.address().port}/playground.html`;
        await Promise.all([testDesktop(browser, url, errors), testGame(browser, url, errors)]);
        await testTouch(browser, url, errors);
        assert.deepEqual(errors, [], 'the page logs no errors');
        console.log(`Web playground browser test passed in ${engine} ${browser.version()}`);
    } finally {
        await browser.close();
        server.close();
    }
})().catch(error => { console.error(error); process.exitCode = 1; });
