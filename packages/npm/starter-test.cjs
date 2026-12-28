// Plays the starter game in a browser, from a folder laid out as its README says.
//   node starter-test.cjs <folder with node_modules and my-game> [screenshot]
// Needs Playwright. PLAYWRIGHT_BROWSER is chromium (the default), firefox or webkit.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const http = require('node:http');
const path = require('node:path');
const playwright = require('playwright');

const root = path.resolve(process.argv[2]);
const TYPES = {'.html': 'text/html', '.js': 'text/javascript', '.mjs': 'text/javascript', '.wasm': 'application/wasm'};

(async () => {
    const server = http.createServer((request, response) => {
        const file = path.join(root, new URL(request.url, 'http://localhost').pathname.replace(/\/$/, '/index.html'));
        if (!file.startsWith(root) || !fs.existsSync(file)) { response.writeHead(404).end(); return; }
        response.writeHead(200, {'Content-Type': TYPES[path.extname(file)] || 'text/plain'});
        fs.createReadStream(file).pipe(response);
    });
    await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
    const engine = process.env.PLAYWRIGHT_BROWSER || 'chromium';
    const browser = await playwright[engine].launch({channel: engine === 'chromium' && process.env.PLAYWRIGHT_CHANNEL || undefined});
    try {
        const page = await browser.newPage({viewport: {width: 1280, height: 720}});
        const errors = [];
        page.on('pageerror', error => errors.push(String(error)));
        await page.goto(`http://127.0.0.1:${server.address().port}/my-game/`);
        const hud = () => page.textContent('#hud');
        await page.waitForFunction(() => document.getElementById('hud').textContent.startsWith('0 of 6'))
            .catch(error => { throw new Error(`the game does not start: ${errors.join('; ') || error}`); });
        await page.waitForTimeout(500);
        if (process.argv[3]) await page.screenshot({path: process.argv[3]});
        // Run and jump until the first coin, which hangs above the hill.
        await page.keyboard.down('ArrowRight');
        for (let i = 0; i < 40 && (await hud()).startsWith('0'); ++i) {
            await page.keyboard.press('Space', {delay: 250});
            await page.waitForTimeout(100);
        }
        await page.keyboard.up('ArrowRight');
        assert.match(await hud(), /^[1-6] of 6 coins/, 'the player collects a coin');
        if (process.argv[3]) { await page.waitForTimeout(300); await page.screenshot({path: process.argv[3].replace('.png', '-2.png')}); }
        assert.deepEqual(errors, []);
        console.log(`PASS: starter game in ${engine} (${await hud()})`);
    } finally {
        await browser.close();
        server.close();
    }
})().catch(error => { console.error(error); process.exitCode = 1; });
