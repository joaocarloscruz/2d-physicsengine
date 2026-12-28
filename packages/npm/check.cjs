// Checks an assembled package in Node: the types name exactly what the module has,
// both loaders work, and the example in the README does what it says.
// starter-test.cjs covers the loader for browsers.
//   node check.cjs <package directory>
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {pathToFileURL} = require('node:url');

const directory = path.resolve(process.argv[2] || __dirname);
const source = fs.readFileSync(path.join(directory, 'index.d.mts'), 'utf8');

// Interface name -> {base, members: Map of name -> declared type}.
const interfaces = new Map();
for (const [, name, base, body] of source.matchAll(/^export interface (\w+)(?: extends (\w+))? \{\n(.*?)^\}/gms)) {
    const members = new Map();
    for (const [, member, args, type] of body.matchAll(/^  (\w+)\??(\(.*\))?: (.*?)[;{]$/gm)) {
        if (!members.has(member) || args === '()') members.set(member, {args, type: type.trim()});
    }
    interfaces.set(name, {base, members});
}
const own = prototype => Object.getOwnPropertyNames(prototype).filter(name => name !== 'constructor' && !name.startsWith('_'));
const sorted = names => [...names].sort();

let fieldsChecked = 0;
function checkFields(type, value) {
    if (type.endsWith('[]')) { assert.ok(Array.isArray(value), `${type} is an array`); return; }
    const declared = interfaces.get(type);
    if (!declared || declared.base || declared.members.has('delete')) return;
    assert.deepEqual(sorted(Object.keys(value)), sorted(declared.members.keys()), `fields of ${type}`);
    for (const [field, {type: fieldType}] of declared.members) { ++fieldsChecked; checkFields(fieldType, value[field]); }
}

(async () => {
    const load = require(path.join(directory, 'physics_engine.cjs'));
    const {default: loadModule} = await import(pathToFileURL(path.join(directory, 'physics_engine.node.mjs')).href);
    const physics = await load(), other = await loadModule();
    assert.deepEqual(sorted(Object.keys(other)), sorted(Object.keys(physics)), 'both loaders give the same module');

    const declared = interfaces.get('PhysicsEngineModule').members;
    // Emscripten puts its own memory views and hooks beside the bindings.
    const bindings = Object.keys(physics).filter(name => /^[A-Z][A-Za-z]*[a-z]|^[a-z]/.test(name) && !/^(HEAP|_|std$|calledRun$|then$|locateFile$|wasm)/.test(name));
    assert.deepEqual(sorted(bindings), sorted(declared.keys()), 'names in the module');

    let methods = 0;
    for (const name of bindings) {
        const value = physics[name];
        if (!value.prototype || !Object.hasOwn(value.prototype, 'constructor') || !/^[A-Z]/.test(name)) continue;
        if (!interfaces.has(name)) { assert.ok(value.values || source.includes(`export type ${name} =`), `${name} has a type`); continue; }
        const members = own(value.prototype);
        assert.deepEqual(sorted(members), sorted(interfaces.get(name).members.keys()), `methods of ${name}`);
        methods += members.length;

        // Plain objects come back with the declared fields.
        let object;
        try { object = new value(); } catch { continue; } // needs arguments, or a factory
        for (const [method, {args, type}] of interfaces.get(name).members) {
            if (args !== '()' || !interfaces.has(type) && !type.endsWith('[]')) continue;
            const result = object[method]();
            checkFields(type, result);
            if (result?.delete) result.delete();
        }
        object.delete();
    }
    checkFields('CharacterSettings', physics.defaultCharacterSettings());

    const readme = fs.readFileSync(path.join(directory, 'README.md'), 'utf8');
    const example = readme.match(/```javascript\nimport createPhysicsEngine.*?\n(.*?)```/s)[1];
    const printed = [];
    const AsyncFunction = (async () => {}).constructor;
    await new AsyncFunction('createPhysicsEngine', 'console', example)(loadModule, {log: value => printed.push(value)});
    assert.ok(Math.abs(printed[0].y - 0.5) < 0.02, `the README's crate lies at ${printed[0].y}`);

    console.log(`PASS: npm package, ${declared.size} names, ${methods} methods and ${fieldsChecked} fields have types`);
})().catch(error => { console.error(error); process.exitCode = 1; });
