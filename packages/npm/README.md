# 2d-physicsengine

2D physics for games, written in C++17 and compiled to WebAssembly: a character
controller, terrain from a line of points, joints, water, wind, explosions, ray casts,
saving and restoring the world, and TypeScript types for all of it.

```bash
npm install 2d-physicsengine
```

```javascript
import createPhysicsEngine from '2d-physicsengine';

const physics = await createPhysicsEngine();
const engine = new physics.Engine();
physics.addGravity(engine, {x: 0, y: -9.81});

const wood = {density: 1, restitution: 0.2, staticFriction: 0.6, dynamicFriction: 0.4};
const add = (shape, position, isStatic = false) => {
    const body = physics.createRigidBody(shape, wood, position, isStatic);
    engine.addBody(body);
    shape.delete();
    return body;
};
add(physics.Polygon.makeBox(20, 1), {x: 0, y: -0.5}, true);
const crate = add(physics.Polygon.makeBox(1, 1), {x: 0, y: 5});

for (let i = 0; i < 120; ++i) engine.step(1 / 60);
console.log(crate.getPosition()); // on the ground: y is close to 0.5
```

## Start a game

The package holds a small platform game, about 150 lines, to copy and change:

```bash
cp -r node_modules/2d-physicsengine/starter my-game
```

Its `index.html` loads the engine from `../node_modules`. Any web server that serves
both folders will do, for example `npx serve .` and then `/my-game/`. Opening the file
straight from disk does not work, because browsers do not load modules that way.

## Three things to know

- **Units are metres, kilograms and seconds, and `y` points up.** Keep moving things
  between about 0.1 and 10 metres and scale when you draw.
- **Call `delete()` on every handle you are given**, such as shapes, bodies, joints and
  query results. JavaScript cannot free WebAssembly memory for you. The engine keeps
  what it still uses, so a shape can be deleted as soon as its body exists. Plain
  objects such as positions need nothing.
- **Settings objects are complete.** Take the one the engine gives you
  (`physics.defaultCharacterSettings()`, `engine.getSimulationConfig()`), change it and
  pass it back.

## Bundlers

The module finds `physics_engine.wasm` next to itself. That works in Node, in a page or
a module worker without a bundler, and with webpack 5 and Vite. The development server of older
Vite versions (6 does, 8 does not) also needs this in `vite.config.js`:

```javascript
export default {optimizeDeps: {exclude: ['2d-physicsengine']}};
```

Otherwise, say where the file is: `createPhysicsEngine({locateFile: () => wasmUrl})`.

## More

- [Making a game](https://github.com/joaocarloscruz/2d-physicsengine/blob/main/docs/making-a-game.md)
- [JavaScript API](https://github.com/joaocarloscruz/2d-physicsengine/blob/main/docs/webassembly.md)
- [What the engine can and cannot do](https://github.com/joaocarloscruz/2d-physicsengine/blob/main/docs/physics-capabilities.md)

MIT license.
