import type createPhysicsEngine from './index.d.mts';

// require('2d-physicsengine') is the loader itself.
declare const load: typeof createPhysicsEngine & {default: typeof createPhysicsEngine};
export = load;
