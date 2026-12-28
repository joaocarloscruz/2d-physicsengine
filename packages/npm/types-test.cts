import createPhysicsEngine = require('2d-physicsengine');

createPhysicsEngine().then(physics => new physics.Engine().step(1 / 60));
// @ts-expect-error a step has a length
createPhysicsEngine().then(physics => new physics.Engine().step());
