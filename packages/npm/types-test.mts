// Compiled, never run: right calls pass, and each marked mistake is an error.
import createPhysicsEngine, {type RigidBody, type Vector2, type RayHit} from '2d-physicsengine';

const physics = await createPhysicsEngine({locateFile: file => `/assets/${file}`});
const engine = new physics.Engine();
const material = {density: 1, restitution: 0, staticFriction: 0.5, dynamicFriction: 0.4};
const box = physics.Polygon.makeBox(1, 1);
const body: RigidBody = physics.createRigidBody(box, material, {x: 0, y: 1}, false);
const position: Vector2 = body.getPosition();
engine.addBody(body);

const hits = physics.rayCastNearest(engine, {x: 0, y: 5}, position);
if (hits.size() > 0) { const hit: RayHit = hits.getHit(0); hit.normal.x.toFixed(); }

const hinge = physics.createRevoluteJoint(body, body, {x: 0, y: 0}, {x: 0, y: 0});
hinge.setMotor(true, 2, 50);
engine.addJoint(hinge); // every joint is a Joint
const player = physics.createCharacter(engine, {x: 0, y: 2}, {...physics.defaultCharacterSettings(), jumpHeight: 3});
player.move(1);
const ids: bigint = body.getId();
const event = engine.takeCollisionEvents().getEvent(0);
if (event.phase === physics.CollisionPhase.Begin) event.bodyAId === ids;

// @ts-expect-error a material needs all four fields
physics.createRigidBody(box, {density: 1}, {x: 0, y: 0}, false);
// @ts-expect-error a shape is not a body
engine.addBody(box);
// @ts-expect-error points go in a PointList
physics.createTerrain([{x: 0, y: 0}, {x: 1, y: 0}], 1, false);
// @ts-expect-error no such method
body.jump();
// @ts-expect-error settings are complete
player.setSettings({jumpHeight: 3});
