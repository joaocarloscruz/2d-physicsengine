// Types of the 2d-physicsengine WebAssembly module.
// check.cjs compares them with the module, so that neither gets ahead of the other.

/**
 * An object that lives in WebAssembly memory. Call `delete()` once on every handle you
 * are given; the engine keeps what it still uses.
 */
export interface ClassHandle {
  /** True when both handles refer to the same object. */
  isAliasOf(other: ClassHandle): boolean;
  delete(): void;
  deleteLater(): this;
  isDeleted(): boolean;
  // @ts-ignore: only known to TypeScript with the "esnext.disposable" library.
  [Symbol.dispose](): void;
  /** Another handle to the same object, to be deleted separately. */
  clone(): this;
}

export interface ChargedParticle extends ClassHandle {
  getPosition(): Vector2d;
  getVelocity(): Vector2d;
  setState(position: Vector2d, velocity: Vector2d): void;
  getMass(): number;
  getCharge(): number;
  getKineticEnergy(): number;
  step(deltaTime: number, field: UniformElectromagneticField): void;
}

export interface Shape extends ClassHandle {
}

export interface Circle extends Shape {
  getArea(): number;
  getRadius(): number;
}

export interface Polygon extends Shape {
  getArea(): number;
}

export interface Capsule extends Shape {
  getArea(): number;
  getHalfLength(): number;
  getRadius(): number;
}

/** Made by `createRigidBody`. */
export interface RigidBody extends ClassHandle {
  sleep(): void;
  wake(): void;
  setStatic(enabled: boolean): void;
  isOneWay(): boolean;
  /** Solid only for bodies that come from the side `localNormal` points to, which is up when left out. */
  setOneWay(enabled: boolean): void;
  ignoresOneWay(): boolean;
  setIgnoresOneWay(ignores: boolean): void;
  isStatic(): boolean;
  isKinematic(): boolean;
  /** For a static body: it moves with the velocity you set and nothing pushes it, like a lift. */
  setKinematic(enabled: boolean): void;
  hasFixedRotation(): boolean;
  setFixedRotation(enabled: boolean): void;
  isAwake(): boolean;
  isCcdEnabled(): boolean;
  /** Stops a fast body, such as a bullet, from passing through thin ones. */
  setCcdEnabled(enabled: boolean): void;
  isSensor(): boolean;
  /** Reports contacts without pushing anything. */
  setSensor(enabled: boolean): void;
  getCollisionGroup(): number;
  setCollisionGroup(group: number): void;
  getCollisionCategoryBits(): number;
  getCollisionMaskBits(): number;
  setCollisionCategoryBits(bits: number): void;
  setCollisionMaskBits(bits: number): void;
  /** Stays the same for the life of the body, and is what collision events carry. */
  getId(): bigint;
  getAABB(): AABB;
  /** Acts at the centre of mass during the next step. */
  applyForce(force: Vector2): void;
  /** Changes the velocity at once. The offset is from the centre of mass, in world axes. */
  applyImpulse(impulse: Vector2, offsetFromCentre: Vector2): void;
  /** Acts at a world point during the next step, so it can turn the body. */
  applyForceAt(force: Vector2, worldPoint: Vector2): void;
  /** Changes the velocity at once, at a world point. */
  applyImpulseAt(impulse: Vector2, worldPoint: Vector2): void;
  getWorldPoint(localPoint: Vector2): Vector2;
  getLocalPoint(worldPoint: Vector2): Vector2;
  getWorldVector(localVector: Vector2): Vector2;
  getLocalVector(worldVector: Vector2): Vector2;
  setOneWay(enabled: boolean, localNormal: Vector2): void;
  getPosition(): Vector2;
  getVelocity(): Vector2;
  setPosition(position: Vector2): void;
  setVelocity(velocity: Vector2): void;
  applyTorque(torque: number): void;
  applyAngularImpulse(impulse: number): void;
  getInertia(): number;
  getGravityScale(): number;
  setGravityScale(scale: number): void;
  getLinearDamping(): number;
  setLinearDamping(damping: number): void;
  getAngularDamping(): number;
  setAngularDamping(damping: number): void;
  getSurfaceSpeed(): number;
  /** A conveyor belt: a positive speed carries what lies on top towards +x. */
  setSurfaceSpeed(speed: number): void;
  getOrientation(): number;
  getAngularVelocity(): number;
  getMass(): number;
  setOrientation(radians: number): void;
  setAngularVelocity(radiansPerSecond: number): void;
  setMass(mass: number): void;
  /** Position to draw at, between the last two steps. `alpha` is `interpolationAlpha` from `advance`. */
  getInterpolatedPosition(alpha: number): Vector2;
  getInterpolatedOrientation(alpha: number): number;
  getUserData(): number;
  /** A whole number of your own, such as an index into your list of game objects. */
  setUserData(value: number): void;
}

export interface Joint extends ClassHandle {
  getBodyA(): RigidBody;
  getBodyB(): RigidBody;
  setCollideConnected(enabled: boolean): void;
  getCollideConnected(): boolean;
  getAnchorA(): Vector2;
  getAnchorB(): Vector2;
  getReactionForce(): Vector2;
  getReactionTorque(): number;
  /** The joint breaks above this force or torque; see `Engine.takeBrokenJoints`. */
  setBreakLimits(maxForce: number, maxTorque: number): void;
  getBreakForce(): number;
  getBreakTorque(): number;
}

export interface PrismaticJoint extends Joint {
  isMotorEnabled(): boolean;
  areLimitsEnabled(): boolean;
  getAxis(): Vector2;
  getLocalAxis(): Vector2;
  setMotor(enabled: boolean, speed: number, maxForce: number): void;
  getMotorSpeed(): number;
  getMaxMotorForce(): number;
  setLimits(enabled: boolean, lower: number, upper: number): void;
  getLowerLimit(): number;
  getUpperLimit(): number;
  getTranslation(): number;
  getTranslationSpeed(): number;
  getTransverseError(): number;
  getAngle(): number;
  getReferenceAngle(): number;
  getMotorForce(): number;
}

export interface RevoluteJoint extends Joint {
  isMotorEnabled(): boolean;
  areLimitsEnabled(): boolean;
  setMotor(enabled: boolean, speed: number, maxTorque: number): void;
  getMotorSpeed(): number;
  getMaxMotorTorque(): number;
  setLimits(enabled: boolean, lower: number, upper: number): void;
  getLowerLimit(): number;
  getUpperLimit(): number;
  getMotorTorque(): number;
  getAngle(): number;
}

export interface DistanceJoint extends Joint {
  getLength(): number;
  setSpring(frequency: number, dampingRatio: number): void;
  getSpringFrequency(): number;
  getSpringDampingRatio(): number;
  /** A rope is a range that starts at zero. */
  setLengthRange(minLength: number, maxLength: number): void;
  getMinLength(): number;
  getMaxLength(): number;
  getCurrentLength(): number;
}

export interface MouseJoint extends Joint {
  setTarget(worldPoint: Vector2): void;
  getTarget(): Vector2;
  getLocalAnchor(): Vector2;
  getReactionForce(): Vector2;
  setSpring(frequency: number, dampingRatio: number): void;
  getFrequency(): number;
  getDampingRatio(): number;
  setMaxForce(force: number): void;
  getMaxForce(): number;
}

export interface WeldJoint extends Joint {
  setLinearSpring(frequency: number, dampingRatio: number): void;
  setAngularSpring(frequency: number, dampingRatio: number): void;
  getLinearFrequency(): number;
  getLinearDampingRatio(): number;
  getAngularFrequency(): number;
  getAngularDampingRatio(): number;
  getAngle(): number;
  getReferenceAngle(): number;
  getSeparation(): number;
}

export interface WheelJoint extends Joint {
  isMotorEnabled(): boolean;
  areLimitsEnabled(): boolean;
  getAxis(): Vector2;
  getLocalAxis(): Vector2;
  setSpring(frequency: number, dampingRatio: number): void;
  getSpringFrequency(): number;
  getSpringDampingRatio(): number;
  setMotor(enabled: boolean, speed: number, maxTorque: number): void;
  getMotorSpeed(): number;
  getMaxMotorTorque(): number;
  setLimits(enabled: boolean, lower: number, upper: number): void;
  getLowerLimit(): number;
  getUpperLimit(): number;
  getTranslation(): number;
  getTranslationSpeed(): number;
  getTransverseError(): number;
  getAngularSpeed(): number;
  getSpringForce(): number;
  getMotorTorque(): number;
}

export interface ParticleSystem extends ClassHandle {
  clear(): void;
  empty(): boolean;
  size(): number;
  setUniformAcceleration(acceleration: Vector2): void;
  getUniformAcceleration(): Vector2;
  addParticle(position: Vector2, velocity: Vector2, mass: number): number;
  step(deltaTime: number): void;
  reserve(count: number): void;
  removeParticle(index: number): void;
  applyForce(index: number, force: Vector2): void;
  getParticlePosition(index: number): Vector2;
  getParticleVelocity(index: number): Vector2;
}

/** The world and everything in it. */
export interface Engine extends ClassHandle {
  /** Joints that broke since the last call. */
  takeBrokenJoints(): BrokenJointList;
  /** What touches this body now. */
  getContacts(): CollisionEventList;
  getContacts(body: RigidBody): CollisionEventList;
  getCollisionEvents(): CollisionEventList;
  /** Events since the last call. Needs `enableCollisionEvents(true)`. */
  takeCollisionEvents(): CollisionEventList;
  stepFixed(): void;
  resetTiming(): void;
  addBody(body: RigidBody): void;
  removeBody(body: RigidBody): void;
  clearBodies(): void;
  addJoint(joint: Joint): void;
  removeJoint(joint: Joint): void;
  addParticleSystem(system: ParticleSystem): void;
  removeParticleSystem(system: ParticleSystem): void;
  clearCollisionEvents(): void;
  ignoreCollision(a: RigidBody, b: RigidBody, ignore: boolean): void;
  enableCollisionEvents(enabled: boolean): void;
  isCollisionEventsEnabled(): boolean;
  getLastStepStatistics(): SimulationStatistics;
  getBodyCount(): number;
  getTotalStepCount(): bigint;
  /** Advances by exactly this many seconds. Most games use `advance`. */
  step(deltaTime: number): void;
  /** All fields are required: change the object that `getSimulationConfig` returns. */
  setSimulationConfig(config: SimulationConfig): void;
  getSimulationConfig(): SimulationConfig;
  /** Runs as many fixed steps as this many seconds of real time need. */
  advance(elapsedTime: number): FixedStepResult;
  getAccumulatedTime(): number;
  /** By index, from 0 to `getBodyCount() - 1`. */
  getBody(index: number): RigidBody;
  setCollisionEventCapacity(capacity: number): void;
  getCollisionEventCapacity(): number;
  exportJson(time: number): string;
  exportCsv(time: number): string;
  getMaterial(name: string): Material;
}

export interface SoftBody extends ClassHandle {
  clearForces(): void;
  getParticleCount(): number;
  getSpringCount(): number;
  addParticle(position: Vector2): number;
  setUniformAcceleration(acceleration: Vector2): void;
  getUniformAcceleration(): Vector2;
  getConfig(): SoftBodyConfig;
  setConfig(config: SoftBodyConfig): void;
  getDiagnostics(): SoftBodyDiagnostics;
  getParticle(index: number): SoftBodyParticle;
  getSpring(index: number): SoftBodySpring;
  getAccumulatedForce(index: number): SoftBodyForce;
  addParticle(position: Vector2, velocity: Vector2, mass: number, fixed: boolean): number;
  addSpring(first: number, second: number, restLength: number, stiffness: number): number;
  addSpring(first: number, second: number, restLength: number, stiffness: number, damping: number): number;
  setParticleState(index: number, position: Vector2): void;
  setParticleState(index: number, position: Vector2, velocity: Vector2): void;
  setFixed(index: number, fixed: boolean): void;
  applyImpulse(index: number, impulse: Vector2): void;
  applyForce(index: number, force: Vector2): void;
  applyForce(index: number, x: number, y: number): void;
  clearForces(index: number): void;
  step(deltaTime: number): void;
}

export interface ThermalNetwork extends ClassHandle {
  clearPowers(): void;
  getNodeCount(): number;
  getLinkCount(): number;
  getRadiationLinkCount(): number;
  getConfig(): ThermalNetworkConfig;
  setConfig(config: ThermalNetworkConfig): void;
  getDiagnostics(): ThermalDiagnostics;
  getNode(index: number): ThermalNode;
  getLink(index: number): ThermalLink;
  getRadiationLink(index: number): ThermalRadiationLink;
  addNode(temperature: number, heatCapacity: number): number;
  addNode(temperature: number, heatCapacity: number, fixed: boolean): number;
  addLink(first: number, second: number, conductance: number): number;
  addRadiationLink(first: number, second: number, coefficient: number): number;
  setTemperature(index: number, temperature: number): void;
  setFixed(index: number, fixed: boolean): void;
  applyPower(index: number, power: number): void;
  clearPowers(index: number): void;
  step(deltaTime: number): void;
}

export interface NBodyGravity extends ClassHandle {
  getParticleCount(): number;
  addParticle(position: Vector2d): number;
  getConfig(): NBodyGravityConfig;
  setConfig(config: NBodyGravityConfig): void;
  getDiagnostics(): GravityDiagnostics;
  getParticle(index: number): GravityParticle;
  addParticle(position: Vector2d, velocity: Vector2d, mass: number): number;
  setState(index: number, position: Vector2d, velocity: Vector2d): void;
  applyImpulse(index: number, impulse: Vector2d): void;
  step(deltaTime: number): void;
}

export interface WaveBoundaryValue<T extends number> {
  value: T;
}

export type WaveBoundary = WaveBoundaryValue<0>|WaveBoundaryValue<1>;

export interface WaveMembrane extends ClassHandle {
  clearAccelerations(): void;
  getWidth(): number;
  getHeight(): number;
  getCellCount(): number;
  getConfig(): WaveMembraneConfig;
  setConfig(config: WaveMembraneConfig): void;
  getDiagnostics(): WaveMembraneDiagnostics;
  getSpacingX(): number;
  getSpacingY(): number;
  getCell(column: number, row: number): WaveCell;
  setCellState(column: number, row: number, displacement: number): void;
  setCellState(column: number, row: number, displacement: number, velocity: number): void;
  queueAcceleration(column: number, row: number, acceleration: number): void;
  clearAcceleration(column: number, row: number): void;
  getStableTimeStep(): number;
  step(deltaTime: number): void;
  getDisplacements(): number[];
  getVelocities(): number[];
  getQueuedAccelerations(): number[];
  setState(displacements: number[], velocities: number[]): void;
}

export interface PeriodicMacGrid extends ClassHandle {
  getConfig(): PeriodicMacGridConfig;
  getLastDiffusion(): MacDiffusionDiagnostics;
  diffuse(): MacDiffusionDiagnostics;
  diffuse(config: MacDiffusionConfig): MacDiffusionDiagnostics;
  project(): MacProjectionDiagnostics;
  project(config: MacProjectionConfig): MacProjectionDiagnostics;
  getVelocities(): MacVelocityState;
  getLastProjection(): MacProjectionSnapshot;
  getDivergence(): number[];
  setVelocities(xFaces: number[], yFaces: number[]): void;
}

export interface PeriodicIncompressibleGrid extends ClassHandle {
  lastDiffusion(): MacDiffusionDiagnostics;
  config(): PeriodicIncompressibleGridConfig;
  time(): number;
  velocities(): MacVelocityState;
  lastProjection(): MacProjectionSnapshot;
  lastStep(): IncompressibleStepDiagnostics;
  step(deltaTime: number): IncompressibleStepDiagnostics;
  step(duration: number, config: IncompressibleStepConfig): IncompressibleStepDiagnostics;
  divergence(): number[];
  setVelocities(xFaces: number[], yFaces: number[]): void;
}

export interface PeriodicScalarTransport extends ClassHandle {
  getConfig(): PeriodicScalarGridConfig;
  getLastStep(): ScalarTransportDiagnostics;
  getTime(): number;
  step(deltaTime: number): ScalarTransportDiagnostics;
  step(duration: number, config: ScalarTransportConfig): ScalarTransportDiagnostics;
  getState(): number[];
  getVelocities(): MacVelocityState;
  setState(values: number[]): void;
  setVelocities(xFaces: number[], yFaces: number[]): void;
}

export interface MaxwellGrid extends ClassHandle {
  getConfig(): MaxwellGridConfig;
  getDiagnostics(): MaxwellGridDiagnostics;
  getWaveSpeed(): number;
  getStableTimeStep(): number;
  getModifiedEnergy(timeStep: number): number;
  step(deltaTime: number): void;
  stepOhmic(duration: number, conductivity: number): MaxwellOhmicStepDiagnostics;
  getState(): MaxwellFieldState;
  setState(state: MaxwellFieldState): void;
  getMagneticDivergence(): number[];
}

export interface ElasticWaveGrid extends ClassHandle {
  getConfig(): ElasticWaveGridConfig;
  getDiagnostics(): ElasticWaveDiagnostics;
  getCompressionalSpeed(): number;
  getShearSpeed(): number;
  getStableTimeStep(): number;
  getModifiedEnergy(timeStep: number): number;
  step(deltaTime: number): void;
  getState(): ElasticWaveState;
  setState(state: ElasticWaveState): void;
  getSpatialRates(): ElasticWaveSpatialRates;
  getCompatibility(): number[];
  getOutOfPlaneStress(): number[];
}

export interface PeriodicElectrostaticGrid extends ClassHandle {
  getConfig(): ElectrostaticGridConfig;
  getSnapshot(): ElectrostaticSnapshot;
  solve(charge: number[]): ElectrostaticDiagnostics;
  solve(charge: number[], config: ElectrostaticSolveConfig): ElectrostaticDiagnostics;
}

export interface PeriodicEulerGasGrid extends ClassHandle {
  config(): EulerGasGridConfig;
  time(): number;
  lastSecondOrderStep(): EulerGasSecondOrderDiagnostics;
  stepSecondOrder(duration: number): EulerGasSecondOrderDiagnostics;
  stepSecondOrder(duration: number, config: EulerGasSecondOrderConfig): EulerGasSecondOrderDiagnostics;
  lastStep(): EulerGasDiagnostics;
  step(deltaTime: number): EulerGasDiagnostics;
  step(duration: number, config: EulerGasStepConfig): EulerGasDiagnostics;
  state(): EulerGasState;
  setState(state: EulerGasState): void;
  primitives(): EulerGasPrimitives;
}

export interface BodyQueryResults extends ClassHandle {
  size(): number;
  getBodyId(index: number): bigint;
  getBody(index: number): RigidBody;
}

export interface RayQueryResults extends ClassHandle {
  size(): number;
  getBodyId(index: number): bigint;
  getBody(index: number): RigidBody;
  getHit(index: number): RayHit;
}

export interface CircleSweepResults extends ClassHandle {
  size(): number;
  getBodyId(index: number): bigint;
  getBody(index: number): RigidBody;
  getHit(index: number): SweptCircleHit;
}

export interface ShapeCastResults extends ClassHandle {
  size(): number;
  getBodyId(index: number): bigint;
  getBody(index: number): RigidBody;
  getHit(index: number): ShapeHit;
}

export interface CollisionPhaseValue<T extends number> {
  value: T;
}

export type CollisionPhase = CollisionPhaseValue<0>|CollisionPhaseValue<1>|CollisionPhaseValue<2>;

export interface BrokenJointList extends ClassHandle {
  size(): number;
  getJoint(index: number): Joint;
  getForce(index: number): number;
  getTorque(index: number): number;
}

export interface CollisionEventList extends ClassHandle {
  overflowed(): boolean;
  size(): number;
  getEvent(index: number): CollisionEvent;
  getDroppedCount(): number;
}

/** Points for the shape factories, which cannot take a JavaScript array. */
export interface PointList extends ClassHandle {
  clear(): void;
  size(): number;
  add(point: Vector2): void;
  getPoint(index: number): Vector2;
}

export interface Compound extends Shape {
  getPartCount(): number;
  getOffset(): Vector2;
  getArea(): number;
}

export interface CompoundBuilder extends ClassHandle {
  build(recenter: boolean): Compound;
  size(): number;
  add(shape: Shape, position: Vector2, angle: number): void;
}

export interface PointGravity extends ClassHandle {
  getCenter(): Vector2;
  setCenter(center: Vector2): void;
  getOrbitSpeed(distance: number): number;
}

export interface Buoyancy extends ClassHandle {
  setFlow(velocity: Vector2): void;
  getFlow(): Vector2;
  setSurface(height: number): void;
  getSurface(): number;
  getSubmergedArea(body: RigidBody): number;
}

export interface Wind extends ClassHandle {
  setVelocity(velocity: Vector2): void;
  getVelocity(): Vector2;
}

export interface BlastResults extends ClassHandle {
  size(): number;
  getBody(index: number): RigidBody;
  getDistance(index: number): number;
  getImpulse(index: number): Vector2;
}

export interface PulleyJoint extends Joint {
  getGroundA(): Vector2;
  getGroundB(): Vector2;
  getRatio(): number;
  getLengthA(): number;
  getLengthB(): number;
  getTension(): number;
}

export interface GearJoint extends Joint {
  getRatio(): number;
  getError(): number;
}

export interface MotorJoint extends Joint {
  setLinearOffset(offset: Vector2): void;
  getLinearOffset(): Vector2;
  setAngularOffset(radians: number): void;
  getAngularOffset(): number;
  setMaxForce(force: number): void;
  getMaxForce(): number;
  setMaxTorque(torque: number): void;
  getMaxTorque(): number;
  setCorrection(factor: number): void;
  getCorrection(): number;
}

/** A saved moment, for `restoreState`. */
export interface WorldState extends ClassHandle {
}

/** Walks, jumps, climbs steps and slopes, rides platforms. Made by `createCharacter`. */
export interface CharacterController extends ClassHandle {
  getBody(): RigidBody;
  getGround(): RigidBody;
  saveState(): CharacterController;
  /** Call when the button goes down. Remembered for `jumpBuffer` seconds. */
  jump(): void;
  /** Call when the button goes up, for a lower jump. */
  releaseJump(): void;
  /** Falls through the one-way platform underneath. */
  dropThrough(): void;
  restoreState(state: CharacterController): void;
  isGrounded(): boolean;
  justJumped(): boolean;
  getWall(): number;
  getPosition(): Vector2;
  getFeet(): Vector2;
  teleport(position: Vector2): void;
  getVelocity(): Vector2;
  setVelocity(velocity: Vector2): void;
  getGroundNormal(): Vector2;
  /** From -1 (left) to 1 (right). Holds until the next call. */
  move(direction: number): void;
  /** Call once before every fixed step, with the length of that step. */
  update(deltaTime: number): void;
  getLandingSpeed(): number;
  getSettings(): CharacterSettings;
  setSettings(settings: CharacterSettings): void;
}

export interface SimulationStatistics {
  integratedBodyCount: number;
  integratedParticleCount: number;
  broadPhaseCandidateCount: number;
  narrowPhaseCandidateCount: number;
  resolvedContactCount: number;
  solverIterationCount: number;
  activeContactCount: number;
  fluidIterationCount: number;
  ccdImpactCount: number;
  islandCount: number;
  solvedIslandCount: number;
  sleepingBodyCount: number;
  solvedConstraintCount: number;
  ccdIterationLimitReached: boolean;
}

/** Metres, metres per second or newtons. `y` points up. Plain object: nothing to delete. */
export interface Vector2 {
  x: number;
  y: number;
}

export interface AABB {
  min: Vector2;
  max: Vector2;
}

/** `density` is in kg/m². All four fields are required. */
export interface Material {
  density: number;
  restitution: number;
  staticFriction: number;
  dynamicFriction: number;
}

export interface CollisionEvent {
  phase: CollisionPhase;
  bodyAId: bigint;
  bodyBId: bigint;
  normal: Vector2;
  penetration: number;
  contactCount: number;
  point0: Vector2;
  point1: Vector2;
  sensor: boolean;
  partA: number;
  partB: number;
  approachSpeed: number;
  impulse: number;
}

/** Like `Vector2`, in double precision. */
export interface Vector2d {
  x: number;
  y: number;
}

export interface UniformElectromagneticField {
  electric: Vector2d;
  magnetic: number;
}

export interface SimulationConfig {
  fixedTimeStep: number;
  maxSubstepsPerAdvance: number;
  solverIterations: number;
  positionCorrectionFactor: number;
  penetrationSlop: number;
  warmStartFactor: number;
  restitutionVelocityThreshold: number;
  velocityTolerance: number;
  maxPositionCorrection: number;
  enableLinearVelocityLimit: boolean;
  maxLinearSpeed: number;
  enableAngularVelocityLimit: boolean;
  maxAngularSpeed: number;
  enableSleeping: boolean;
  sleepEnergyThreshold: number;
  sleepTimeThreshold: number;
  maximumCcdImpacts: number;
  enableFrictionDisplacementCorrection: boolean;
  enableSpeculativeContacts: boolean;
  solverSubsteps: number;
  contactHertz: number;
  contactDampingRatio: number;
  contactPushSpeed: number;
  enableJointSubsteps: boolean;
  jointHertz: number;
  jointDampingRatio: number;
}

export interface FixedStepResult {
  stepsPerformed: number;
  simulatedTime: number;
  remainingTime: number;
  interpolationAlpha: number;
}

export interface SoftBodyConfig {
  maxSubstep: number;
  stabilityFactor: number;
  maxSubsteps: number;
  maxParticles: number;
  maxSprings: number;
}

export interface SoftBodyForce {
  x: number;
  y: number;
}

export interface SoftBodyParticle {
  position: Vector2;
  velocity: Vector2;
  mass: number;
  fixed: boolean;
  force: SoftBodyForce;
}

export interface SoftBodySpring {
  first: number;
  second: number;
  restLength: number;
  stiffness: number;
  damping: number;
}

export interface SoftBodyDiagnostics {
  totalMass: number;
  momentumX: number;
  momentumY: number;
  kineticEnergy: number;
  elasticEnergy: number;
  maxStrain: number;
  lastSubsteps: number;
}

export interface ThermalNetworkConfig {
  maxSubstep: number;
  safetyFactor: number;
  maxSubsteps: number;
  maxNodes: number;
  maxLinks: number;
}

export interface ThermalNode {
  temperature: number;
  heatCapacity: number;
  fixed: boolean;
  externalPower: number;
  reservoirHeat: number;
}

export interface ThermalLink {
  first: number;
  second: number;
  conductance: number;
}

export interface ThermalRadiationLink {
  first: number;
  second: number;
  coefficient: number;
}

export interface ThermalDiagnostics {
  totalEnergy: number;
  minimumTemperature: number;
  maximumTemperature: number;
  totalExternalEnergy: number;
  totalReservoirHeat: number;
  lastExternalEnergy: number;
  lastReservoirHeat: number;
  lastSubsteps: number;
  lastRadiativeVisits: number;
}

export interface NBodyGravityConfig {
  gravitationalStrength: number;
  softening: number;
  maxSubstep: number;
  frequencySafety: number;
  maxParticles: number;
  maxSubsteps: number;
  maxPairWork: number;
}

export interface GravityParticle {
  position: Vector2d;
  velocity: Vector2d;
  mass: number;
}

export interface GravityDiagnostics {
  totalMass: number;
  centerOfMass: Vector2d;
  momentum: Vector2d;
  angularMomentum: number;
  kineticEnergy: number;
  potentialEnergy: number;
  totalEnergy: number;
  lastSubsteps: number;
  lastPairWork: number;
}

export interface WaveMembraneConfig {
  tension: number;
  surfaceDensity: number;
  damping: number;
  boundary: WaveBoundary;
  cflSafety: number;
  maxSubstep: number;
  maxCells: number;
  maxSubsteps: number;
  maxCellWork: number;
}

export interface WaveCell {
  displacement: number;
  velocity: number;
  queuedAcceleration: number;
}

export interface WaveMembraneDiagnostics {
  kineticEnergy: number;
  strainEnergy: number;
  totalEnergy: number;
  maxAbsDisplacement: number;
  maxAbsVelocity: number;
  time: number;
  stableTimeStep: number;
  lastSubstep: number;
  lastSubsteps: number;
  lastCellWork: number;
}

export interface PeriodicMacGridConfig {
  columns: number;
  rows: number;
  spacingX: number;
  spacingY: number;
}

export interface MacProjectionConfig {
  density: number;
  timeStep: number;
  absoluteDivergenceTolerance: number;
  relativeDivergenceTolerance: number;
  maximumIterations: number;
  maximumCellVisits: number;
}

export interface MacDiffusionConfig {
  kinematicViscosity: number;
  timeStep: number;
  density: number;
  absoluteVelocityTolerance: number;
  relativeVelocityTolerance: number;
  maximumIterations: number;
  maximumCellVisits: number;
}

export interface MacDiffusionDiagnostics {
  iterations: number;
  iterationsX: number;
  iterationsY: number;
  cellVisits: number;
  kinematicViscosity: number;
  timeStep: number;
  density: number;
  initialVelocityRms: number;
  finalResidualRms: number;
  targetResidualRms: number;
  initialMeanX: number;
  initialMeanY: number;
  finalMeanX: number;
  finalMeanY: number;
  meanRoundoffAllowanceX: number;
  meanRoundoffAllowanceY: number;
  initialKineticEnergy: number;
  finalKineticEnergy: number;
  gradientDissipation: number;
  incrementKineticEnergy: number;
  residualWork: number;
  residualEnergyBound: number;
  storageEnergyError: number;
  roundoffEnergyAllowance: number;
  zeroTransportNoOp: boolean;
}

export interface MacProjectionDiagnostics {
  iterations: number;
  cellVisits: number;
  density: number;
  timeStep: number;
  initialDivergenceRms: number;
  finalDivergenceRms: number;
  targetDivergenceRms: number;
  removedDivergenceMean: number;
  potentialMean: number;
  pressureMean: number;
  initialMeanX: number;
  initialMeanY: number;
  finalMeanX: number;
  finalMeanY: number;
  initialKineticEnergy: number;
  finalKineticEnergy: number;
  correctionKineticEnergy: number;
  velocityCorrectionInnerProduct: number;
  divergencePotentialInnerProduct: number;
  residualEnergyBound: number;
  storageEnergyError: number;
  roundoffEnergyAllowance: number;
  zeroDivergenceNoOp: boolean;
}

export interface PeriodicIncompressibleGridConfig {
  geometry: PeriodicMacGridConfig;
  density: number;
  kinematicViscosity: number;
}

export interface IncompressibleStepConfig {
  cflSafety: number;
  absoluteDivergenceTolerance: number;
  relativeDivergenceTolerance: number;
  absoluteVelocityTolerance: number;
  relativeVelocityTolerance: number;
  maximumSubsteps: number;
  maximumIterations: number;
  maximumCellVisits: number;
}

export interface IncompressibleSubstepDiagnostics {
  timeStep: number;
  outgoingCfl: number;
  maximumDualDivergence: number;
  maximumRowSum: number;
  initialKineticEnergy: number;
  advectedKineticEnergy: number;
  dualDivergenceWork: number;
  donorDissipation: number;
  forwardEulerIncrementEnergy: number;
  advectionEnergyChange: number;
  advectionStorageError: number;
  advectionEnergyBound: number;
  roundoffEnergyAllowance: number;
  meanRoundoffAllowanceX: number;
  meanRoundoffAllowanceY: number;
  diffusion: MacDiffusionDiagnostics;
  projection: MacProjectionDiagnostics;
}

export interface PeriodicScalarGridConfig {
  columns: number;
  rows: number;
  spacingX: number;
  spacingY: number;
}

export interface ScalarTransportConfig {
  cflSafety: number;
  maxSubstep: number;
  maximumSubsteps: number;
  maximumCellVisits: number;
}

export interface ScalarTransportDiagnostics {
  substeps: number;
  cellVisits: number;
  duration: number;
  timeBefore: number;
  timeAfter: number;
  lastSubstep: number;
  maximumOutflowRate: number;
  outflowRateBound: number;
  maximumAbsDivergence: number;
  maximumCfl: number;
  initialIntegratedScalar: number;
  finalIntegratedScalar: number;
  initialAbsoluteIntegral: number;
  finalAbsoluteIntegral: number;
  integratedScalarDrift: number;
  conservationRoundoffAllowance: number;
  initialMinimum: number;
  initialMaximum: number;
  finalMinimum: number;
  finalMaximum: number;
  rangeRoundoffAllowance: number;
  nonnegativeInput: boolean;
  discreteDivergenceFree: boolean;
  zeroDurationNoOp: boolean;
}

export interface MaxwellGridConfig {
  columns: number;
  rows: number;
  spacingX: number;
  spacingY: number;
  permittivity: number;
  permeability: number;
  cflSafety: number;
  maxSubstep: number;
  maximumSubsteps: number;
  maximumCellVisits: number;
}

export interface MaxwellGridDiagnostics {
  electricEnergy: number;
  magneticEnergy: number;
  totalEnergy: number;
  modifiedEnergy: number;
  modifiedEnergyStep: number;
  meanEz: number;
  meanHx: number;
  meanHy: number;
  maxAbsEz: number;
  maxAbsHx: number;
  maxAbsHy: number;
  magneticDivergenceRms: number;
  maxAbsMagneticDivergence: number;
  time: number;
  stableTimeStep: number;
  lastSubstep: number;
  lastSubsteps: number;
  lastCellVisits: number;
}

export interface MaxwellOhmicStepDiagnostics {
  conductivity: number;
  duration: number;
  startTime: number;
  endTime: number;
  initialPhysicalEnergy: number;
  finalPhysicalEnergy: number;
  exactJouleEnergy: number;
  representedElectricEnergyLoss: number;
  wavePhysicalEnergyChange: number;
  modifiedEnergyDissipation: number;
  decayStorageEnergyChange: number;
  physicalBalanceResidual: number;
  substep: number;
  substeps: number;
  cellVisits: number;
}

export interface ElasticWaveGridConfig {
  columns: number;
  rows: number;
  spacingX: number;
  spacingY: number;
  density: number;
  lambda: number;
  shearModulus: number;
  cflSafety: number;
  maxSubstep: number;
  maximumSubsteps: number;
  maximumCellVisits: number;
}

export interface ElasticWaveDiagnostics {
  kineticEnergy: number;
  strainEnergy: number;
  totalEnergy: number;
  modifiedEnergy: number;
  modifiedEnergyStep: number;
  physicalEnergyUpperBound: number;
  meanVx: number;
  meanVy: number;
  meanSigmaXX: number;
  meanSigmaYY: number;
  meanSigmaXY: number;
  maxAbsVelocity: number;
  maxAbsStress: number;
  meanSigmaZZ: number;
  maxAbsSigmaZZ: number;
  compatibilityRms: number;
  maxAbsCompatibility: number;
  time: number;
  stableTimeStep: number;
  lastSubstep: number;
  lastSubsteps: number;
  lastCellVisits: number;
}

export interface ElectrostaticGridConfig {
  columns: number;
  rows: number;
  spacingX: number;
  spacingY: number;
  permittivity: number;
}

export interface ElectrostaticSolveConfig {
  absoluteGaussTolerance: number;
  relativeGaussTolerance: number;
  maximumIterations: number;
  maximumCellVisits: number;
}

export interface ElectrostaticDiagnostics {
  iterations: number;
  cellVisits: number;
  residualRestarts: number;
  permittivity: number;
  originalChargeMean: number;
  effectiveChargeMean: number;
  originalIntegratedCharge: number;
  effectiveIntegratedCharge: number;
  neutralityMeanAllowance: number;
  removedChargeMean: number;
  maximumSourceCorrection: number;
  sourceCorrectionAllowance: number;
  effectiveChargeRms: number;
  targetGaussRms: number;
  finalGaussRms: number;
  maximumAbsGauss: number;
  originalGaussRms: number;
  maximumAbsOriginalGauss: number;
  potentialMean: number;
  meanFieldX: number;
  meanFieldY: number;
  curlRms: number;
  maximumAbsCurl: number;
  fieldEnergy: number;
  sourceEnergy: number;
  residualEnergyCorrection: number;
  residualEnergyBound: number;
  energyIdentityError: number;
  roundoffEnergyAllowance: number;
  hasSolution: boolean;
  zeroSource: boolean;
}

export interface EulerGasGridConfig {
  columns: number;
  rows: number;
  spacingX: number;
  spacingY: number;
  gamma: number;
}

export interface EulerGasStepConfig {
  cflSafety: number;
  maxSubstep: number;
  maximumSubsteps: number;
  maximumCellVisits: number;
}

export interface EulerGasSecondOrderConfig {
  cflSafety: number;
  maxSubstep: number;
  maximumSubsteps: number;
  maximumCellVisits: number;
  maximumAttempts: number;
  maximumRetriesPerSubstep: number;
}

export interface EulerGasSummary {
  mass: number;
  momentumX: number;
  momentumY: number;
  totalEnergy: number;
  absoluteMomentumX: number;
  absoluteMomentumY: number;
  internalEnergy: number;
  kineticEnergy: number;
  minimumDensity: number;
  maximumDensity: number;
  minimumPressure: number;
  maximumPressure: number;
}

export interface EulerGasSecondOrderDiagnostics {
  initial: EulerGasSummary;
  final: EulerGasSummary;
  massDefect: number;
  momentumXDefect: number;
  momentumYDefect: number;
  totalEnergyDefect: number;
  massRoundoffAllowance: number;
  momentumXRoundoffAllowance: number;
  momentumYRoundoffAllowance: number;
  totalEnergyRoundoffAllowance: number;
  duration: number;
  timeBefore: number;
  timeAfter: number;
  lastSubstep: number;
  maximumSignalSpeedX: number;
  maximumSignalSpeedY: number;
  maximumCfl: number;
  substeps: number;
  cellVisits: number;
  zeroDurationNoOp: boolean;
  attempts: number;
  rejectedAttempts: number;
  reconstructionPreparations: number;
  reconstructionTrials: number;
  limitedSlopeCells: number;
  positivityLimitedCells: number;
  rangeLimitedCells: number;
  zeroSlopeFallbackCells: number;
  forwardEulerStages: number;
  blendPasses: number;
  minimumSlopeScale: number;
  maximumRejectedCfl: number;
}

export interface EulerGasDiagnostics {
  initial: EulerGasSummary;
  final: EulerGasSummary;
  massDefect: number;
  momentumXDefect: number;
  momentumYDefect: number;
  totalEnergyDefect: number;
  massRoundoffAllowance: number;
  momentumXRoundoffAllowance: number;
  momentumYRoundoffAllowance: number;
  totalEnergyRoundoffAllowance: number;
  duration: number;
  timeBefore: number;
  timeAfter: number;
  lastSubstep: number;
  maximumSignalSpeedX: number;
  maximumSignalSpeedY: number;
  maximumCfl: number;
  substeps: number;
  cellVisits: number;
  zeroDurationNoOp: boolean;
}

/** A body is found when each category shares a bit with the other side's mask. */
export interface QueryFilter {
  categoryBits: number;
  maskBits: number;
}

export interface RayHit {
  fraction: number;
  point: Vector2;
  normal: Vector2;
}

export interface SweptCircleHit {
  fraction: number;
  center: Vector2;
  contactPoint: Vector2;
  normal: Vector2;
}

export interface ShapeHit {
  fraction: number;
  position: Vector2;
  point: Vector2;
  normal: Vector2;
}

/** All fields are required: start from `defaultCharacterSettings()`. */
export interface CharacterSettings {
  width: number;
  height: number;
  maxSlope: number;
  stepHeight: number;
  walkSpeed: number;
  groundAcceleration: number;
  groundDeceleration: number;
  airAcceleration: number;
  gravity: number;
  maxFallSpeed: number;
  jumpHeight: number;
  jumpCut: number;
  airJumps: number;
  coyoteTime: number;
  jumpBuffer: number;
  mass: number;
  pushForce: number;
}

export interface MacVelocityState {
  xFaces: number[];
  yFaces: number[];
}

export interface MacProjectionSnapshot {
  potential: number[];
  pressure: number[];
  diagnostics: MacProjectionDiagnostics;
}

export interface IncompressibleStepDiagnostics {
  timeStep: number;
  initialTime: number;
  finalTime: number;
  substeps: number;
  iterations: number;
  cellVisits: number;
  zeroStepNoOp: boolean;
  initialMeanX: number;
  initialMeanY: number;
  finalMeanX: number;
  finalMeanY: number;
  meanRoundoffAllowanceX: number;
  meanRoundoffAllowanceY: number;
  initialKineticEnergy: number;
  finalKineticEnergy: number;
  storedEnergyChange: number;
  dualDivergenceWork: number;
  donorDissipation: number;
  forwardEulerIncrementEnergy: number;
  viscousDissipation: number;
  viscousIncrementEnergy: number;
  viscousResidualWork: number;
  projectionCorrectionEnergy: number;
  projectionResidualWork: number;
  residualEnergyBound: number;
  roundoffEnergyAllowance: number;
  storageEnergyError: number;
  initialProjection: MacProjectionDiagnostics;
  history: IncompressibleSubstepDiagnostics[];
}

export interface MaxwellFieldState {
  ez: number[];
  hx: number[];
  hy: number[];
}

export interface ElasticWaveState {
  vx: number[];
  vy: number[];
  sigmaXX: number[];
  sigmaYY: number[];
  sigmaXY: number[];
}

export interface ElasticWaveSpatialRates {
  accelerationX: number[];
  accelerationY: number[];
  strainRateXX: number[];
  strainRateYY: number[];
  engineeringShearRate: number[];
}

export interface ElectrostaticField {
  xFaces: number[];
  yFaces: number[];
}

export interface ElectrostaticSnapshot {
  originalCharge: number[];
  effectiveCharge: number[];
  potential: number[];
  field: ElectrostaticField;
  gaussResidual: number[];
  curl: number[];
  diagnostics: ElectrostaticDiagnostics;
}

export interface EulerGasState {
  density: number[];
  momentumX: number[];
  momentumY: number[];
  totalEnergy: number[];
}

export interface EulerGasPrimitives {
  velocityX: number[];
  velocityY: number[];
  pressure: number[];
  soundSpeed: number[];
  internalEnergy: number[];
}

export interface PhysicsEngineModule {
  ChargedParticle: {
    new(): ChargedParticle;
    new(position: Vector2d, velocity: Vector2d, mass: number, charge: number): ChargedParticle;
  };
  Shape: {};
  Circle: {
    new(radius: number): Circle;
  };
  Polygon: {
    makeBox(width: number, height: number): Polygon;
  };
  Capsule: {
    new(halfLength: number, radius: number): Capsule;
  };
  RigidBody: {};
  Joint: {};
  PrismaticJoint: {};
  RevoluteJoint: {};
  DistanceJoint: {};
  MouseJoint: {};
  WeldJoint: {};
  WheelJoint: {};
  ParticleSystem: {};
  Engine: {
    new(): Engine;
  };
  SoftBody: {
    new(): SoftBody;
    new(config: SoftBodyConfig): SoftBody;
  };
  ThermalNetwork: {
    new(): ThermalNetwork;
    new(config: ThermalNetworkConfig): ThermalNetwork;
  };
  NBodyGravity: {
    new(): NBodyGravity;
    new(config: NBodyGravityConfig): NBodyGravity;
  };
  WaveBoundary: {FixedZero: WaveBoundaryValue<0>, Periodic: WaveBoundaryValue<1>};
  WaveMembrane: {
    new(columns: number, rows: number, spacingX: number, spacingY: number): WaveMembrane;
    new(columns: number, rows: number, spacingX: number, spacingY: number, config: WaveMembraneConfig): WaveMembrane;
  };
  PeriodicMacGrid: {
    new(): PeriodicMacGrid;
    new(config: PeriodicMacGridConfig): PeriodicMacGrid;
  };
  PeriodicIncompressibleGrid: {
    new(): PeriodicIncompressibleGrid;
    new(config: PeriodicIncompressibleGridConfig): PeriodicIncompressibleGrid;
  };
  PeriodicScalarTransport: {
    new(): PeriodicScalarTransport;
    new(config: PeriodicScalarGridConfig): PeriodicScalarTransport;
  };
  MaxwellGrid: {
    new(): MaxwellGrid;
    new(config: MaxwellGridConfig): MaxwellGrid;
  };
  ElasticWaveGrid: {
    new(): ElasticWaveGrid;
    new(config: ElasticWaveGridConfig): ElasticWaveGrid;
  };
  PeriodicElectrostaticGrid: {
    new(): PeriodicElectrostaticGrid;
    new(config: ElectrostaticGridConfig): PeriodicElectrostaticGrid;
  };
  PeriodicEulerGasGrid: {
    new(): PeriodicEulerGasGrid;
    new(config: EulerGasGridConfig): PeriodicEulerGasGrid;
  };
  BodyQueryResults: {};
  RayQueryResults: {};
  CircleSweepResults: {};
  ShapeCastResults: {};
  CollisionPhase: {Begin: CollisionPhaseValue<0>, Persist: CollisionPhaseValue<1>, End: CollisionPhaseValue<2>};
  BrokenJointList: {};
  CollisionEventList: {};
  PointList: {
    new(): PointList;
  };
  Compound: {};
  CompoundBuilder: {
    new(): CompoundBuilder;
  };
  PointGravity: {};
  Buoyancy: {};
  Wind: {};
  BlastResults: {};
  PulleyJoint: {};
  GearJoint: {};
  MotorJoint: {};
  WorldState: {};
  CharacterController: {};

  addBuoyancy(engine: Engine, lower: Vector2, upper: Vector2, density: number, gravity: Vector2, linearDrag: number, angularDrag: number): Buoyancy;
  addGravity(engine: Engine, acceleration: Vector2): void;
  addPointGravity(engine: Engine, center: Vector2, radius: number, surfaceGravity: number, range: number): PointGravity;
  addWind(engine: Engine, velocity: Vector2, airDensity: number, dragCoefficient: number): Wind;
  addWindZone(engine: Engine, velocity: Vector2, airDensity: number, dragCoefficient: number, lower: Vector2, upper: Vector2): Wind;
  closestPoint(body: RigidBody, point: Vector2): Vector2;
  createCharacter(engine: Engine, position: Vector2, settings: CharacterSettings): CharacterController;
  /** Any outline that does not cross itself. */
  createConcave(points: PointList, recenter: boolean): Compound;
  createDistanceJoint(a: RigidBody, b: RigidBody, length: number, localAnchorA: Vector2, localAnchorB: Vector2): DistanceJoint;
  createGearJoint(a: RigidBody, b: RigidBody, ratio: number): GearJoint;
  createMotorJoint(a: RigidBody, b: RigidBody, maxForce: number, maxTorque: number, correction: number): MotorJoint;
  createMouseJoint(ground: RigidBody, body: RigidBody, localAnchor: Vector2, target: Vector2, frequency: number, dampingRatio: number, maxForce: number): MouseJoint;
  createParticleSystem(): ParticleSystem;
  /** A convex outline of 3 or more points. */
  createPolygon(points: PointList): Polygon;
  createPrismaticJoint(a: RigidBody, b: RigidBody, localAxisA: Vector2, localAnchorA: Vector2, localAnchorB: Vector2): PrismaticJoint;
  createPulleyJoint(a: RigidBody, b: RigidBody, groundA: Vector2, groundB: Vector2, localAnchorA: Vector2, localAnchorB: Vector2, ratio: number): PulleyJoint;
  createRevoluteJoint(a: RigidBody, b: RigidBody, localAnchorA: Vector2, localAnchorB: Vector2): RevoluteJoint;
  /** A body to pass to `Engine.addBody`. The shape can be shared between bodies. */
  createRigidBody(shape: Shape, material: Material, position: Vector2, isStatic: boolean): RigidBody;
  /** Solid ground under a line of points that goes from left to right. */
  createTerrain(points: PointList, thickness: number, closed: boolean): Compound;
  createWeldJoint(a: RigidBody, b: RigidBody, localAnchorA: Vector2, localAnchorB: Vector2): WeldJoint;
  createWheelJoint(chassis: RigidBody, wheel: RigidBody, localAxisA: Vector2, localAnchorA: Vector2, localAnchorB: Vector2): WheelJoint;
  defaultCharacterSettings(): CharacterSettings;
  /** Pushes everything within `radius` outwards, less with distance. */
  explode(engine: Engine, center: Vector2, radius: number, impulse: number, blockedByStatics: boolean): BlastResults;
  queryAABB(engine: Engine, lower: Vector2, upper: Vector2): BodyQueryResults;
  queryAABB(engine: Engine, lower: Vector2, upper: Vector2, filter: QueryFilter): BodyQueryResults;
  queryCircle(engine: Engine, center: Vector2, radius: number): BodyQueryResults;
  queryCircle(engine: Engine, center: Vector2, radius: number, filter: QueryFilter): BodyQueryResults;
  queryPoint(engine: Engine, point: Vector2): BodyQueryResults;
  queryPoint(engine: Engine, point: Vector2, filter: QueryFilter): BodyQueryResults;
  queryShape(engine: Engine, shape: Shape, position: Vector2, angle: number): BodyQueryResults;
  queryShape(engine: Engine, shape: Shape, position: Vector2, angle: number, filter: QueryFilter): BodyQueryResults;
  rayCastAll(engine: Engine, start: Vector2, end: Vector2): RayQueryResults;
  rayCastAll(engine: Engine, start: Vector2, end: Vector2, filter: QueryFilter): RayQueryResults;
  /** Holds one result, or none on a miss. `ignored` is usually the body that is looking. */
  rayCastNearest(engine: Engine, start: Vector2, end: Vector2): RayQueryResults;
  rayCastNearest(engine: Engine, start: Vector2, end: Vector2, filter: QueryFilter): RayQueryResults;
  rayCastNearest(engine: Engine, start: Vector2, end: Vector2, filter: QueryFilter, ignored: RigidBody): RayQueryResults;
  restoreState(engine: Engine, state: WorldState): void;
  /** Remembers every body and joint, for undo, checkpoints or rollback. */
  saveState(engine: Engine): WorldState;
  shapeCastAll(engine: Engine, shape: Shape, start: Vector2, angle: number, translation: Vector2): ShapeCastResults;
  shapeCastAll(engine: Engine, shape: Shape, start: Vector2, angle: number, translation: Vector2, filter: QueryFilter): ShapeCastResults;
  /** The first thing a shape would hit if it moved by `translation`. */
  shapeCastNearest(engine: Engine, shape: Shape, start: Vector2, angle: number, translation: Vector2): ShapeCastResults;
  shapeCastNearest(engine: Engine, shape: Shape, start: Vector2, angle: number, translation: Vector2, filter: QueryFilter): ShapeCastResults;
  shapeCastNearest(engine: Engine, shape: Shape, start: Vector2, angle: number, translation: Vector2, filter: QueryFilter, ignored: RigidBody): ShapeCastResults;
  sweepCircleAll(engine: Engine, start: Vector2, end: Vector2, radius: number): CircleSweepResults;
  sweepCircleAll(engine: Engine, start: Vector2, end: Vector2, radius: number, filter: QueryFilter): CircleSweepResults;
  sweepCircleNearest(engine: Engine, start: Vector2, end: Vector2, radius: number): CircleSweepResults;
  sweepCircleNearest(engine: Engine, start: Vector2, end: Vector2, radius: number, filter: QueryFilter): CircleSweepResults;
}

export interface PhysicsEngineOptions {
  /** Where to load `physics_engine.wasm` from. By default it is next to the script. */
  locateFile?(file: string, scriptDirectory: string): string;
  /** The contents of `physics_engine.wasm`, if you load it yourself. */
  wasmBinary?: ArrayBuffer | Uint8Array;
}

/** Loads the engine. Call it once and keep the module. */
export default function createPhysicsEngine(options?: PhysicsEngineOptions): Promise<PhysicsEngineModule>;
