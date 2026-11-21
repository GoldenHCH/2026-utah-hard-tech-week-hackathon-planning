import { readFileSync } from 'node:fs';
import { laneChangeWindows, laneOffsetAt } from '../src/autonomy/lanes';
import { createNeuralPolicy, validateDrivingPolicyModel } from '../src/autonomy/learned/policy';
import { buildTripLanePath } from '../src/autonomy/path';
import { planTrip } from '../src/autonomy/planner';
import type { IControlPolicyDescriptor } from '../src/autonomy/learned/types';
import { createTrafficGovernor, defaultTrafficGovernorParameters } from '../src/autonomy/traffic-governor';
import type { ControlPolicy } from '../src/autonomy/learned/types';
import { defaultVehicleParameters } from '../src/autonomy/types';
import type { IDrivablePath, IEdgeLanePlan, IRoadLocation, IVehicleState } from '../src/autonomy/types';
import { DemoScenario } from '../src/integration/demo-scenario';
import { RideSimulation } from '../src/integration/ride-simulation';
import { RobotaxiTrafficLink } from '../src/integration/traffic-link';
import { buildRoadGraph, roadLocationAtNode } from '../src/integration/world-to-road-graph';
import { createTrafficSystem } from '../src/simulation/traffic';
import { buildJunctionGeometry, narrowRoadMetres } from '../src/simulation/traffic/junctions';
import type { Movement } from '../src/simulation/traffic/junctions';
import { buildRoadNetwork, poseWithOffset } from '../src/simulation/traffic/lanes';
import type { RoadNetwork } from '../src/simulation/traffic/lanes';
import type { CrossingZone, ExternalVehicle, NpcVehicleState, SignalHeadState, TrafficSystem } from '../src/simulation/traffic';
import type { Point, WorldData, WorldEdge } from '../src/simulation/types';
import { World } from '../src/simulation/world';

interface ICheckRow {
  name: string;
  passed: boolean;
  details: string;
}

interface IBox {
  x: number;
  y: number;
  heading: number;
  halfLength: number;
  halfWidth: number;
}

interface IStopLine {
  line: number;
  kind: SignalHeadState['kind'];
  headId: number;
}

interface IRunStats {
  label: string;
  steps: number;
  overlaps: number;
  closestBodyGapMeters: number;
  signalPassages: number;
  redEntries: number;
  stopSignPassages: number;
  realStops: number;
  crossingConflicts: number;
  crossingPassages: number;
  yieldHolds: number;
  yieldHoldsWhileOtherRoadHeld: number;
  fallbacks: string[];
  governorHoldSteps: number;
  redStops: number;
  leadStops: number;
  longestLeadHoldSeconds: number;
  longestHoldSeconds: number;
  longestHoldCause: string;
  heldSeconds: number;
  deadlockReleases: number;
}

interface ISweptTarget {
  label: string;
  path: IDrivablePath;
  route: string[];
  lanePlans: IEdgeLanePlan[];
  index: number;
}

interface ISweepTruth {
  firstOverlapMeters: number;
  firstWithinMarginMeters: number;
  minimumGapMeters: number;
}

interface IScriptedCar {
  edge: WorldEdge;
  laneOffset: number;
  distance: number;
  speed: number;
  exitDistance: number;
}

const worldPath = new URL('../public/data/slc-world.json', import.meta.url);
const modelPath = new URL('../public/models/driving-policy.json', import.meta.url);
const trafficSeed = 7;
const vehicleCount = readVehicleCount();
const timeScale = 20;
const physicsStepSeconds = 0.02;
const advancePerStepSeconds = physicsStepSeconds / timeScale;
const robotaxiCentreAheadMeters = 1.4;
const robotaxiFrontMeters = 3.65;
const robotaxiRearMeters = 0.85;
const npcCentreAheadMeters = 1.25;
const npcFrontMeters = 3.5;
const npcRearMeters = 1;
const halfLengthMeters = 2.25;
const halfWidthMeters = 0.9;
const stopSearchMeters = 6;
const realStopSpeedMps = 0.2;
const yieldHoldSpeedMps = 0.5;
const rideTimeLimitSeconds = 45 * 60;
const demoStepLimit = 400000;
const predictionSlackSeconds = 60;
const scriptedCarId = 'scripted-cross-traffic';
const scriptedCarSpeedMps = 2;
const scriptedSpawnRobotaxiDistanceMeters = 90;
const scriptedStartBeforeHoldMeters = 12;
const crossingScenarioLimitSeconds = 240;
const maxLeadHoldSeconds = 90;
const maxHoldSeconds = 120;
const maxPredictionOvershootShare = 0.25;
const phantomJunction = { inEdge: 1469, outEdge: 1471, crossEdge: 741, crossLaneOffset: 3.5, approachMeters: 60 };
const phantomMaxLeadHoldSeconds = 5;
const phantomCrossLaneOffsets = [3.5, 7];
const crossingObstacleCase = { inEdge: 1469, outEdge: 1471, approachMeters: 60, offsetsMeters: [2.5, 3.0, 3.3], anglesDegrees: [60, 90], extraSeconds: 90 };
const crossingObstacleId = 'stalled-crossing-car';
const laneMismatchObstacle = { inEdge: 1154, outEdge: 650, approachMeters: 60, intoExitMeters: 4, extraSeconds: 90 };
const sweptBack = { laneChangeMinMeters: 3, alongsideBehindMeters: 0.25, alongsideSearchMeters: 3, alongsideStepMeters: 0.1, withinMarginMeters: 0.1, uTurnInEdge: 1413, uTurnOutEdge: 1414, uTurnApproachMeters: 15, uTurnSearchMeters: 40, tailgateGapMeters: 0.2, id: 'beside-or-behind' };
const exitRoom = { inEdge: 383, outEdge: 392, approachMeters: 40, exitMeters: 40, roomPastZoneMeters: 8, noRoomPastZoneMeters: 4, id: 'slow-exit-lead' };
const stopLineClearance = {
  marginMeters: 0.3,
  toleranceMeters: 0.02,
  cycleSampleSeconds: 80,
  trafficVehicleCount: 140,
  trafficSeconds: 600,
  exceptionEdgeIds: [375, 861, 995, 1025, 1169, 1280, 1290, 1319, 1341, 1344, 1347, 1350, 1486, 1500, 1507],
};
const redLineBlock = { approachEdge: 83, caughtEdge: 861, caughtLane: 0, caughtExitEdge: 865, exitEdge: 87, approachMeters: 60, limitSeconds: 1200, maxStopSeconds: 150, respawnSeconds: 20 };
const redLineReach = { nearBeforeLineMeters: 0.5, farBeforeLineMeters: 60, exitMeters: 10, waitLimitSeconds: 120, watchSeconds: 30, stepSeconds: 0.1 };
const sweptObstacle = {
  approachMeters: 25,
  horizonMeters: 90,
  resampleMeters: 0.1,
  offsetsMeters: [-5, -3.5, -2.6, -1.8, -1, -0.4, 0, 0.4, 1, 1.8, 2.6, 3.5, 5],
  anglesDegrees: [0, 45, 90],
  marginMeters: 0.3,
  clearSlackMeters: 0.05,
  reportSlackMeters: 0.05,
  id: 'stationary-obstacle',
};
const narrowRoad = { approachEdge: 377, narrowEdge: 374, oncomingEdge: 375, feederEdge: 373, vehicleCount: 4, pickupBeforeEndMeters: 40, feederDistanceMeters: 30, everySeconds: 6, streamSeconds: 150, maxWaitSeconds: 60 };
const narrowQueue = { caughtExitEdge: 171, caughtLane: 0, approachMeters: 60, destinationMeters: 15, limitSeconds: 1200 };
const narrowClaim = { farMeters: 60, farSpeedMps: 10, waitingMeters: 0.5, watchSeconds: 8 };
const deadlockRespawn = { edgeId: 12, robotaxiDistanceMeters: 70, npcDistanceMeters: 30, stepSeconds: 0.1, limitSeconds: 40, releaseSeconds: 20, slackSeconds: 5 };
const wrongWay = { edgesToTest: 20, clearOfEndsMeters: 30, farRouteEdgeId: 0 };
const predictionSweep = { idleSeconds: [0, 22.5, 30, 52.5] };
const yieldRelease = { lineMeters: 20, limitSeconds: 120, stepSeconds: 0.02, interruptAfterReleaseSeconds: 0.5, interruptSeconds: 35, rollingPeriodSeconds: 5, rollingPauseSeconds: 2.5 };
const yieldBlockerCheck = { otherId: 'priority-car', creditSeconds: 1.5, movingSpeedMps: 6 };
const offEdgeStop = { edgeId: 56, x: -106.3, y: -353.8, heading: Math.PI, distance: 216.71, laneOffset: 8.75 };
const offEdgeReleaseSeconds = 1.5;
const farOffRouteMeters = 50;
const unplaced = { obstacleAheadMeters: 20, maxHalfEdgeMeters: 80, releaseLimitSeconds: 5, holdShortMeters: 1 };
const mutualWaitCase = { vehicleCount: 140, seed: 7, idleSeconds: 250, maxStopSeconds: 60 };
const browserFrameRealSeconds = 0.1;
const browserIdleFramesBeforeDemo = 30;
const browserFrameLimit = 20000;
const rows: ICheckRow[] = [];

function readVehicleCount(): number {
  const raw = process.env.NPCS ?? process.argv[2] ?? '80';
  const count = Number(raw);

  if (!Number.isInteger(count) || count < 0) {
    throw new Error(`NPC count must be a non-negative integer, got ${raw}`);
  }

  return count;
}

function record(name: string, passed: boolean, details: string): void {
  rows.push({ name, passed, details });
}

function newStats(label: string): IRunStats {
  return {
    label,
    steps: 0,
    overlaps: 0,
    closestBodyGapMeters: Number.POSITIVE_INFINITY,
    signalPassages: 0,
    redEntries: 0,
    stopSignPassages: 0,
    realStops: 0,
    crossingConflicts: 0,
    crossingPassages: 0,
    yieldHolds: 0,
    yieldHoldsWhileOtherRoadHeld: 0,
    fallbacks: [],
    governorHoldSteps: 0,
    redStops: 0,
    leadStops: 0,
    longestLeadHoldSeconds: 0,
    longestHoldSeconds: 0,
    longestHoldCause: 'none',
    heldSeconds: 0,
    deadlockReleases: 0,
  };
}

function boxesOverlap(first: IBox, second: IBox): boolean {
  const axes = [first.heading, first.heading + Math.PI / 2, second.heading, second.heading + Math.PI / 2];
  const dx = second.x - first.x;
  const dy = second.y - first.y;

  for (const angle of axes) {
    const axisX = Math.cos(angle);
    const axisY = Math.sin(angle);
    const distance = Math.abs(dx * axisX + dy * axisY);

    if (distance > projectedRadius(first, axisX, axisY) + projectedRadius(second, axisX, axisY)) {
      return false;
    }
  }

  return true;
}

function projectedRadius(box: IBox, axisX: number, axisY: number): number {
  const along = Math.abs(Math.cos(box.heading) * axisX + Math.sin(box.heading) * axisY);
  const across = Math.abs(-Math.sin(box.heading) * axisX + Math.cos(box.heading) * axisY);

  return box.halfLength * along + box.halfWidth * across;
}

function bodyBox(x: number, y: number, heading: number, centreAhead: number): IBox {
  return {
    x: x + Math.cos(heading) * centreAhead,
    y: y + Math.sin(heading) * centreAhead,
    heading,
    halfLength: halfLengthMeters,
    halfWidth: halfWidthMeters,
  };
}

function projectDistance(points: readonly Point[], x: number, y: number): number {
  let travelled = 0;
  let bestDistance = 0;
  let bestLateral = Number.POSITIVE_INFINITY;

  for (let index = 1; index < points.length; index += 1) {
    const start = points[index - 1];
    const end = points[index];

    if (!start || !end) {
      continue;
    }

    const segmentX = end[0] - start[0];
    const segmentY = end[1] - start[1];
    const length = Math.hypot(segmentX, segmentY);

    if (length < 1e-6) {
      continue;
    }

    const fraction = Math.min(1, Math.max(0, ((x - start[0]) * segmentX + (y - start[1]) * segmentY) / (length * length)));
    const lateral = Math.hypot(x - start[0] - segmentX * fraction, y - start[1] - segmentY * fraction);

    if (lateral < bestLateral) {
      bestLateral = lateral;
      bestDistance = travelled + length * fraction;
    }

    travelled += length;
  }

  return bestDistance;
}

function poseAlong(edge: WorldEdge, distance: number, offset: number): { x: number; y: number; heading: number } {
  let travelled = 0;

  for (let index = 1; index < edge.points.length; index += 1) {
    const start = edge.points[index - 1];
    const end = edge.points[index];

    if (!start || !end) {
      continue;
    }

    const length = Math.hypot(end[0] - start[0], end[1] - start[1]);

    if (travelled + length >= distance || index === edge.points.length - 1) {
      const fraction = length < 1e-6 ? 0 : Math.min(1, Math.max(0, (distance - travelled) / length));
      const heading = Math.atan2(end[1] - start[1], end[0] - start[0]);
      const x = start[0] + (end[0] - start[0]) * fraction;
      const y = start[1] + (end[1] - start[1]) * fraction;

      return { x: x + Math.sin(heading) * offset, y: y - Math.cos(heading) * offset, heading };
    }

    travelled += length;
  }

  return { x: 0, y: 0, heading: 0 };
}

function stopLinesFrom(world: World, heads: readonly SignalHeadState[]): Map<number, IStopLine> {
  const lines = new Map<number, IStopLine>();

  for (const head of heads) {
    lines.set(head.approachEdgeId, { line: projectDistance(world.edgeById(head.approachEdgeId).points, head.x, head.y), kind: head.kind, headId: head.id });
  }

  return lines;
}

function roadInZone(zone: CrossingZone, edgeId: number, distance: number, rear: number, front: number): number | null {
  for (const entry of zone.entries) {
    if (entry.edgeId === edgeId && distance + front > entry.enterDistance && distance - rear < entry.exitDistance) {
      return entry.road;
    }
  }

  return null;
}

class HoldTracker {
  private leadStartedAtSeconds: number | null = null;
  private holdStartedAtSeconds: number | null = null;
  private holdCauses = new Set<string>();
  private previousSeconds: number | null = null;
  private longestLead = 0;
  private longestHold = 0;
  private longestHoldCause = 'none';
  private held = 0;

  public sample(simulation: RideSimulation): void {
    const governor = simulation.getGovernorState();
    const snapshot = simulation.getSnapshot();
    const nowSeconds = snapshot.window.nowSeconds;
    const elapsed = this.previousSeconds === null ? 0 : nowSeconds - this.previousSeconds;
    this.previousSeconds = nowSeconds;
    const holding = snapshot.isDriving && governor?.holding === true && governor.cause !== null;

    if (holding) {
      this.held += elapsed;
    }

    if (!holding || !governor?.cause) {
      this.leadStartedAtSeconds = null;
      this.holdStartedAtSeconds = null;
      this.holdCauses = new Set<string>();

      return;
    }

    this.holdStartedAtSeconds ??= nowSeconds;
    this.holdCauses.add(governor.cause);

    if (nowSeconds - this.holdStartedAtSeconds > this.longestHold) {
      this.longestHold = nowSeconds - this.holdStartedAtSeconds;
      this.longestHoldCause = [...this.holdCauses].join('+');
    }

    if (governor.cause !== 'lead') {
      this.leadStartedAtSeconds = null;

      return;
    }

    this.leadStartedAtSeconds ??= nowSeconds;
    this.longestLead = Math.max(this.longestLead, nowSeconds - this.leadStartedAtSeconds);
  }

  public writeTo(stats: IRunStats): void {
    stats.longestLeadHoldSeconds = this.longestLead;
    stats.longestHoldSeconds = this.longestHold;
    stats.longestHoldCause = this.longestHoldCause;
    stats.heldSeconds = this.held;
  }
}

class RunMonitor {
  private readonly simulation: RideSimulation;
  private readonly traffic: TrafficSystem;
  private readonly stopLines: Map<number, IStopLine>;
  private readonly zones: readonly CrossingZone[];
  private readonly stats: IRunStats;
  private previousEdgeId: number | null = null;
  private previousFront = 0;
  private minSpeedNearLine = Number.POSITIVE_INFINITY;
  private wasHoldingForYield = false;
  private wasInZone = false;
  private seenFallbacks = 0;
  private previousStopCause: string | null = null;
  private readonly holds = new HoldTracker();
  private passagesWhenScriptedEntered: number | null = null;
  public scripted: IScriptedCar | null = null;

  public constructor(world: World, simulation: RideSimulation, label: string) {

    this.simulation = simulation;
    const traffic = simulation.getTraffic();

    if (!traffic) {
      throw new Error('integration-check needs traffic on');
    }

    this.traffic = traffic;
    this.stopLines = stopLinesFrom(world, traffic.signals());
    this.zones = traffic.crossings();
    this.stats = newStats(label);
    const originalStep = traffic.step.bind(traffic);
    traffic.step = (dtSimSeconds: number, external: readonly ExternalVehicle[]): void => {
      this.moveScripted(dtSimSeconds);
      originalStep(dtSimSeconds, this.scripted ? [...external, this.scriptedExternal(this.scripted)] : external);
    };
  }

  public getStats(): IRunStats {
    return this.stats;
  }

  public getZones(): readonly CrossingZone[] {
    return this.zones;
  }

  public getPassagesWhenScriptedEntered(): number | null {
    return this.passagesWhenScriptedEntered;
  }

  public step(): void {
    this.simulation.advance(advancePerStepSeconds);
    this.stats.steps += 1;
    this.sample();
  }

  public scriptedExternal(car: IScriptedCar): ExternalVehicle {
    const pose = poseAlong(car.edge, car.distance, car.laneOffset);

    return { id: scriptedCarId, x: pose.x, y: pose.y, heading: pose.heading, speed: car.speed, length: 4.5, width: 1.8 };
  }

  private moveScripted(dtSimSeconds: number): void {
    if (!this.scripted) {
      return;
    }

    this.scripted.distance += this.scripted.speed * dtSimSeconds;

    if (this.scripted.distance > this.scripted.exitDistance + 8) {
      this.scripted = null;
    }
  }

  private sample(): void {
    const snapshot = this.simulation.getSnapshot();
    const car = snapshot.car;
    const npcs = this.traffic.vehicles();
    const taxiBox = bodyBox(car.x, car.y, car.heading, robotaxiCentreAheadMeters);
    const others: { box: IBox; edgeId: number; distance: number; rear: number; front: number }[] = npcs
      .filter((npc) => Math.abs(npc.x - car.x) < 15 && Math.abs(npc.y - car.y) < 15)
      .map((npc: NpcVehicleState) => ({
        box: bodyBox(npc.x, npc.y, npc.heading, npcCentreAheadMeters),
        edgeId: npc.edgeId,
        distance: npc.distanceAlongEdge,
        rear: npcRearMeters,
        front: npcFrontMeters,
      }));

    if (this.scripted) {
      const external = this.scriptedExternal(this.scripted);
      others.push({
        box: bodyBox(external.x, external.y, external.heading, npcCentreAheadMeters),
        edgeId: this.scripted.edge.id,
        distance: this.scripted.distance,
        rear: npcRearMeters,
        front: npcFrontMeters,
      });
    }

    for (const other of others) {
      this.stats.closestBodyGapMeters = Math.min(this.stats.closestBodyGapMeters, Math.hypot(other.box.x - taxiBox.x, other.box.y - taxiBox.y));

      if (boxesOverlap(taxiBox, other.box)) {
        this.stats.overlaps += 1;
      }
    }

    const governor = this.simulation.getGovernorState();

    if (governor?.holding) {
      this.stats.governorHoldSteps += 1;
    }

    this.stats.deadlockReleases = governor?.deadlockReleases ?? 0;

    const stopCause = governor?.holding && car.speed < 0.1 && snapshot.isDriving ? governor.cause : null;

    if (stopCause !== this.previousStopCause && stopCause === 'red') {
      this.stats.redStops += 1;
    }

    if (stopCause !== this.previousStopCause && stopCause === 'lead') {
      this.stats.leadStops += 1;
    }

    this.previousStopCause = stopCause;
    this.holds.sample(this.simulation);
    this.holds.writeTo(this.stats);
    this.noteScriptedEntry();

    const fallbackCount = snapshot.driver.fallbackCount;

    if (fallbackCount > this.seenFallbacks) {
      this.seenFallbacks = fallbackCount;
      this.stats.fallbacks.push(snapshot.driver.lastFallback ? `${snapshot.driver.lastFallback.reason} on ${snapshot.driver.lastFallback.streetName}` : 'unknown');
    }

    const projection = snapshot.isDriving ? this.simulation.getTrafficLink()?.getLastProjection() : null;

    if (!projection) {
      this.previousEdgeId = null;

      return;
    }

    const front = projection.distanceAlongEdge + robotaxiFrontMeters;
    this.sampleStopLines(projection.edgeId, front, car.speed);
    this.sampleCrossings(projection.edgeId, projection.distanceAlongEdge, car.speed, governor?.cause === 'yield', npcs);
    this.previousEdgeId = projection.edgeId;
    this.previousFront = front;
  }

  private noteScriptedEntry(): void {
    const scripted = this.scripted;

    if (!scripted || this.passagesWhenScriptedEntered !== null) {
      return;
    }

    if (this.zones.some((zone) => roadInZone(zone, scripted.edge.id, scripted.distance, npcRearMeters, npcFrontMeters) !== null)) {
      this.passagesWhenScriptedEntered = this.stats.crossingPassages;
    }
  }

  private sampleStopLines(edgeId: number, front: number, speed: number): void {
    if (edgeId !== this.previousEdgeId) {
      this.minSpeedNearLine = Number.POSITIVE_INFINITY;
    }

    const stop = this.stopLines.get(edgeId);

    if (!stop) {
      return;
    }

    if (front >= stop.line - stopSearchMeters && front <= stop.line + 0.5) {
      this.minSpeedNearLine = Math.min(this.minSpeedNearLine, speed);
    }

    if (edgeId !== this.previousEdgeId || !(this.previousFront < stop.line && front >= stop.line)) {
      return;
    }

    if (stop.kind === 'signal') {
      this.stats.signalPassages += 1;
      const head = this.traffic.signals().find((candidate) => candidate.id === stop.headId);

      if (head?.phase === 'red') {
        this.stats.redEntries += 1;
      }
    } else {
      this.stats.stopSignPassages += 1;

      if (this.minSpeedNearLine < realStopSpeedMps) {
        this.stats.realStops += 1;
      }
    }
  }

  private sampleCrossings(edgeId: number, distance: number, speed: number, yielding: boolean, npcs: readonly NpcVehicleState[]): void {
    let inZone = false;

    for (const zone of this.zones) {
      const taxiRoad = roadInZone(zone, edgeId, distance, robotaxiRearMeters, robotaxiFrontMeters);
      const approachEntry = zone.entries.find((entry) => entry.edgeId === edgeId && distance + robotaxiFrontMeters <= entry.enterDistance);

      if (taxiRoad !== null) {
        inZone = true;
        const otherRoadInside =
          npcs.some((npc) => {
            const road = roadInZone(zone, npc.edgeId, npc.distanceAlongEdge, npcRearMeters, npcFrontMeters);

            return road !== null && road !== taxiRoad;
          }) || this.scriptedRoadInZone(zone, taxiRoad);

        if (otherRoadInside) {
          this.stats.crossingConflicts += 1;
        }
      }

      const holdingShort = approachEntry !== undefined && yielding && speed < yieldHoldSpeedMps;

      if (holdingShort && !this.wasHoldingForYield) {
        this.stats.yieldHolds += 1;
        const otherRoadBusy =
          npcs.some((npc) => {
            const road = roadInZone(zone, npc.edgeId, npc.distanceAlongEdge, npcRearMeters + 15, npcFrontMeters);

            return road !== null && road !== approachEntry.road;
          }) || this.scriptedApproaching(zone, approachEntry.road);

        if (otherRoadBusy) {
          this.stats.yieldHoldsWhileOtherRoadHeld += 1;
        }
      }

      this.wasHoldingForYield = holdingShort || (this.wasHoldingForYield && approachEntry !== undefined && yielding);
    }

    if (inZone && !this.wasInZone) {
      this.stats.crossingPassages += 1;
    }

    this.wasInZone = inZone;
  }

  private scriptedApproaching(zone: CrossingZone, taxiRoad: number): boolean {
    if (!this.scripted) {
      return false;
    }

    const road = roadInZone(zone, this.scripted.edge.id, this.scripted.distance, npcRearMeters + 15, npcFrontMeters);

    return road !== null && road !== taxiRoad;
  }

  private scriptedRoadInZone(zone: CrossingZone, taxiRoad: number): boolean {
    if (!this.scripted) {
      return false;
    }

    const road = roadInZone(zone, this.scripted.edge.id, this.scripted.distance, npcRearMeters, npcFrontMeters);

    return road !== null && road !== taxiRoad;
  }
}

function createSimulation(world: World, neural: IControlPolicyDescriptor | null, count = vehicleCount, seed = trafficSeed): RideSimulation {
  const simulation = new RideSimulation(world, { timeScale, traffic: { seed, vehicleCount: count } });

  if (neural) {
    simulation.setNeuralDescriptor(neural);
  }

  return simulation;
}

function runPlainRide(world: World, neural: IControlPolicyDescriptor | null, label: string): IRunStats {
  const simulation = createSimulation(world, neural);
  const monitor = new RunMonitor(world, simulation, label);
  const home = simulation.getSnapshot().home;
  const venue = roadLocationAtNode(world, world.landmark('venue').nodeId);
  const decision = simulation.requestRide(home, venue);
  const padding = decision.legs?.extraDelaySeconds ?? 0;
  const stepLimit = Math.round(rideTimeLimitSeconds / physicsStepSeconds);

  while (simulation.getSnapshot().state !== 'PARKED_AT_OWNER' && monitor.getStats().steps < stepLimit) {
    monitor.step();
  }

  const snapshot = simulation.getSnapshot();
  const predicted = snapshot.window.predictedReturnAtSeconds;
  const actual = snapshot.window.actualReturnAtSeconds;
  const parked = snapshot.state === 'PARKED_AT_OWNER' && actual !== null;
  record(`${label}: accepted and parks at owner`, decision.accepted && parked, `${decision.reason}; state ${snapshot.state}`);
  recordPrediction(label, decision.decidedAtSeconds, predicted, actual, padding, monitor.getStats().heldSeconds);

  return monitor.getStats();
}

function recordPrediction(label: string, decidedAtSeconds: number, predicted: number | null, actual: number | null, padding: number, heldSeconds: number): void {
  const predictedTrip = predicted === null ? null : predicted - decidedAtSeconds;
  const actualTrip = actual === null ? null : actual - decidedAtSeconds;
  const freeTrip = predictedTrip === null ? null : predictedTrip - padding;
  const creditedHold = Math.min(heldSeconds, padding);
  const stallBound = freeTrip === null ? null : freeTrip + creditedHold + predictionSlackSeconds;
  record(
    `${label}: no stall (actual <= unpadded prediction + governor holds up to the signal allowance + ${predictionSlackSeconds} s)`,
    stallBound !== null && actualTrip !== null && actualTrip <= stallBound,
    `unpadded ${freeTrip?.toFixed(0) ?? 'n/a'} s + held ${heldSeconds.toFixed(0)} s (credited ${creditedHold.toFixed(0)} s of the ${padding.toFixed(0)} s allowance) + ${predictionSlackSeconds} s = ${stallBound?.toFixed(0) ?? 'n/a'} s, actual ${actualTrip?.toFixed(0) ?? 'n/a'} s`,
  );
  record(
    `${label}: back no later than predicted, prediction at most ${maxPredictionOvershootShare * 100}% above actual`,
    predictedTrip !== null && actualTrip !== null && actualTrip <= predictedTrip && predictedTrip <= actualTrip * (1 + maxPredictionOvershootShare),
    `predicted ${predictedTrip?.toFixed(0) ?? 'n/a'} s incl. ${padding.toFixed(0)} s signal allowance, actual ${actualTrip?.toFixed(0) ?? 'n/a'} s`,
  );
}

function checkPredictionPhaseSweep(world: World): void {
  const outcomes: string[] = [];
  let late = 0;
  let overshoot = 0;

  for (const idleSeconds of predictionSweep.idleSeconds) {
    const simulation = createSimulation(world, null);

    for (let elapsed = 0; elapsed < idleSeconds; elapsed += physicsStepSeconds) {
      simulation.advance(advancePerStepSeconds);
    }

    const decision = simulation.requestRide(simulation.getSnapshot().home, roadLocationAtNode(world, world.landmark('airport').nodeId, 8));
    const stepLimit = Math.round(rideTimeLimitSeconds / physicsStepSeconds);
    let steps = 0;

    while (decision.accepted && simulation.getSnapshot().state !== 'PARKED_AT_OWNER' && steps < stepLimit) {
      simulation.advance(advancePerStepSeconds);
      steps += 1;
    }

    const window = simulation.getSnapshot().window;
    const predicted = window.predictedReturnAtSeconds === null ? Number.NaN : window.predictedReturnAtSeconds - decision.decidedAtSeconds;
    const actual = window.actualReturnAtSeconds === null ? Number.NaN : window.actualReturnAtSeconds - decision.decidedAtSeconds;

    if (!(actual <= predicted)) {
      late += 1;
    }

    if (!(predicted <= actual * (1 + maxPredictionOvershootShare))) {
      overshoot += 1;
    }

    outcomes.push(`start +${idleSeconds} s: predicted ${predicted.toFixed(0)} s, actual ${actual.toFixed(0)} s`);
  }

  record(
    `home to airport at ${predictionSweep.idleSeconds.length} signal phases: back no later than predicted, at most ${maxPredictionOvershootShare * 100}% above`,
    late === 0 && overshoot === 0,
    `${late} late, ${overshoot} over; ${outcomes.join('; ')}`,
  );
}

function runStopSignRide(world: World, neural: IControlPolicyDescriptor | null, label: string): IRunStats {
  const simulation = createSimulation(world, neural);
  const monitor = new RunMonitor(world, simulation, label);
  const home = simulation.getSnapshot().home;
  const homeEdge = world.edgeById(Number(home.edgeId));
  const homePoint = homeEdge.points[0] ?? [0, 0];
  const stopHeads = (simulation.getTraffic()?.signals() ?? [])
    .filter((head) => head.kind === 'stop')
    .sort((first, second) => Math.hypot(first.x - homePoint[0], first.y - homePoint[1]) - Math.hypot(second.x - homePoint[0], second.y - homePoint[1]));
  let chosen = '';

  for (const head of stopHeads.slice(0, 8)) {
    const approach = world.edgeById(head.approachEdgeId);
    const line = projectDistance(approach.points, head.x, head.y);
    const exit = world.outgoingEdges(approach.to).find((edge) => edge.id !== approach.oppositeEdgeId && edge.length > 40);

    if (line < 20 || !exit) {
      continue;
    }

    const decision = simulation.requestRide(
      { edgeId: String(approach.id), distanceAlongEdgeMeters: line - 15 },
      { edgeId: String(exit.id), distanceAlongEdgeMeters: 25 },
    );

    if (decision.accepted) {
      chosen = `${approach.name || 'unnamed'} stop sign at node ${approach.to}`;
      break;
    }
  }

  const stepLimit = Math.round(rideTimeLimitSeconds / physicsStepSeconds);

  while (chosen && simulation.getSnapshot().state !== 'PARKED_AT_OWNER' && monitor.getStats().steps < stepLimit) {
    monitor.step();
  }

  const stats = monitor.getStats();
  record(
    `${label}: ride through a stop sign parks at owner`,
    chosen !== '' && simulation.getSnapshot().state === 'PARKED_AT_OWNER' && stats.stopSignPassages > 0,
    chosen ? `${chosen}; ${stats.stopSignPassages} stop lines crossed; state ${simulation.getSnapshot().state}` : 'no stop-sign ride accepted',
  );

  return stats;
}

function runDemo(world: World, neural: IControlPolicyDescriptor | null, label: string): IRunStats {
  const simulation = createSimulation(world, neural);
  const monitor = new RunMonitor(world, simulation, label);
  const demo = new DemoScenario(simulation);
  demo.start();

  while (demo.getStep() !== 'done' && monitor.getStats().steps < demoStepLimit) {
    monitor.step();
    demo.update();
  }

  const summary = demo.getSummary();
  const snapshot = simulation.getSnapshot();
  record(`${label}: demo reaches done and parks`, demo.getStep() === 'done' && snapshot.state === 'PARKED_AT_OWNER', `step ${demo.getStep()}, state ${snapshot.state}`);
  record(`${label}: request 1 accepted`, summary?.firstRide.decision.accepted === true, summary?.firstRide.decision.reason ?? 'no summary');
  record(
    `${label}: request 2 declined`,
    summary?.secondRide.decision.accepted === false,
    summary?.secondRide.decision.reason ?? 'no summary',
  );

  if (summary) {
    recordPrediction(label, summary.firstRide.decision.decidedAtSeconds, summary.firstRide.predictedReturnAtSeconds, summary.firstRide.actualReturnAtSeconds, summary.firstRide.decision.legs?.extraDelaySeconds ?? 0, monitor.getStats().heldSeconds);
  }

  return monitor.getStats();
}

function runBrowserPacedDemo(world: World, neural: IControlPolicyDescriptor | null, label: string): IRunStats {
  const simulation = createSimulation(world, neural);
  const stats = newStats(label);
  const holds = new HoldTracker();
  const demo = new DemoScenario(simulation);
  const advanceFrame = (): void => {
    simulation.advance(browserFrameRealSeconds);
    stats.steps += 1;
    holds.sample(simulation);
  };

  for (let frame = 0; frame < browserIdleFramesBeforeDemo; frame += 1) {
    advanceFrame();
  }

  demo.start();

  while (demo.getStep() !== 'done' && stats.steps < browserFrameLimit) {
    advanceFrame();
    demo.update();
  }

  holds.writeTo(stats);
  const summary = demo.getSummary();
  record(
    `${label}: demo reaches done and parks`,
    demo.getStep() === 'done' && simulation.getSnapshot().state === 'PARKED_AT_OWNER',
    `${stats.steps} frames of ${browserFrameRealSeconds} s real (${browserFrameRealSeconds * timeScale} s sim each), step ${demo.getStep()}, state ${simulation.getSnapshot().state}, longest lead hold ${stats.longestLeadHoldSeconds.toFixed(1)} s`,
  );

  if (summary) {
    recordPrediction(label, summary.firstRide.decision.decidedAtSeconds, summary.firstRide.predictedReturnAtSeconds, summary.firstRide.actualReturnAtSeconds, summary.firstRide.decision.legs?.extraDelaySeconds ?? 0, stats.heldSeconds);
  }

  return stats;
}

function runCrossingYield(world: World, neural: IControlPolicyDescriptor | null, label: string): IRunStats {
  const simulation = createSimulation(world, neural);
  const monitor = new RunMonitor(world, simulation, label);
  const zone = monitor.getZones()[0];

  if (!zone) {
    record(`${label}: crossing exists`, false, 'no virtual crossing in the world');

    return monitor.getStats();
  }

  const airport = roadLocationAtNode(world, world.landmark('airport').nodeId, 8);
  const venue = roadLocationAtNode(world, world.landmark('venue').nodeId, 8);
  simulation.requestRide(airport, venue);
  let spawned = false;
  let spawnedAtStep = 0;
  let passedAfterSpawn = false;
  let passagesAtSpawn = 0;
  const stepLimit = Math.round(rideTimeLimitSeconds / physicsStepSeconds);

  while (monitor.getStats().steps < stepLimit) {
    monitor.step();
    const projection = simulation.getTrafficLink()?.getLastProjection();
    const state = simulation.getSnapshot().state;

    if (!spawned && state === 'DRIVING_TO_DESTINATION' && projection) {
      const taxiEntry = zone.entries.find((entry) => entry.edgeId === projection.edgeId);
      const ahead = taxiEntry ? taxiEntry.enterDistance - projection.distanceAlongEdge : Number.POSITIVE_INFINITY;
      const distanceToCrossing = Math.hypot(simulation.getSnapshot().car.x - zone.x, simulation.getSnapshot().car.y - zone.y);

      if ((taxiEntry && ahead < scriptedSpawnRobotaxiDistanceMeters) || distanceToCrossing < scriptedSpawnRobotaxiDistanceMeters) {
        const taxiRoad = taxiEntry?.road ?? 0;
        const crossEntry = zone.entries.find((entry) => entry.road !== taxiRoad && entry.enterDistance > scriptedStartBeforeHoldMeters + 5);

        if (crossEntry) {
          const edge = world.edgeById(crossEntry.edgeId);
          monitor.scripted = {
            edge,
            laneOffset: edge.width / 4,
            distance: crossEntry.enterDistance - 3.5 - scriptedStartBeforeHoldMeters,
            speed: scriptedCarSpeedMps,
            exitDistance: crossEntry.exitDistance,
          };
          spawned = true;
          spawnedAtStep = monitor.getStats().steps;
          passagesAtSpawn = monitor.getStats().crossingPassages;
        }
      }
    }

    const passagesWhenEntered = monitor.getPassagesWhenScriptedEntered();

    if (spawned && passagesWhenEntered !== null && monitor.getStats().crossingPassages > Math.max(passagesAtSpawn, passagesWhenEntered)) {
      passedAfterSpawn = true;
    }

    if (passedAfterSpawn && monitor.scripted === null) {
      break;
    }

    if (spawned && (monitor.getStats().steps - spawnedAtStep) * physicsStepSeconds > crossingScenarioLimitSeconds) {
      break;
    }
  }

  const stats = monitor.getStats();
  const seconds = ((stats.steps - spawnedAtStep) * physicsStepSeconds).toFixed(1);
  record(`${label}: scripted cross traffic placed`, spawned, spawned ? `500 West car at ${scriptedCarSpeedMps} m/s claims the crossing first` : 'robotaxi never approached the crossing');
  record(
    `${label}: robotaxi held short, then proceeded`,
    stats.yieldHoldsWhileOtherRoadHeld >= 1 && passedAfterSpawn,
    `${stats.yieldHolds} yield holds (${stats.yieldHoldsWhileOtherRoadHeld} with the scripted car or an NPC on the other road), scripted car entered the crossing ${monitor.getPassagesWhenScriptedEntered() === null ? 'no' : 'yes'}, robotaxi crossed after it ${passedAfterSpawn ? 'yes' : 'no'} ${seconds} s after the scripted car appeared`,
  );

  return stats;
}

function runPhantomJunction(world: World, crossLaneOffset: number): IRunStats {
  const label = `phantom-lead junction ${crossLaneOffset} m`;
  const simulation = createSimulation(world, null, 0);
  const monitor = new RunMonitor(world, simulation, label);
  const traffic = simulation.getTraffic();
  const crossLine = traffic ? stopLinesFrom(world, traffic.signals()).get(phantomJunction.crossEdge) : undefined;
  const inEdge = world.edgeById(phantomJunction.inEdge);

  if (!crossLine) {
    record(`${label}: robotaxi does not follow a car waiting at the cross street's line`, false, `no signal head on edge ${phantomJunction.crossEdge}`);

    return monitor.getStats();
  }

  monitor.scripted = {
    edge: world.edgeById(phantomJunction.crossEdge),
    laneOffset: crossLaneOffset,
    distance: crossLine.line - npcFrontMeters,
    speed: 0,
    exitDistance: Number.POSITIVE_INFINITY,
  };
  const decision = simulation.requestRide(
    { edgeId: String(phantomJunction.inEdge), distanceAlongEdgeMeters: inEdge.length - phantomJunction.approachMeters },
    { edgeId: String(phantomJunction.outEdge), distanceAlongEdgeMeters: 30 },
  );
  const stepLimit = Math.round(rideTimeLimitSeconds / physicsStepSeconds);
  let leadSightings = 0;

  while (decision.accepted && simulation.getSnapshot().state !== 'TRIP_COMPLETED' && monitor.getStats().steps < stepLimit) {
    monitor.step();

    if (simulation.getSnapshot().isDriving && simulation.getTrafficLink()?.getLastResult()?.leadVehicle) {
      leadSightings += 1;
    }
  }

  const stats = monitor.getStats();
  record(
    `${label}: robotaxi never treats a car waiting at the cross street's line as a lead`,
    simulation.getSnapshot().state === 'TRIP_COMPLETED' && leadSightings === 0 && stats.longestLeadHoldSeconds <= phantomMaxLeadHoldSeconds && stats.redEntries === 0,
    `node 604, edge ${phantomJunction.inEdge} past a car stopped at edge ${phantomJunction.crossEdge}'s line ${crossLaneOffset} m right of its centreline: ${leadSightings} steps with a lead, longest lead hold ${stats.longestLeadHoldSeconds.toFixed(1)} s (limit ${phantomMaxLeadHoldSeconds} s), ${stats.redEntries} red entries, state ${simulation.getSnapshot().state}`,
  );

  return stats;
}

function crossingObstacleRide(world: World, obstacle: ExternalVehicle | null, limitSeconds: number): { closest: IBox | null; overlaps: number; minGap: number; completed: boolean; seconds: number } {
  const simulation = createSimulation(world, null, 0);
  const traffic = simulation.getTraffic();
  const inEdge = world.edgeById(crossingObstacleCase.inEdge);
  const node = world.nodeById(inEdge.to);

  if (traffic && obstacle) {
    const originalStep = traffic.step.bind(traffic);
    traffic.step = (dtSimSeconds: number, external: readonly ExternalVehicle[]): void => originalStep(dtSimSeconds, [...external, obstacle]);
  }

  const decision = simulation.requestRide(
    { edgeId: String(crossingObstacleCase.inEdge), distanceAlongEdgeMeters: inEdge.length - crossingObstacleCase.approachMeters },
    { edgeId: String(crossingObstacleCase.outEdge), distanceAlongEdgeMeters: 30 },
  );
  const obstacleBox = obstacle ? bodyBox(obstacle.x, obstacle.y, obstacle.heading, npcCentreAheadMeters) : null;
  const stepLimit = Math.round(limitSeconds / physicsStepSeconds);
  let closest: IBox | null = null;
  let closestDistance = Number.POSITIVE_INFINITY;
  let overlaps = 0;
  let minGap = Number.POSITIVE_INFINITY;
  let steps = 0;

  while (decision.accepted && simulation.getSnapshot().state !== 'TRIP_COMPLETED' && steps < stepLimit) {
    simulation.advance(advancePerStepSeconds);
    steps += 1;
    const car = simulation.getSnapshot().car;
    const taxiBox = bodyBox(car.x, car.y, car.heading, robotaxiCentreAheadMeters);
    const toNode = Math.hypot(taxiBox.x - node.x, taxiBox.y - node.y);

    if (toNode < closestDistance) {
      closestDistance = toNode;
      closest = taxiBox;
    }

    if (obstacleBox) {
      minGap = Math.min(minGap, Math.hypot(taxiBox.x - obstacleBox.x, taxiBox.y - obstacleBox.y));

      if (boxesOverlap(taxiBox, obstacleBox)) {
        overlaps += 1;
      }
    }
  }

  return { closest, overlaps, minGap, completed: simulation.getSnapshot().state === 'TRIP_COMPLETED', seconds: steps * physicsStepSeconds };
}

function checkCrossingObstacles(world: World): void {
  const reference = crossingObstacleRide(world, null, rideTimeLimitSeconds);
  const through = reference.closest;

  if (!through || !reference.completed) {
    record('stalled car across the junction path is never overlapped', false, `reference ride through node 604 did not complete (${reference.seconds.toFixed(0)} s)`);

    return;
  }

  const outcomes: string[] = [];
  let overlaps = 0;

  for (const angleDegrees of crossingObstacleCase.anglesDegrees) {
    for (const offset of crossingObstacleCase.offsetsMeters) {
      const heading = through.heading - Math.PI / 2 + ((90 - angleDegrees) * Math.PI) / 180;
      const centreX = through.x + Math.cos(through.heading + Math.PI / 2) * offset;
      const centreY = through.y + Math.sin(through.heading + Math.PI / 2) * offset;
      const obstacle: ExternalVehicle = {
        id: crossingObstacleId,
        x: centreX - Math.cos(heading) * npcCentreAheadMeters,
        y: centreY - Math.sin(heading) * npcCentreAheadMeters,
        heading,
        speed: 0,
        length: 4.5,
        width: 1.8,
      };
      const ride = crossingObstacleRide(world, obstacle, reference.seconds + crossingObstacleCase.extraSeconds);
      overlaps += ride.overlaps;
      outcomes.push(`${offset} m at ${angleDegrees} deg: ${ride.completed ? 'passed' : 'waited'}, ${ride.overlaps} overlapping samples`);
    }
  }

  record(
    'stalled car across the junction path is never overlapped',
    overlaps === 0,
    `car stalled across the robotaxi's path through node 604 (${crossingObstacleCase.inEdge}->${crossingObstacleCase.outEdge}), centre offset from the path: ${outcomes.join('; ')}`,
  );
}

function boxSeparation(first: IBox, second: IBox): number {
  const dx = second.x - first.x;
  const dy = second.y - first.y;
  let separation = Number.NEGATIVE_INFINITY;

  for (const angle of [first.heading, first.heading + Math.PI / 2, second.heading, second.heading + Math.PI / 2]) {
    const axisX = Math.cos(angle);
    const axisY = Math.sin(angle);
    separation = Math.max(separation, Math.abs(dx * axisX + dy * axisY) - projectedRadius(first, axisX, axisY) - projectedRadius(second, axisX, axisY));
  }

  return separation;
}

function nearestPathIndex(path: IDrivablePath, x: number, y: number): number {
  let best = 0;
  let bestDistance = Number.POSITIVE_INFINITY;

  path.points.forEach((point, index) => {
    const distance = Math.hypot(point.x - x, point.y - y);

    if (distance < bestDistance) {
      bestDistance = distance;
      best = index;
    }
  });

  return best;
}

function sweptTruth(path: IDrivablePath, startIndex: number, obstacle: IBox): ISweepTruth {
  const start = path.points[startIndex];
  let firstOverlapMeters = Number.POSITIVE_INFINITY;
  let firstWithinMarginMeters = Number.POSITIVE_INFINITY;
  let minimumGapMeters = Number.POSITIVE_INFINITY;

  if (!start) {
    return { firstOverlapMeters, firstWithinMarginMeters, minimumGapMeters };
  }

  for (let index = startIndex; index + 1 < path.points.length; index += 1) {
    const from = path.points[index];
    const to = path.points[index + 1];

    if (!from || !to || from.distanceAlongPath - start.distanceAlongPath > sweptObstacle.horizonMeters) {
      break;
    }

    const span = Math.max(1e-6, to.distanceAlongPath - from.distanceAlongPath);
    const turn = Math.atan2(Math.sin(to.heading - from.heading), Math.cos(to.heading - from.heading));

    for (let along = 0; along < span; along += sweptObstacle.resampleMeters) {
      const share = along / span;
      const heading = from.heading + turn * share;
      const body = bodyBox(from.x + (to.x - from.x) * share, from.y + (to.y - from.y) * share, heading, robotaxiCentreAheadMeters);
      const gap = boxSeparation(body, obstacle);
      minimumGapMeters = Math.min(minimumGapMeters, gap);

      if (gap < 0 && !Number.isFinite(firstOverlapMeters)) {
        firstOverlapMeters = from.distanceAlongPath + along - start.distanceAlongPath;
      }

      if (gap < sweptObstacle.marginMeters && !Number.isFinite(firstWithinMarginMeters)) {
        firstWithinMarginMeters = from.distanceAlongPath + along - start.distanceAlongPath;
      }
    }
  }

  return { firstOverlapMeters, firstWithinMarginMeters, minimumGapMeters };
}

function sweptTargets(world: World): ISweptTarget[] {
  const graph = buildRoadGraph(world);
  const targets: ISweptTarget[] = [];
  const plan = (from: IRoadLocation, to: IRoadLocation): { path: IDrivablePath; route: string[]; lanePlans: IEdgeLanePlan[] } | null => {
    const trip = planTrip(graph, from, to);

    if (trip.kind !== 'found') {
      return null;
    }

    const lanePath = buildTripLanePath(graph, trip);

    return { path: lanePath.path, route: trip.edgeIds, lanePlans: lanePath.lanePlans };
  };
  const atEdge = (edgeId: number, distance: number, plans: readonly IEdgeLanePlan[]): Point => {
    const lanePlan = plans.find((candidate) => candidate.edgeId === String(edgeId));
    const pose = poseAlong(world.edgeById(edgeId), distance, lanePlan ? laneOffsetAt(lanePlan, distance) : 0);

    return [pose.x, pose.y];
  };
  const crossing = world.edgeById(crossingObstacleCase.inEdge);
  const through604 = plan(
    { edgeId: String(crossingObstacleCase.inEdge), distanceAlongEdgeMeters: crossing.length - crossingObstacleCase.approachMeters },
    { edgeId: String(crossingObstacleCase.outEdge), distanceAlongEdgeMeters: 30 },
  );

  if (through604) {
    const node = world.nodeById(crossing.to);
    targets.push({ label: `node ${crossing.to} straight`, ...through604, index: nearestPathIndex(through604.path, node.x, node.y) });
  }

  const mismatch = world.edgeById(laneMismatchObstacle.inEdge);
  const through189 = plan(
    { edgeId: String(laneMismatchObstacle.inEdge), distanceAlongEdgeMeters: mismatch.length - laneMismatchObstacle.approachMeters },
    { edgeId: String(laneMismatchObstacle.outEdge), distanceAlongEdgeMeters: 30 },
  );

  if (through189) {
    const point = atEdge(laneMismatchObstacle.outEdge, laneMismatchObstacle.intoExitMeters, through189.lanePlans);
    targets.push({ label: `node ${mismatch.to} four lanes into two`, ...through189, index: nearestPathIndex(through189.path, point[0], point[1]) });
  }

  const demo = plan(roadLocationAtNode(world, world.landmark('airport').nodeId, 8), roadLocationAtNode(world, world.landmark('venue').nodeId, 8));

  if (demo) {
    for (const turn of ['left', 'right'] as const) {
      const turnIndex = demo.lanePlans.findIndex((lanePlan, index) => lanePlan.turn === turn && index + 1 < demo.lanePlans.length);
      const edgeId = demo.route[turnIndex];

      if (turnIndex >= 0 && edgeId !== undefined) {
        const node = world.nodeById(world.edgeById(Number(edgeId)).to);
        targets.push({ label: `demo ${turn} turn at node ${node.id}`, ...demo, index: nearestPathIndex(demo.path, node.x, node.y) });
      }
    }

    const changing = demo.lanePlans.find((lanePlan) => laneChangeWindows(lanePlan).length > 0);
    const window = changing ? laneChangeWindows(changing)[0] : undefined;

    if (changing && window) {
      const point = atEdge(Number(changing.edgeId), (window.fromDistanceMeters + window.toDistanceMeters) / 2, demo.lanePlans);
      targets.push({ label: `demo lane change on edge ${changing.edgeId}`, ...demo, index: nearestPathIndex(demo.path, point[0], point[1]) });
    }
  }

  return targets;
}

function exitRoomHold(world: World, leadRearPastZoneMeters: number): { hold: string; lead: boolean; startZone: number } {
  const graph = buildRoadGraph(world);
  const inEdge = world.edgeById(exitRoom.inEdge);
  const trip = planTrip(
    graph,
    { edgeId: String(exitRoom.inEdge), distanceAlongEdgeMeters: inEdge.length - exitRoom.approachMeters },
    { edgeId: String(exitRoom.outEdge), distanceAlongEdgeMeters: exitRoom.exitMeters },
  );
  const network = buildRoadNetwork(world);
  const geometry = buildJunctionGeometry(network);
  const startZone = geometry.startZone[network.edgeIndexById.get(exitRoom.outEdge) ?? -1] ?? 0;

  if (trip.kind !== 'found') {
    return { hold: 'unreachable', lead: false, startZone };
  }

  const lanePath = buildTripLanePath(graph, trip);
  const start = lanePath.path.points[0];
  const lanePlan = lanePath.lanePlans.find((candidate) => candidate.edgeId === String(exitRoom.outEdge));

  if (!start || !lanePlan) {
    return { hold: 'no path', lead: false, startZone };
  }

  const reference = startZone + leadRearPastZoneMeters + npcRearMeters;
  const pose = poseAlong(world.edgeById(exitRoom.outEdge), reference, laneOffsetAt(lanePlan, reference));
  const obstacle: ExternalVehicle = { id: exitRoom.id, x: pose.x, y: pose.y, heading: pose.heading, speed: 0, length: 2 * halfLengthMeters, width: 2 * halfWidthMeters };
  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 0 });
  const link = new RobotaxiTrafficLink(world, traffic);
  const vehicle: IVehicleState = { x: start.x, y: start.y, heading: start.heading, speed: 0, steeringAngle: 0 };
  link.project(vehicle, trip.edgeIds);
  traffic.step(0.1, [link.externalVehicle(vehicle), obstacle]);
  const situation = link.sense(vehicle, trip.edgeIds, lanePath.lanePlans, lanePath.path);

  return { hold: situation?.boxHold?.cause ?? 'none', lead: situation?.lead !== null && situation?.lead !== undefined, startZone };
}

function checkExitRoomOnTurn(world: World): void {
  const room = exitRoomHold(world, exitRoom.roomPastZoneMeters);
  const noRoom = exitRoomHold(world, exitRoom.noRoomPastZoneMeters);
  record(
    'a slow lead just past a turn holds the robotaxi at the line only when its body cannot clear the box',
    room.lead && noRoom.lead && room.hold === 'none' && noRoom.hold === 'lead',
    `${exitRoom.inEdge}->${exitRoom.outEdge} right turn on the driver's own path, stopped car on the exit lane with its rear ${exitRoom.roomPastZoneMeters} m past the ${room.startZone.toFixed(1)} m box exit (robotaxi fits behind it): box hold ${room.hold}${room.lead ? '' : ', not seen as a lead'}; rear ${exitRoom.noRoomPastZoneMeters} m past (robotaxi would stop inside the box): box hold ${noRoom.hold}${noRoom.lead ? '' : ', not seen as a lead'}`,
  );
}

function senseSweptLead(world: World, path: IDrivablePath, route: string[], lanePlans: IEdgeLanePlan[], startIndex: number, obstacleBox: IBox): number {
  const start = path.points[startIndex];

  if (!start) {
    return Number.NaN;
  }

  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 0 });
  const link = new RobotaxiTrafficLink(world, traffic);
  const vehicle: IVehicleState = { x: start.x, y: start.y, heading: start.heading, speed: 0, steeringAngle: 0 };

  for (let index = 0; index <= startIndex; index += 5) {
    const along = path.points[index];

    if (along) {
      link.sense({ x: along.x, y: along.y, heading: along.heading, speed: 0, steeringAngle: 0 }, route, lanePlans, path);
    }
  }

  const obstacle: ExternalVehicle = {
    id: sweptBack.id,
    x: obstacleBox.x - Math.cos(obstacleBox.heading) * npcCentreAheadMeters,
    y: obstacleBox.y - Math.sin(obstacleBox.heading) * npcCentreAheadMeters,
    heading: obstacleBox.heading,
    speed: 0,
    length: 2 * obstacleBox.halfLength,
    width: 2 * obstacleBox.halfWidth,
  };
  traffic.step(0.1, [link.externalVehicle(vehicle), obstacle]);
  const lead = link.sense(vehicle, route, lanePlans, path)?.lead ?? null;

  return lead ? lead.distanceMeters - defaultTrafficGovernorParameters.leadBodyLengthMeters - sweptObstacle.marginMeters : Number.POSITIVE_INFINITY;
}

function behindCentre(point: { x: number; y: number; heading: number }, box: IBox): number {
  const centreX = point.x + Math.cos(point.heading) * robotaxiCentreAheadMeters;
  const centreY = point.y + Math.sin(point.heading) * robotaxiCentreAheadMeters;

  return (box.x - centreX) * Math.cos(point.heading) + (box.y - centreY) * Math.sin(point.heading);
}

function checkSweptBackObstacles(world: World): void {
  const graph = buildRoadGraph(world);
  const outcomes: string[] = [];
  const failures: string[] = [];
  const judge = (label: string, path: IDrivablePath, route: string[], lanePlans: IEdgeLanePlan[], startIndex: number, box: IBox, shouldLead: boolean): void => {
    const start = path.points[startIndex];

    if (!start) {
      failures.push(`${label}: no start point`);

      return;
    }

    const truth = sweptTruth(path, startIndex, box);
    const triggeredAt = senseSweptLead(world, path, route, lanePlans, startIndex, box);
    const offset = behindCentre(start, box);
    const reported = Number.isFinite(triggeredAt) ? `reported at ${triggeredAt.toFixed(2)} m` : 'not reported';
    const reachedAt = Number.isFinite(truth.firstOverlapMeters) ? truth.firstOverlapMeters : truth.firstWithinMarginMeters;
    const swept = Number.isFinite(truth.firstOverlapMeters)
      ? `swept body overlaps after ${truth.firstOverlapMeters.toFixed(2)} m`
      : `swept body comes within ${truth.minimumGapMeters.toFixed(2)} m after ${truth.firstWithinMarginMeters.toFixed(2)} m`;
    outcomes.push(`${label}: centre ${(-offset).toFixed(2)} m behind the robotaxi's centre, ${shouldLead ? swept : `swept body ${truth.minimumGapMeters.toFixed(2)} m clear`}, ${reported}`);

    if (shouldLead && (offset >= 0 || !Number.isFinite(reachedAt) || !(triggeredAt <= reachedAt + sweptObstacle.reportSlackMeters))) {
      failures.push(label);
    }

    if (!shouldLead && Number.isFinite(triggeredAt)) {
      failures.push(label);
    }
  };

  const demoTrip = planTrip(graph, roadLocationAtNode(world, world.landmark('airport').nodeId, 8), roadLocationAtNode(world, world.landmark('venue').nodeId, 8));

  if (demoTrip.kind === 'found') {
    const demo = buildTripLanePath(graph, demoTrip);
    const changing = demo.lanePlans.find((lanePlan) => laneChangeWindows(lanePlan).some((window) => Math.abs(laneOffsetAt(lanePlan, window.toDistanceMeters) - laneOffsetAt(lanePlan, window.fromDistanceMeters)) >= sweptBack.laneChangeMinMeters));
    const window = changing ? laneChangeWindows(changing).find((candidate) => Math.abs(laneOffsetAt(changing, candidate.toDistanceMeters) - laneOffsetAt(changing, candidate.fromDistanceMeters)) >= sweptBack.laneChangeMinMeters) : undefined;
    const edge = changing ? world.edgeById(Number(changing.edgeId)) : undefined;
    let chosen: { index: number; box: IBox } | null = null;

    for (let index = 0; changing && window && edge && !chosen && index < demo.path.points.length; index += 1) {
      const point = demo.path.points[index];

      if (!point) {
        continue;
      }

      const centreX = point.x + Math.cos(point.heading) * robotaxiCentreAheadMeters;
      const centreY = point.y + Math.sin(point.heading) * robotaxiCentreAheadMeters;
      const along = projectDistance(edge.points, centreX, centreY);

      if (along < window.fromDistanceMeters || along > window.toDistanceMeters || projectLateral(edge.points, centreX, centreY) > edge.width) {
        continue;
      }

      for (let back = 0; !chosen && back <= sweptBack.alongsideSearchMeters; back += sweptBack.alongsideStepMeters) {
        const pose = poseAlong(edge, along - back, laneOffsetAt(changing, window.toDistanceMeters));
        const box: IBox = { x: pose.x, y: pose.y, heading: pose.heading, halfLength: halfLengthMeters, halfWidth: halfWidthMeters };
        const startGap = boxSeparation(bodyBox(point.x, point.y, point.heading, robotaxiCentreAheadMeters), box);

        if (
          behindCentre(point, box) <= -sweptBack.alongsideBehindMeters &&
          startGap >= sweptObstacle.marginMeters + sweptObstacle.clearSlackMeters &&
          sweptTruth(demo.path, index, box).minimumGapMeters < sweptObstacle.marginMeters - sweptBack.withinMarginMeters
        ) {
          chosen = { index, box };
        }
      }
    }

    if (chosen && changing) {
      judge(`car just behind in the target lane of the lane change on edge ${changing.edgeId}`, demo.path, demoTrip.edgeIds, demo.lanePlans, chosen.index, chosen.box, true);
    } else {
      failures.push('no lane change with a car alongside to test');
    }
  }

  const inEdge = world.edgeById(sweptBack.uTurnInEdge);
  const outEdge = world.edgeById(sweptBack.uTurnOutEdge);
  const uTurnTrip = planTrip(
    graph,
    { edgeId: String(inEdge.id), distanceAlongEdgeMeters: inEdge.length - sweptBack.uTurnApproachMeters },
    { edgeId: String(outEdge.id), distanceAlongEdgeMeters: outEdge.length - 1 },
  );

  if (uTurnTrip.kind === 'found' && uTurnTrip.edgeIds.length === 2) {
    const uTurn = buildTripLanePath(graph, uTurnTrip);
    const start = uTurn.path.points[0];
    const outPlan = uTurn.lanePlans.find((lanePlan) => lanePlan.edgeId === String(outEdge.id));

    if (start && outPlan) {
      let beside: IBox | null = null;

      for (let distance = 0; !beside && distance < sweptBack.uTurnSearchMeters; distance += sweptObstacle.resampleMeters) {
        const pose = poseAlong(outEdge, distance, laneOffsetAt(outPlan, distance));
        const box: IBox = { x: pose.x, y: pose.y, heading: pose.heading, halfLength: halfLengthMeters, halfWidth: halfWidthMeters };

        if (behindCentre(start, box) <= -sweptBack.alongsideBehindMeters) {
          beside = box;
        }
      }

      if (beside) {
        judge(`car on the far side of the ${inEdge.id}->${outEdge.id} U-turn, level with the robotaxi`, uTurn.path, uTurnTrip.edgeIds, uTurn.lanePlans, 0, beside, true);
      }

      const back = start.heading + Math.PI;
      const tailX = start.x + Math.cos(back) * (robotaxiRearMeters + sweptBack.tailgateGapMeters + npcFrontMeters - npcCentreAheadMeters);
      const tailY = start.y + Math.sin(back) * (robotaxiRearMeters + sweptBack.tailgateGapMeters + npcFrontMeters - npcCentreAheadMeters);
      judge(`car ${sweptBack.tailgateGapMeters} m behind the rear bumper before the U-turn`, uTurn.path, uTurnTrip.edgeIds, uTurn.lanePlans, 0, { x: tailX, y: tailY, heading: start.heading, halfLength: halfLengthMeters, halfWidth: halfWidthMeters }, false);
    }
  } else {
    failures.push(`${sweptBack.uTurnInEdge}->${sweptBack.uTurnOutEdge} is not planned as a U-turn`);
  }

  record(
    'look-ahead: a car beside or behind the robotaxi is a lead when the planned path sweeps over it',
    failures.length === 0 && outcomes.length === 3,
    `${outcomes.join('; ')}${failures.length === 0 ? '' : `; FAILURES: ${failures.join('; ')}`}`,
  );
}

function checkLaneMismatchObstacle(world: World): void {
  const inEdge = world.edgeById(laneMismatchObstacle.inEdge);
  const ride = (obstacle: ExternalVehicle | null, limitSeconds: number): { pose: IBox | null; overlaps: number; completed: boolean; seconds: number } => {
    const simulation = createSimulation(world, null, 0);
    const traffic = simulation.getTraffic();

    if (traffic && obstacle) {
      const originalStep = traffic.step.bind(traffic);
      traffic.step = (dtSimSeconds: number, external: readonly ExternalVehicle[]): void => originalStep(dtSimSeconds, [...external, obstacle]);
    }

    const decision = simulation.requestRide(
      { edgeId: String(laneMismatchObstacle.inEdge), distanceAlongEdgeMeters: inEdge.length - laneMismatchObstacle.approachMeters },
      { edgeId: String(laneMismatchObstacle.outEdge), distanceAlongEdgeMeters: 30 },
    );
    const obstacleBox = obstacle ? bodyBox(obstacle.x, obstacle.y, obstacle.heading, npcCentreAheadMeters) : null;
    const stepLimit = Math.round(limitSeconds / physicsStepSeconds);
    let pose: IBox | null = null;
    let overlaps = 0;
    let steps = 0;

    while (decision.accepted && simulation.getSnapshot().state !== 'TRIP_COMPLETED' && steps < stepLimit) {
      simulation.advance(advancePerStepSeconds);
      steps += 1;
      const car = simulation.getSnapshot().car;
      const taxiBox = bodyBox(car.x, car.y, car.heading, robotaxiCentreAheadMeters);
      const projection = simulation.getTrafficLink()?.getLastProjection();

      if (!pose && projection?.edgeId === laneMismatchObstacle.outEdge && projection.distanceAlongEdge >= laneMismatchObstacle.intoExitMeters) {
        pose = taxiBox;
      }

      if (obstacleBox && boxesOverlap(taxiBox, obstacleBox)) {
        overlaps += 1;
      }
    }

    return { pose, overlaps, completed: simulation.getSnapshot().state === 'TRIP_COMPLETED', seconds: steps * physicsStepSeconds };
  };
  const reference = ride(null, rideTimeLimitSeconds);
  const pose = reference.pose;

  if (!pose || !reference.completed) {
    record('stalled car on the robotaxi\'s own path out of a lane drop is never overlapped', false, `reference ride ${laneMismatchObstacle.inEdge}->${laneMismatchObstacle.outEdge} did not complete`);

    return;
  }

  const heading = pose.heading + Math.PI / 2;
  const obstacle: ExternalVehicle = {
    id: crossingObstacleId,
    x: pose.x - Math.cos(heading) * npcCentreAheadMeters,
    y: pose.y - Math.sin(heading) * npcCentreAheadMeters,
    heading,
    speed: 0,
    length: 4.5,
    width: 1.8,
  };
  const blocked = ride(obstacle, reference.seconds + laneMismatchObstacle.extraSeconds);
  record(
    'stalled car on the robotaxi\'s own path out of a lane drop is never overlapped',
    blocked.overlaps === 0,
    `node ${inEdge.to} (${laneMismatchObstacle.inEdge}->${laneMismatchObstacle.outEdge}, four lanes into two): car at 90 deg centred on the robotaxi's own body ${laneMismatchObstacle.intoExitMeters} m into edge ${laneMismatchObstacle.outEdge}: ${blocked.completed ? 'passed' : 'waited'}, ${blocked.overlaps} overlapping samples`,
  );
}

function checkSweptObstacles(world: World): void {
  const outcomes: string[] = [];
  const failures: string[] = [];
  let inWay = 0;
  let clear = 0;
  let between = 0;

  for (const target of sweptTargets(world)) {
    const point = target.path.points[target.index];

    if (!point) {
      continue;
    }

    let startIndex = target.index;

    while (startIndex > 0 && point.distanceAlongPath - (target.path.points[startIndex]?.distanceAlongPath ?? 0) < sweptObstacle.approachMeters) {
      startIndex -= 1;
    }

    const start = target.path.points[startIndex];

    if (!start) {
      continue;
    }

    const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 0 });
    const link = new RobotaxiTrafficLink(world, traffic);
    const vehicle: IVehicleState = { x: start.x, y: start.y, heading: start.heading, speed: 0, steeringAngle: 0 };

    for (let index = 0; index < startIndex; index += 5) {
      const along = target.path.points[index];

      if (along) {
        link.project({ x: along.x, y: along.y, heading: along.heading, speed: 0, steeringAngle: 0 }, target.route);
      }
    }

    const centreX = point.x + Math.cos(point.heading) * robotaxiCentreAheadMeters;
    const centreY = point.y + Math.sin(point.heading) * robotaxiCentreAheadMeters;
    let targetInWay = 0;
    let targetClear = 0;

    for (const angleDegrees of sweptObstacle.anglesDegrees) {
      for (const offset of sweptObstacle.offsetsMeters) {
        const heading = point.heading + (angleDegrees * Math.PI) / 180;
        const obstacleBox: IBox = {
          x: centreX + Math.cos(point.heading - Math.PI / 2) * offset,
          y: centreY + Math.sin(point.heading - Math.PI / 2) * offset,
          heading,
          halfLength: halfLengthMeters,
          halfWidth: halfWidthMeters,
        };
        const obstacle: ExternalVehicle = {
          id: sweptObstacle.id,
          x: obstacleBox.x - Math.cos(heading) * npcCentreAheadMeters,
          y: obstacleBox.y - Math.sin(heading) * npcCentreAheadMeters,
          heading,
          speed: 0,
          length: 2 * halfLengthMeters,
          width: 2 * halfWidthMeters,
        };
        traffic.step(0.1, [link.externalVehicle(vehicle), obstacle]);
        const lead = link.sense(vehicle, target.route, target.lanePlans, target.path)?.lead ?? null;
        const truth = sweptTruth(target.path, startIndex, obstacleBox);
        const describe = `${target.label}, ${offset} m at ${angleDegrees} deg`;

        if (truth.minimumGapMeters < 0) {
          inWay += 1;
          targetInWay += 1;
          const triggeredAt = lead ? lead.distanceMeters - defaultTrafficGovernorParameters.leadBodyLengthMeters - sweptObstacle.marginMeters : Number.POSITIVE_INFINITY;

          if (triggeredAt > truth.firstOverlapMeters + sweptObstacle.reportSlackMeters) {
            failures.push(`${describe}: overlaps after ${truth.firstOverlapMeters.toFixed(2)} m, ${lead ? `reported at ${triggeredAt.toFixed(2)} m` : 'not reported'}`);
          }
        } else if (truth.minimumGapMeters > sweptObstacle.marginMeters + sweptObstacle.clearSlackMeters) {
          clear += 1;
          targetClear += 1;

          if (lead) {
            failures.push(`${describe}: ${truth.minimumGapMeters.toFixed(2)} m clear of the swept body, reported as a lead ${lead.distanceMeters.toFixed(1)} m ahead`);
          }
        } else {
          between += 1;
        }
      }
    }

    outcomes.push(`${target.label} (${targetInWay} in the way, ${targetClear} clear)`);
  }

  record(
    'look-ahead: a car on the robotaxi\'s driven path is a lead, a car clear of it is not',
    failures.length === 0 && outcomes.length >= 5 && inWay > 0 && clear > 0,
    `stationary car ${sweptObstacle.approachMeters} m ahead on the planned path, offsets ${sweptObstacle.offsetsMeters.join('/')} m at ${sweptObstacle.anglesDegrees.join('/')} deg, robotaxi body swept along that path at ${sweptObstacle.resampleMeters} m: ${outcomes.join('; ')}; ${inWay} overlapping cases reported no later than the first overlap, ${clear} cases more than ${sweptObstacle.marginMeters + sweptObstacle.clearSlackMeters} m clear never reported, ${between} within the margin unchecked${failures.length === 0 ? '' : `; FAILURES: ${failures.slice(0, 8).join('; ')}`}`,
  );
}

function simulateYieldHold(blockersWaiting: (seconds: number, releasedAtSeconds: number | null) => boolean): {
  releasedAtSeconds: number | null;
  enteredAtSeconds: number | null;
  releases: number;
  releaseTimes: number[];
  enteredWhileMoving: boolean;
} {
  let now = 0;
  const releaseTimes: number[] = [];
  let position = 0;
  let speed = 0;
  let releasedAtSeconds: number | null = null;
  let enteredAtSeconds: number | null = null;
  let enteredWhileMoving = false;
  let waiting = blockersWaiting(0, null);
  const inner: ControlPolicy = (_vehicle, _path, _profile, tracking) => ({
    command: { steeringAngle: 0, acceleration: 1.5 },
    tracking,
    crossTrackErrorMeters: 0,
    distanceAlongPathMeters: 0,
    remainingDistanceMeters: 0,
    targetSpeedMps: 10,
  });
  const governor = createTrafficGovernor(
    inner,
    () => {
      const ahead = yieldRelease.lineMeters - position;

      return { stopDistanceMeters: ahead >= -0.25 ? Math.max(0, ahead) : null, stopReason: ahead >= -0.25 ? 'yield' : null, stopBlockersWaiting: waiting, lead: null, boxHold: null };
    },
    {},
    () => now,
  );

  while (now < yieldRelease.limitSeconds && enteredAtSeconds === null) {
    waiting = blockersWaiting(now, releasedAtSeconds);
    const output = governor.policy({ x: position, y: 0, heading: 0, speed, steeringAngle: 0 }, { points: [], totalLengthMeters: 0 }, { distancesMeters: [], targetSpeedsMps: [] }, { nearestIndex: 0 }, defaultVehicleParameters);

    if (governor.getState().deadlockReleases > releaseTimes.length) {
      releaseTimes.push(now);
      releasedAtSeconds ??= now;
    }

    speed = Math.max(0, speed + output.command.acceleration * yieldRelease.stepSeconds);
    position += speed * yieldRelease.stepSeconds;
    now += yieldRelease.stepSeconds;

    if (position + defaultTrafficGovernorParameters.frontReachMeters > yieldRelease.lineMeters) {
      enteredAtSeconds = now;
      enteredWhileMoving = !waiting;
    }
  }

  return { releasedAtSeconds, enteredAtSeconds, releases: governor.getState().deadlockReleases, releaseTimes, enteredWhileMoving };
}

function checkYieldRelease(world: World): void {
  const moving = simulateYieldHold(() => false);
  const stopped = simulateYieldHold(() => true);
  const interrupted = simulateYieldHold((seconds, releasedAt) => releasedAt === null || seconds < releasedAt + yieldRelease.interruptAfterReleaseSeconds || seconds > releasedAt + yieldRelease.interruptAfterReleaseSeconds + yieldRelease.interruptSeconds);
  const rolling = simulateYieldHold((seconds) => seconds % yieldRelease.rollingPeriodSeconds < yieldRelease.rollingPauseSeconds);
  const describe = (run: ReturnType<typeof simulateYieldHold>): string =>
    `${run.releases} releases${run.releaseTimes.length > 0 ? ` at ${run.releaseTimes.map((time) => `${time.toFixed(1)} s`).join(', ')}` : ''}, ${run.enteredAtSeconds === null ? 'never entered' : `entered at ${run.enteredAtSeconds.toFixed(1)} s`}`;
  const settle = defaultTrafficGovernorParameters.blockersStoppedSeconds;
  const firstRelease = interrupted.releaseTimes[0];
  const secondRelease = interrupted.releaseTimes[1];
  const stoppedAgainAt = firstRelease === undefined ? null : firstRelease + yieldRelease.interruptAfterReleaseSeconds + yieldRelease.interruptSeconds;
  record(
    `yield hold: no ${defaultTrafficGovernorParameters.deadlockReleaseSeconds} s release while a priority car is moving`,
    moving.releases === 0 && moving.enteredAtSeconds === null,
    `look-ahead reports a moving blocker for ${yieldRelease.limitSeconds} s: ${describe(moving)}`,
  );
  record(
    `yield hold: released after ${defaultTrafficGovernorParameters.deadlockReleaseSeconds} s when every blocker is stopped, re-held if one starts moving`,
    stopped.releases === 1 &&
      stopped.enteredAtSeconds !== null &&
      interrupted.enteredAtSeconds !== null &&
      !interrupted.enteredWhileMoving &&
      interrupted.releases === 2 &&
      secondRelease !== undefined &&
      stoppedAgainAt !== null &&
      secondRelease >= stoppedAgainAt + settle - yieldRelease.stepSeconds,
    `only stopped mutual waiters: ${describe(stopped)}; a priority car starts moving ${yieldRelease.interruptAfterReleaseSeconds} s after the release for ${yieldRelease.interruptSeconds} s: ${describe(interrupted)}, second release ${secondRelease === undefined || stoppedAgainAt === null ? 'none' : `${(secondRelease - stoppedAgainAt).toFixed(1)} s after it stopped again (needs ${settle} s)`}, entered while it moved ${interrupted.enteredWhileMoving ? 'yes' : 'no'}`,
  );
  record(
    `yield hold: no release on a momentary stop of a priority car in a rolling queue`,
    rolling.releases === 0 && rolling.enteredAtSeconds === null,
    `blockers stopped ${yieldRelease.rollingPauseSeconds} s of every ${yieldRelease.rollingPeriodSeconds} s for ${yieldRelease.limitSeconds} s: ${describe(rolling)}`,
  );

  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 0 });
  const approach = world.edgeById(offEdgeStop.edgeId);
  const node = world.nodeById(approach.to);
  const cross = world.incomingEdges(approach.to).find((edge) => edge.id !== approach.id && edge.id !== approach.oppositeEdgeId);
  const query = { edgeIds: [offEdgeStop.edgeId], edgeId: offEdgeStop.edgeId, distanceAlongEdge: offEdgeStop.distance, laneOffsetMeters: offEdgeStop.laneOffset, horizonMeters: 90 };
  const robotaxi: ExternalVehicle = {
    id: 'robotaxi',
    x: offEdgeStop.x,
    y: offEdgeStop.y,
    heading: offEdgeStop.heading,
    speed: 0,
    length: 4.5,
    width: 1.8,
    routePlacement: { edgeId: offEdgeStop.edgeId, distanceAlongEdge: offEdgeStop.distance, laneOffsetMeters: offEdgeStop.laneOffset },
  };
  const crossEnd = cross?.points[cross.points.length - 1];
  const crossBefore = cross?.points[cross.points.length - 2];
  const crossHeading = crossEnd && crossBefore ? Math.atan2(crossEnd[1] - crossBefore[1], crossEnd[0] - crossBefore[0]) : 0;
  const outcomes: string[] = [];
  let classified = cross !== undefined;

  for (const speed of [0, yieldBlockerCheck.movingSpeedMps]) {
    traffic.reset();

    for (let elapsed = 0; elapsed < yieldBlockerCheck.creditSeconds; elapsed += 0.1) {
      traffic.lookAhead(query);
      traffic.step(0.1, [robotaxi]);
    }

    const other: ExternalVehicle = { id: yieldBlockerCheck.otherId, x: node.x, y: node.y, heading: crossHeading, speed, length: 4.5, width: 1.8 };
    traffic.step(0.1, [robotaxi, other]);
    const result = traffic.lookAhead(query);
    classified = classified && result.stopReason === 'yield' && result.stopBlockersWaiting === (speed === 0);
    outcomes.push(`car in the box at ${speed} m/s: ${result.stopReason ?? 'clear'}, blockers ${result.stopBlockersWaiting ? 'all stopped' : 'moving'}`);
  }

  record(
    'yield look-ahead tells a stopped blocker from a moving one',
    classified,
    `robotaxi credited at the Market Street stop line (node ${approach.to}), car from edge ${cross?.id ?? 'none'} in the box: ${outcomes.join('; ')}`,
  );
}

function sweepBoxes(movement: Movement): IBox[] {
  const boxes: IBox[] = [];
  const count = movement.sweepX.length;

  for (let index = 0; index < count; index += 1) {
    const before = Math.max(0, index - 1);
    const after = Math.min(count - 1, index + 1);
    const heading = Math.atan2((movement.sweepY[after] ?? 0) - (movement.sweepY[before] ?? 0), (movement.sweepX[after] ?? 0) - (movement.sweepX[before] ?? 0));
    boxes.push({ x: movement.sweepX[index] ?? 0, y: movement.sweepY[index] ?? 0, heading, halfLength: halfLengthMeters, halfWidth: halfWidthMeters });
  }

  return boxes;
}

function waitingBodies(world: World, network: RoadNetwork, edgeId: number, line: number): IBox[] {
  const edge = network.edges[network.edgeIndexById.get(edgeId) ?? -1];
  const worldEdge = world.edgeById(edgeId);
  const bodies: IBox[] = [];

  for (const offset of edge?.laneOffsets ?? []) {
    for (const [rear, centreAhead] of [
      [Math.max(0.2, line - npcFrontMeters), npcCentreAheadMeters],
      [Math.max(0.2, line - defaultTrafficGovernorParameters.stopMarginMeters - robotaxiFrontMeters), robotaxiCentreAheadMeters],
    ] as const) {
      const pose = poseAlong(worldEdge, rear, offset);
      bodies.push(bodyBox(pose.x, pose.y, pose.heading, centreAhead));
    }
  }

  return bodies;
}

function closestSweptGap(bodies: readonly IBox[], movements: readonly Movement[]): { gap: number; movement: Movement | null } {
  let gap = Number.POSITIVE_INFINITY;
  let closest: Movement | null = null;

  for (const movement of movements) {
    if (bodies.every((body) => body.x < movement.minX - 6 || body.x > movement.maxX + 6 || body.y < movement.minY - 6 || body.y > movement.maxY + 6)) {
      continue;
    }

    for (const box of sweepBoxes(movement)) {
      for (const body of bodies) {
        const separation = boxSeparation(body, box);

        if (separation < gap) {
          gap = separation;
          closest = movement;
        }
      }
    }
  }

  return { gap, movement: closest };
}

function phaseTimeline(world: World): Map<number, SignalHeadState['phase'][]> {
  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 0 });
  const timeline = new Map<number, SignalHeadState['phase'][]>();

  for (let second = 0; second < stopLineClearance.cycleSampleSeconds; second += 1) {
    for (const head of traffic.signals()) {
      if (head.kind === 'signal') {
        timeline.set(head.approachEdgeId, [...(timeline.get(head.approachEdgeId) ?? []), head.phase]);
      }
    }

    traffic.step(1, []);
  }

  return timeline;
}

function stopLineExceptions(world: World): { checked: number; violations: Map<number, string>; worse: string[]; flagged: number[]; narrow: number[] } {
  const network = buildRoadNetwork(world);
  const geometry = buildJunctionGeometry(network);
  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 0 });
  const lines = stopLinesFrom(world, traffic.signals());
  const timeline = phaseTimeline(world);
  const violations = new Map<number, string>();
  const worse: string[] = [];
  const flagged: number[] = [];
  const narrow: number[] = [];
  let checked = 0;

  for (const [edgeId, stop] of lines) {
    const edge = network.edges[network.edgeIndexById.get(edgeId) ?? -1];
    const ours = timeline.get(edgeId);

    if (!edge || stop.kind !== 'signal' || !ours) {
      continue;
    }

    checked += 1;

    if (geometry.waitOverlap[edge.index] === true) {
      flagged.push(edgeId);
    }

    const canRun = geometry.movements.filter((movement) => {
      const theirs = timeline.get(network.edges[movement.fromEdge]?.id ?? -1);

      return (
        movement.nodeIndex === edge.toIndex &&
        movement.fromEdge !== edge.index &&
        movement.allowed &&
        !movement.reversing &&
        movement.span > 0 &&
        (!theirs || theirs.some((phase, second) => phase === 'green' && ours[second] === 'red'))
      );
    });
    const held = closestSweptGap(waitingBodies(world, network, edgeId, stop.line), canRun);

    if (held.gap < stopLineClearance.marginMeters) {
      const crossing = held.movement ? network.edges[held.movement.fromEdge]?.id : undefined;

      if (edge.width < narrowRoadMetres && held.movement?.toEdge === edge.oppositeIndex) {
        narrow.push(edgeId);
      }

      violations.set(edgeId, `${edgeId} (${held.gap.toFixed(2)} m to ${crossing ?? '?'}, line ${stop.line.toFixed(1)} m of ${edge.length.toFixed(1)} m)`);
    }

    const upstreamMovements = geometry.movements.filter(
      (movement) => movement.nodeIndex === edge.fromIndex && movement.toEdge !== edge.index && movement.fromEdge !== edge.oppositeIndex && !movement.reversing && movement.span > 0,
    );
    const unsetLine = edge.length - (geometry.endZone[edge.index] ?? 0);
    const unsetUpstream = closestSweptGap(waitingBodies(world, network, edgeId, unsetLine).filter((_, index) => index % 2 === 0), upstreamMovements).gap;
    const heldUpstream = closestSweptGap(waitingBodies(world, network, edgeId, stop.line).filter((_, index) => index % 2 === 0), upstreamMovements).gap;

    if (heldUpstream < Math.min(stopLineClearance.marginMeters, unsetUpstream) - stopLineClearance.toleranceMeters) {
      worse.push(`${edgeId} (upstream ${unsetUpstream.toFixed(2)} -> ${heldUpstream.toFixed(2)} m)`);
    }
  }

  return { checked, violations, worse, flagged, narrow };
}

function checkStopLineClearance(world: World): readonly number[] {
  const { checked, violations, worse, flagged, narrow } = stopLineExceptions(world);
  const unflagged = [...violations.keys()].filter((edgeId) => !flagged.includes(edgeId));
  const unlisted = [...violations.keys()].filter((edgeId) => !stopLineClearance.exceptionEdgeIds.includes(edgeId));
  const stale = stopLineClearance.exceptionEdgeIds.filter((edgeId) => !violations.has(edgeId));
  const flaggedClear = flagged.filter((edgeId) => !violations.has(edgeId));
  record(
    'a car waiting at a signal line is clear of every movement that can run while it waits',
    checked > 0 && unflagged.length === 0 && unlisted.length === 0 && stale.length === 0 && worse.length === 0,
    `${checked} signalised approaches, NPC (front at the line) and robotaxi (front ${defaultTrafficGovernorParameters.stopMarginMeters} m short) bodies in every lane against the swept bodies of the other approaches' movements that are green while this one is red, turns into the approach's own road included, margin ${stopLineClearance.marginMeters} m; ${violations.size} exceptions, each flagged by the traffic system as a link its cars only enter on a long enough green (${narrow.join(', ') || 'none'} on a narrow road whose turn-in is held by the narrow-road rule): ${[...violations.values()].join(', ') || 'none'}; not flagged by the traffic system ${unflagged.join(', ') || 'none'}; missing from the documented list ${unlisted.join(', ') || 'none'}; stale documented exceptions ${stale.join(', ') || 'none'}; flagged but clear while red ${flaggedClear.join(', ') || 'none'}; setbacks that cut upstream clearance ${worse.join(', ') || 'none'}`,
  );

  return [...violations.keys()].filter((edgeId) => !narrow.includes(edgeId));
}

function checkExceptionWaits(world: World, exceptions: readonly number[]): void {
  const traffic = createTrafficSystem(world, { seed: trafficSeed, vehicleCount: stopLineClearance.trafficVehicleCount });
  const lines = stopLinesFrom(world, traffic.signals());
  const phaseOf = (edgeId: number): SignalHeadState['phase'] | undefined => traffic.signals().find((head) => head.approachEdgeId === edgeId)?.phase;
  const waits = new Map<number, number>();

  for (let elapsed = 0; elapsed < stopLineClearance.trafficSeconds; elapsed += 0.1) {
    traffic.step(0.1, []);

    for (const npc of traffic.vehicles()) {
      const line = lines.get(npc.edgeId);

      if (!exceptions.includes(npc.edgeId) || !line || npc.speed >= realStopSpeedMps || npc.distanceAlongEdge < line.line - npcFrontMeters - 1.5 || phaseOf(npc.edgeId) === 'green') {
        continue;
      }

      waits.set(npc.edgeId, (waits.get(npc.edgeId) ?? 0) + 0.1);
    }
  }

  const total = [...waits.values()].reduce((sum, seconds) => sum + seconds, 0);
  record(
    'NPCs wait before a short link, not at its line inside the cross movement',
    exceptions.length > 0 && total < 0.5,
    `${stopLineClearance.trafficVehicleCount} NPCs for ${stopLineClearance.trafficSeconds} s: ${total.toFixed(1)} NPC-seconds stopped at an exception line while it was not green${waits.size > 0 ? ` (${[...waits].map(([edgeId, seconds]) => `${edgeId}: ${seconds.toFixed(0)} s`).join(', ')})` : ''}`,
  );
}

function checkNarrowQueueWait(world: World): void {
  const simulation = createSimulation(world, null, 1);
  const traffic = simulation.getTraffic();
  const approach = world.edgeById(narrowRoad.approachEdge);
  const line = traffic ? stopLinesFrom(world, traffic.signals()).get(narrowRoad.oncomingEdge) : undefined;
  const decision = simulation.requestRide(
    { edgeId: String(narrowRoad.approachEdge), distanceAlongEdgeMeters: approach.length - narrowQueue.approachMeters },
    { edgeId: String(narrowRoad.narrowEdge), distanceAlongEdgeMeters: narrowQueue.destinationMeters },
  );
  const phaseOf = (edgeId: number): SignalHeadState['phase'] | undefined => traffic?.signals().find((head) => head.approachEdgeId === edgeId)?.phase;
  const stepLimit = Math.round(narrowQueue.limitSeconds / physicsStepSeconds);
  let steps = 0;
  let wasRed = true;
  let placed = false;
  let stoppedSince: number | null = null;
  let longest = 0;

  while (traffic && line && decision.accepted && simulation.getSnapshot().state !== 'TRIP_COMPLETED' && steps < stepLimit) {
    const red = phaseOf(narrowRoad.oncomingEdge) === 'red';

    if (!placed && red && !wasRed && simulation.getSnapshot().state === 'DRIVING_TO_DESTINATION') {
      placed = traffic.placeVehicle(0, narrowRoad.oncomingEdge, line.line - npcFrontMeters, narrowQueue.caughtExitEdge, narrowQueue.caughtLane);
    }

    wasRed = red;
    simulation.advance(advancePerStepSeconds);
    steps += 1;
    const now = steps * physicsStepSeconds;

    if (placed && simulation.getSnapshot().state === 'DRIVING_TO_DESTINATION' && simulation.getSnapshot().car.speed < realStopSpeedMps) {
      stoppedSince ??= now;
      longest = Math.max(longest, now - stoppedSince);
    } else {
      stoppedSince = null;
    }
  }

  const respawned = traffic?.metrics().redLineBlockRespawnCount ?? 0;
  record(
    'a car queued at the narrow road\'s red line is waited out, not respawned',
    placed && simulation.getSnapshot().state === 'TRIP_COMPLETED' && respawned === 0 && longest < maxLeadHoldSeconds,
    `robotaxi ${narrowRoad.approachEdge}->${narrowRoad.narrowEdge} onto ${world.edgeById(narrowRoad.narrowEdge).name || 'the narrow road'} while an NPC waits at edge ${narrowRoad.oncomingEdge}'s red line on the shared lane (placed ${placed ? 'yes' : 'no'}): longest stop ${longest.toFixed(1)} s (limit ${maxLeadHoldSeconds} s), ${respawned} respawned, state ${simulation.getSnapshot().state}`,
  );
}

function redLineRespawns(world: World, beforeLineMeters: number): { respawned: number; leadSeen: boolean; placed: boolean } {
  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 1 });
  const link = new RobotaxiTrafficLink(world, traffic);
  const lines = stopLinesFrom(world, traffic.signals());
  const approachLine = lines.get(redLineBlock.approachEdge)?.line;
  const caughtLine = lines.get(redLineBlock.caughtEdge)?.line;
  const graph = buildRoadGraph(world);

  if (approachLine === undefined || caughtLine === undefined) {
    return { respawned: 0, leadSeen: false, placed: false };
  }

  const trip = planTrip(
    graph,
    { edgeId: String(redLineBlock.approachEdge), distanceAlongEdgeMeters: approachLine - robotaxiFrontMeters - beforeLineMeters },
    { edgeId: String(redLineBlock.exitEdge), distanceAlongEdgeMeters: redLineReach.exitMeters },
  );

  if (trip.kind !== 'found') {
    return { respawned: 0, leadSeen: false, placed: false };
  }

  const lanePath = buildTripLanePath(graph, trip);
  const start = lanePath.path.points[0];

  if (!start) {
    return { respawned: 0, leadSeen: false, placed: false };
  }

  const vehicle: IVehicleState = { x: start.x, y: start.y, heading: start.heading, speed: 0, steeringAngle: 0 };
  const phaseOf = (edgeId: number): SignalHeadState['phase'] | undefined => traffic.signals().find((head) => head.approachEdgeId === edgeId)?.phase;
  let wasRed = true;
  let placed = false;
  let leadSeen = false;
  let watched = 0;

  for (let elapsed = 0; elapsed < redLineReach.waitLimitSeconds && watched < redLineReach.watchSeconds; elapsed += redLineReach.stepSeconds) {
    const red = phaseOf(redLineBlock.caughtEdge) === 'red';

    if (!placed && red && !wasRed) {
      placed = traffic.placeVehicle(0, redLineBlock.caughtEdge, caughtLine - npcFrontMeters, redLineBlock.caughtExitEdge, redLineBlock.caughtLane);
    }

    wasRed = red;
    traffic.step(redLineReach.stepSeconds, [link.externalVehicle(vehicle)]);
    const lead = link.sense(vehicle, trip.edgeIds, lanePath.lanePlans, lanePath.path)?.lead ?? null;

    if (placed) {
      leadSeen = leadSeen || lead !== null;
      watched += redLineReach.stepSeconds;
    }
  }

  return { respawned: traffic.metrics().redLineBlockRespawnCount, leadSeen, placed };
}

function checkRedLineReach(world: World): void {
  const near = redLineRespawns(world, redLineReach.nearBeforeLineMeters);
  const far = redLineRespawns(world, redLineReach.farBeforeLineMeters);
  record(
    'the red-line respawn fires only for a car at the junction the stopped robotaxi is waiting at',
    near.placed && far.placed && near.leadSeen && far.leadSeen && near.respawned > 0 && far.respawned === 0,
    `robotaxi held still on edge ${redLineBlock.approachEdge} (route to ${redLineBlock.exitEdge}) while an NPC waits at edge ${redLineBlock.caughtEdge}'s red line across its path for ${redLineReach.watchSeconds} s: front ${redLineReach.nearBeforeLineMeters} m short of its own line: ${near.respawned} respawned${near.leadSeen ? '' : ', NPC never its lead'}; front ${redLineReach.farBeforeLineMeters} m short: ${far.respawned} respawned${far.leadSeen ? '' : ', NPC never its lead'}`,
  );
}

function checkRedLineBackstop(world: World): void {
  const simulation = createSimulation(world, null, 1);
  const traffic = simulation.getTraffic();
  const approach = world.edgeById(redLineBlock.approachEdge);
  const lines = traffic ? stopLinesFrom(world, traffic.signals()) : new Map<number, IStopLine>();
  const line = lines.get(redLineBlock.caughtEdge);
  const decision = simulation.requestRide(
    { edgeId: String(redLineBlock.approachEdge), distanceAlongEdgeMeters: approach.length - redLineBlock.approachMeters },
    { edgeId: String(redLineBlock.exitEdge), distanceAlongEdgeMeters: 10 },
  );
  const phaseOf = (edgeId: number): SignalHeadState['phase'] | undefined => traffic?.signals().find((head) => head.approachEdgeId === edgeId)?.phase;
  const stepLimit = Math.round(redLineBlock.limitSeconds / physicsStepSeconds);
  let steps = 0;
  let wasRed = false;
  let placed = 0;
  let stoppedSince: number | null = null;
  let longest = 0;

  while (traffic && line && decision.accepted && simulation.getSnapshot().state !== 'TRIP_COMPLETED' && steps < stepLimit) {
    const red = phaseOf(redLineBlock.caughtEdge) === 'red';

    if (red && !wasRed && simulation.getSnapshot().state === 'DRIVING_TO_DESTINATION' && traffic.placeVehicle(0, redLineBlock.caughtEdge, line.line - npcFrontMeters, redLineBlock.caughtExitEdge, redLineBlock.caughtLane)) {
      placed += 1;
    }

    wasRed = red;
    simulation.advance(advancePerStepSeconds);
    steps += 1;
    const snapshot = simulation.getSnapshot();

    if (snapshot.state !== 'DRIVING_TO_DESTINATION') {
      continue;
    }

    const now = steps * physicsStepSeconds;

    if (snapshot.car.speed < realStopSpeedMps) {
      stoppedSince ??= now;
      longest = Math.max(longest, now - stoppedSince);
    } else {
      stoppedSince = null;
    }
  }

  record(
    `a car caught at a short link's red line every cycle never starves the robotaxi for ${redLineBlock.maxStopSeconds} s`,
    placed > 0 && simulation.getSnapshot().state === 'TRIP_COMPLETED' && longest < redLineBlock.maxStopSeconds && (traffic?.metrics().redLineBlockRespawnCount ?? 0) > 0,
    `robotaxi ${redLineBlock.approachEdge}->${redLineBlock.exitEdge} across Main Street at node ${approach.to}/${world.edgeById(redLineBlock.caughtEdge).to}, an NPC put at edge ${redLineBlock.caughtEdge}'s line in lane ${redLineBlock.caughtLane} each time it turns red (${placed} placed): longest stop ${longest.toFixed(1)} s, ${traffic?.metrics().redLineBlockRespawnCount ?? 0} blockers respawned after ${redLineBlock.respawnSeconds} s, state ${simulation.getSnapshot().state}`,
  );
}

function runNarrowRoad(world: World): IRunStats {
  const label = 'narrow road Canyon Road';
  const simulation = createSimulation(world, null, narrowRoad.vehicleCount);
  const monitor = new RunMonitor(world, simulation, label);
  const traffic = simulation.getTraffic();
  const approach = world.edgeById(narrowRoad.approachEdge);
  const narrow = world.edgeById(narrowRoad.narrowEdge);
  const destination = world.outgoingEdges(narrow.to).find((edge) => edge.id !== narrowRoad.oncomingEdge && edge.length > 30);
  const decision = destination
    ? simulation.requestRide(
        { edgeId: String(approach.id), distanceAlongEdgeMeters: approach.length - narrowRoad.pickupBeforeEndMeters },
        { edgeId: String(destination.id), distanceAlongEdgeMeters: 20 },
      )
    : null;
  const stepLimit = Math.round(rideTimeLimitSeconds / physicsStepSeconds);
  let streamStartedAt: number | null = null;
  let nextPlacementAt = 0;
  let placed = 0;
  let nextVehicle = 0;
  let stoppedSince: number | null = null;
  let longestWait = 0;
  let crossed = false;
  let holdsAtStart = 0;

  while (traffic && decision?.accepted && simulation.getSnapshot().state !== 'TRIP_COMPLETED' && monitor.getStats().steps < stepLimit) {
    monitor.step();
    const snapshot = simulation.getSnapshot();

    if (snapshot.state !== 'DRIVING_TO_DESTINATION') {
      continue;
    }

    const now = snapshot.window.nowSeconds;

    if (streamStartedAt === null) {
      streamStartedAt = now;
      holdsAtStart = traffic.metrics().narrowRoadHoldCount;
      placed += traffic.placeVehicle(nextVehicle, narrowRoad.oncomingEdge, 5, world.outgoingEdges(narrow.from).find((edge) => edge.id !== narrowRoad.narrowEdge)?.id ?? -1) ? 1 : 0;
      nextVehicle += 1;
      nextPlacementAt = now + narrowRoad.everySeconds;
    }

    if (now >= nextPlacementAt && now - streamStartedAt < narrowRoad.streamSeconds) {
      if (traffic.placeVehicle(nextVehicle % narrowRoad.vehicleCount, narrowRoad.feederEdge, narrowRoad.feederDistanceMeters, narrowRoad.oncomingEdge)) {
        placed += 1;
        nextVehicle += 1;
      }

      nextPlacementAt = now + narrowRoad.everySeconds;
    }

    const projection = simulation.getTrafficLink()?.getLastProjection();
    crossed = crossed || projection?.edgeId === narrowRoad.narrowEdge;

    if (projection?.edgeId === narrowRoad.approachEdge && snapshot.car.speed < realStopSpeedMps) {
      stoppedSince ??= now;
      longestWait = Math.max(longestWait, now - stoppedSince);
    } else {
      stoppedSince = null;
    }
  }

  const holds = (traffic?.metrics().narrowRoadHoldCount ?? 0) - holdsAtStart;
  record(
    `${label}: robotaxi waiting at one end gets the road before cars that arrive later`,
    crossed && simulation.getSnapshot().state === 'TRIP_COMPLETED' && longestWait < narrowRoad.maxWaitSeconds && holds > 0,
    `${placed} cars sent onto the 3.5 m road from the far end every ${narrowRoad.everySeconds} s for ${narrowRoad.streamSeconds} s: robotaxi waited ${longestWait.toFixed(1)} s at the ${approach.name} end (limit ${narrowRoad.maxWaitSeconds} s), ${holds} NPC holds for it, crossed ${crossed ? 'yes' : 'no'}, state ${simulation.getSnapshot().state}`,
  );

  return monitor.getStats();
}

function narrowClaimHolds(world: World, beforeHoldMeters: number, speed: number): number {
  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 2 });
  const network = buildRoadNetwork(world);
  const approach = network.edges[network.edgeIndexById.get(narrowRoad.approachEdge) ?? -1];
  const narrow = world.edgeById(narrowRoad.narrowEdge);
  const lines = stopLinesFrom(world, traffic.signals());
  const line = lines.get(narrowRoad.approachEdge)?.line;
  const away = world.outgoingEdges(narrow.from).find((edge) => edge.id !== narrowRoad.narrowEdge)?.id ?? -1;

  if (!approach || line === undefined) {
    return Number.NaN;
  }

  const laneOffset = approach.laneOffsets[approach.laneOffsets.length - 1] ?? 0;
  const distance = line - robotaxiFrontMeters - beforeHoldMeters;
  const pose = poseWithOffset(approach, distance, laneOffset);
  const robotaxi: ExternalVehicle = {
    id: 'robotaxi',
    x: pose.x,
    y: pose.y,
    heading: pose.heading,
    speed,
    length: 4.5,
    width: 1.8,
    centreAheadMeters: robotaxiCentreAheadMeters,
    routePlacement: { edgeId: narrowRoad.approachEdge, distanceAlongEdge: distance, laneOffsetMeters: laneOffset },
  };
  const query = { edgeIds: [narrowRoad.approachEdge, narrowRoad.narrowEdge], edgeId: narrowRoad.approachEdge, distanceAlongEdge: distance, laneOffsetMeters: laneOffset, horizonMeters: 90 };
  traffic.placeVehicle(0, narrowRoad.oncomingEdge, 5, away);
  traffic.step(0.1, [robotaxi]);
  traffic.placeVehicle(1, narrowRoad.feederEdge, narrowRoad.feederDistanceMeters, narrowRoad.oncomingEdge);

  for (let elapsed = 0; elapsed < narrowClaim.watchSeconds; elapsed += 0.1) {
    traffic.lookAhead(query);
    traffic.step(0.1, [robotaxi]);
  }

  return traffic.metrics().narrowRoadHoldCount;
}

function checkNarrowClaimDistance(world: World): void {
  const far = narrowClaimHolds(world, narrowClaim.farMeters, narrowClaim.farSpeedMps);
  const waiting = narrowClaimHolds(world, narrowClaim.waitingMeters, 0);
  record(
    'Canyon Road is claimed only by a robotaxi waiting at it or about to enter',
    far === 0 && waiting > 0,
    `robotaxi ${narrowClaim.farMeters} m short of the edge ${narrowRoad.approachEdge} hold point at ${narrowClaim.farSpeedMps} m/s with a car on the oncoming lane: ${far} NPC holds at the far end; stopped ${narrowClaim.waitingMeters} m short of it: ${waiting} NPC holds`,
  );
}

function checkDeadlockRespawn(world: World): void {
  const traffic = createTrafficSystem(world, { seed: trafficSeed, vehicleCount: 1 });
  const network = buildRoadNetwork(world);
  const edge = network.edges[network.edgeIndexById.get(deadlockRespawn.edgeId) ?? -1];
  const worldEdge = world.edgeById(deadlockRespawn.edgeId);
  const opposite = worldEdge.oppositeEdgeId === undefined ? undefined : world.edgeById(worldEdge.oppositeEdgeId);
  const next = world.outgoingEdges(worldEdge.to).find((candidate) => candidate.id !== worldEdge.oppositeEdgeId);

  if (!edge || !opposite || !next) {
    record('NPC in a mutual wait with a stopped robotaxi respawns after 20 s', false, `edge ${deadlockRespawn.edgeId} has no opposite or exit`);

    return;
  }

  const laneOffset = edge.laneOffsets[edge.laneOffsets.length - 1] ?? 0;
  const pose = poseWithOffset(edge, deadlockRespawn.robotaxiDistanceMeters, laneOffset);
  const oppositeDistance = opposite.length - deadlockRespawn.robotaxiDistanceMeters;
  const robotaxi: ExternalVehicle = {
    id: 'robotaxi',
    x: pose.x,
    y: pose.y,
    heading: pose.heading + Math.PI,
    speed: 0,
    length: 4.5,
    width: 1.8,
    routePlacement: { edgeId: opposite.id, distanceAlongEdge: oppositeDistance, laneOffsetMeters: -laneOffset },
  };
  const query = { edgeIds: [opposite.id], edgeId: opposite.id, distanceAlongEdge: oppositeDistance, laneOffsetMeters: -laneOffset, horizonMeters: 90 };
  const placed = traffic.placeVehicle(0, deadlockRespawn.edgeId, deadlockRespawn.npcDistanceMeters, next.id);
  let stoppedAt: number | null = null;
  let respawnedAt: number | null = null;
  let leadSeen = false;

  for (let elapsed = 0; placed && elapsed < deadlockRespawn.limitSeconds && respawnedAt === null; elapsed += deadlockRespawn.stepSeconds) {
    const lead = traffic.lookAhead(query).leadVehicle;
    leadSeen = leadSeen || lead !== null;
    traffic.step(deadlockRespawn.stepSeconds, [robotaxi]);
    const npc = traffic.vehicles()[0];

    if (stoppedAt === null && npc && npc.edgeId === deadlockRespawn.edgeId && npc.speed < realStopSpeedMps && elapsed > 1) {
      stoppedAt = elapsed;
    }

    if (traffic.metrics().externalDeadlockRespawnCount > 0) {
      respawnedAt = elapsed;
    }
  }

  const waited = stoppedAt !== null && respawnedAt !== null ? respawnedAt - stoppedAt : null;
  record(
    'NPC in a mutual wait with a stopped robotaxi respawns after 20 s',
    leadSeen && waited !== null && waited >= deadlockRespawn.releaseSeconds - 0.5 && waited <= deadlockRespawn.releaseSeconds + deadlockRespawn.slackSeconds,
    `NPC driven up to a stopped robotaxi facing it on edge ${deadlockRespawn.edgeId} (each the other's lead): ${placed ? '' : 'not placed; '}stopped at ${stoppedAt?.toFixed(1) ?? 'never'} s, respawned ${waited === null ? 'never' : `${waited.toFixed(1)} s later`}`,
  );
}

function checkWrongWayPlacement(world: World): void {
  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 0 });
  const link = new RobotaxiTrafficLink(world, traffic);
  const candidates = world.data.edges.filter(
    (edge) => edge.oppositeEdgeId === undefined && edge.length > 2 * wrongWay.clearOfEndsMeters && traffic.approachControl(edge.id) === 'signals',
  );
  const placed: string[] = [];
  let tested = 0;

  for (const edge of candidates.slice(0, wrongWay.edgesToTest)) {
    const pose = poseAlong(edge, edge.length / 2, 0);
    const reversed = pose.heading + Math.PI;
    const crossing = world.data.edges.some((other) => other.id !== edge.id && projectLateral(other.points, pose.x, pose.y) < other.width / 2 + 3);

    const vehicle = { x: pose.x, y: pose.y, heading: reversed, speed: 5, steeringAngle: 0 };
    const route = [String(wrongWay.farRouteEdgeId)];

    if (crossing || link.project(vehicle, route) !== null) {
      continue;
    }

    tested += 1;
    const placement = traffic.locate(pose.x, pose.y, reversed);
    const situation = link.sense(vehicle, route);

    if (placement || situation) {
      placed.push(`${edge.id} (${placement ? `placed on ${placement.edgeId}` : 'no placement'}, ${situation?.stopReason ?? 'no stop'})`);
    }
  }

  record(
    'robotaxi facing against a one-way street is not placed on it',
    tested > 0 && placed.length === 0,
    `${tested} one-way signalised edges, robotaxi at mid-edge facing the wrong way with its route out of reach: ${placed.length === 0 ? 'no placement, no look-ahead' : placed.join('; ')}`,
  );
}

function wrongWayPath(edge: WorldEdge, fromDistance: number): IDrivablePath {
  const points: IDrivablePath['points'] = [];

  for (let along = 0; along <= fromDistance; along += 1) {
    const pose = poseAlong(edge, fromDistance - along, 0);
    points.push({ x: pose.x, y: pose.y, heading: pose.heading + Math.PI, curvature: 0, distanceAlongPath: along, speedLimitMps: 10, isTighterThanVehicle: false });
  }

  return { points, totalLengthMeters: fromDistance };
}

function checkUnplacedSensing(world: World): void {
  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 0 });
  const route = [String(wrongWay.farRouteEdgeId)];
  const edge = world.data.edges.find(
    (candidate) =>
      candidate.oppositeEdgeId === undefined &&
      candidate.length > 2 * wrongWay.clearOfEndsMeters &&
      candidate.length < 2 * unplaced.maxHalfEdgeMeters &&
      world.incomingEdges(candidate.from).some((incoming) => traffic.approachControl(incoming.id) !== 'none') &&
      !world.data.edges.some((other) => other.id !== candidate.id && projectLateral(other.points, poseAlong(candidate, candidate.length / 2, 0).x, poseAlong(candidate, candidate.length / 2, 0).y) < other.width / 2 + 3),
  );

  if (!edge) {
    record('off-route with no placement: obstacles and junctions still handled', false, 'no one-way edge into a controlled junction to test on');

    return;
  }

  const start = edge.length / 2;
  const path = wrongWayPath(edge, start);
  const first = path.points[0];
  const ahead = path.points[unplaced.obstacleAheadMeters];

  if (!first || !ahead) {
    record('off-route with no placement: obstacles and junctions still handled', false, `edge ${edge.id} too short`);

    return;
  }

  const link = new RobotaxiTrafficLink(world, traffic);
  const vehicle: IVehicleState = { x: first.x, y: first.y, heading: first.heading, speed: 0, steeringAngle: 0 };
  const obstacle: ExternalVehicle = { id: sweptObstacle.id, x: ahead.x, y: ahead.y, heading: ahead.heading, speed: 0, length: 4.5, width: 1.8 };
  traffic.step(0.1, [link.externalVehicle(vehicle), obstacle]);
  const placement = traffic.locate(vehicle.x, vehicle.y, vehicle.heading);
  const blocked = link.sense(vehicle, route, null, path);
  traffic.step(0.1, [link.externalVehicle(vehicle)]);
  const open = link.sense(vehicle, route, null, path);
  const stopAt = open?.stopDistanceMeters ?? null;
  const hold = stopAt === null ? undefined : [...path.points].reverse().find((point) => point.distanceAlongPath <= stopAt - robotaxiFrontMeters - unplaced.holdShortMeters);
  let released: number | null = null;
  let heldAtLine = false;

  if (hold) {
    const waiting: IVehicleState = { x: hold.x, y: hold.y, heading: hold.heading, speed: 0, steeringAngle: 0 };

    for (let elapsed = 0; elapsed < unplaced.releaseLimitSeconds && released === null; elapsed += 0.1) {
      traffic.step(0.1, [link.externalVehicle(waiting)]);

      const stopReason = link.sense(waiting, route, null, path)?.stopReason ?? null;
      heldAtLine = heldAtLine || stopReason === 'stop-sign';

      if (heldAtLine && stopReason === null) {
        released = elapsed;
      }
    }
  }

  const leadSeen = blocked?.lead ?? null;
  record(
    'off-route with no placement: obstacles and junctions still handled',
    placement === null &&
      leadSeen !== null &&
      leadSeen.distanceMeters - defaultTrafficGovernorParameters.leadBodyLengthMeters <= unplaced.obstacleAheadMeters &&
      open?.stopReason === 'stop-sign' &&
      stopAt !== null &&
      stopAt <= start + robotaxiFrontMeters &&
      released !== null,
    `robotaxi facing the wrong way on one-way edge ${edge.id}, route out of reach (${placement ? 'placed' : 'no placement'}): stopped car ${unplaced.obstacleAheadMeters} m ahead on its path ${leadSeen ? `seen, gap ${(leadSeen.distanceMeters - defaultTrafficGovernorParameters.leadBodyLengthMeters).toFixed(1)} m` : 'not seen'}; controlled junction at node ${edge.from} ${open?.stopReason ? `treated as an all-way stop ${stopAt?.toFixed(1)} m ahead` : 'ignored'}, released ${released === null ? 'never' : `${released.toFixed(1)} s after stopping at it with the box clear`}`,
  );
}

function projectLateral(points: readonly Point[], x: number, y: number): number {
  let best = Number.POSITIVE_INFINITY;

  for (let index = 1; index < points.length; index += 1) {
    const start = points[index - 1];
    const end = points[index];

    if (!start || !end) {
      continue;
    }

    const segmentX = end[0] - start[0];
    const segmentY = end[1] - start[1];
    const lengthSquared = segmentX * segmentX + segmentY * segmentY;
    const fraction = lengthSquared < 1e-9 ? 0 : Math.min(1, Math.max(0, ((x - start[0]) * segmentX + (y - start[1]) * segmentY) / lengthSquared));
    best = Math.min(best, Math.hypot(x - start[0] - segmentX * fraction, y - start[1] - segmentY * fraction));
  }

  return best;
}

function checkOffEdgeStopSign(world: World): void {
  const traffic = createTrafficSystem(world, { seed: 1, vehicleCount: 0 });
  const query = { edgeIds: [offEdgeStop.edgeId], edgeId: offEdgeStop.edgeId, distanceAlongEdge: offEdgeStop.distance, laneOffsetMeters: offEdgeStop.laneOffset, horizonMeters: 90 };
  const outcomes: string[] = [];
  let released = true;

  for (const placed of [false, true]) {
    const car: ExternalVehicle = {
      id: 'robotaxi',
      x: offEdgeStop.x,
      y: offEdgeStop.y,
      heading: offEdgeStop.heading,
      speed: 0,
      length: 4.5,
      width: 1.8,
      ...(placed ? { routePlacement: { edgeId: offEdgeStop.edgeId, distanceAlongEdge: offEdgeStop.distance, laneOffsetMeters: offEdgeStop.laneOffset } } : {}),
    };
    traffic.reset();
    const first = traffic.lookAhead(query).stopReason;
    let last = first;

    for (let elapsed = 0; elapsed < offEdgeReleaseSeconds; elapsed += 0.1) {
      traffic.step(0.1, [car]);
      last = traffic.lookAhead(query).stopReason;
    }

    released = released && first === 'stop-sign' && last !== 'stop-sign';
    outcomes.push(`${placed ? 'with' : 'without'} route placement: ${first} then ${last ?? 'clear'}`);
  }

  const link = new RobotaxiTrafficLink(world, traffic);
  const edge = world.edgeById(offEdgeStop.edgeId);
  const start = edge.points[0] ?? [0, 0];
  const farOff = link.project({ x: start[0], y: start[1] + farOffRouteMeters, heading: offEdgeStop.heading, speed: 0, steeringAngle: 0 }, [String(offEdgeStop.edgeId)]);
  record(
    'off-edge start: a full stop at the stop line releases the stop sign',
    released && farOff === null,
    `robotaxi stopped 8.75 m off Market Street at the line for ${offEdgeReleaseSeconds} s, ${outcomes.join('; ')}; projection ${farOffRouteMeters} m off the route ${farOff === null ? 'refused' : 'accepted'}`,
  );
}

function runMutualWaitCase(world: World): IRunStats {
  const label = `mutual wait ${mutualWaitCase.vehicleCount} NPCs`;
  const simulation = createSimulation(world, null, mutualWaitCase.vehicleCount, mutualWaitCase.seed);

  for (let elapsed = 0; elapsed < mutualWaitCase.idleSeconds; elapsed += physicsStepSeconds) {
    simulation.advance(advancePerStepSeconds);
  }

  const monitor = new RunMonitor(world, simulation, label);
  const decision = simulation.requestRide(simulation.getSnapshot().home, roadLocationAtNode(world, world.landmark('venue').nodeId, 8));
  const stepLimit = Math.round(rideTimeLimitSeconds / physicsStepSeconds);

  let stoppedSince: number | null = null;
  let longestStop = 0;

  while (decision.accepted && simulation.getSnapshot().state !== 'PARKED_AT_OWNER' && monitor.getStats().steps < stepLimit) {
    monitor.step();
    const snapshot = simulation.getSnapshot();
    const now = snapshot.window.nowSeconds;

    if (snapshot.isDriving && snapshot.car.speed < realStopSpeedMps) {
      stoppedSince ??= now;
      longestStop = Math.max(longestStop, now - stoppedSince);
    } else {
      stoppedSince = null;
    }
  }

  const stats = monitor.getStats();
  record(
    `${label}: no stop of ${mutualWaitCase.maxStopSeconds} s or more`,
    simulation.getSnapshot().state === 'PARKED_AT_OWNER' && longestStop < mutualWaitCase.maxStopSeconds,
    `seed ${mutualWaitCase.seed}, home to venue after ${mutualWaitCase.idleSeconds} s idle (was a 122 s yield for an NPC waiting on the robotaxi in the box before edge 1319): longest continuous stop under ${realStopSpeedMps} m/s ${longestStop.toFixed(1)} s; longest governed stretch, including following a moving lead, ${stats.longestHoldSeconds.toFixed(1)} s (${stats.longestHoldCause}); state ${simulation.getSnapshot().state}`,
  );

  return stats;
}

function main(): void {
  const startedAt = performance.now();
  const world = new World(JSON.parse(readFileSync(worldPath, 'utf8')) as WorldData);
  const neural = createNeuralPolicy(validateDrivingPolicyModel(JSON.parse(readFileSync(modelPath, 'utf8'))));
  const runs: IRunStats[] = [];

  for (const [kind, descriptor] of [['classical', null], ['neural', neural]] as const) {
    runs.push(runPlainRide(world, descriptor, `plain ride ${kind}`));
    runs.push(runDemo(world, descriptor, `demo 20x ${kind}`));
    runs.push(runCrossingYield(world, descriptor, `crossing yield ${kind}`));
    runs.push(runStopSignRide(world, descriptor, `stop-sign ride ${kind}`));
  }

  const browserPaced = runBrowserPacedDemo(world, neural, 'demo browser-paced neural');
  runs.push(...phantomCrossLaneOffsets.map((offset) => runPhantomJunction(world, offset)));
  runs.push(runMutualWaitCase(world));
  runs.push(runNarrowRoad(world));
  const holdRuns = [...runs, browserPaced];
  checkOffEdgeStopSign(world);
  checkCrossingObstacles(world);
  checkSweptObstacles(world);
  checkSweptBackObstacles(world);
  checkLaneMismatchObstacle(world);
  checkExitRoomOnTurn(world);
  checkExceptionWaits(world, checkStopLineClearance(world));
  checkRedLineBackstop(world);
  checkRedLineReach(world);
  checkNarrowQueueWait(world);
  checkWrongWayPlacement(world);
  checkUnplacedSensing(world);
  checkDeadlockRespawn(world);
  checkNarrowClaimDistance(world);
  checkYieldRelease(world);
  checkPredictionPhaseSweep(world);

  console.log(`\nTraffic on: seed ${trafficSeed}, ${vehicleCount} NPCs (set NPCS or pass a count), sampled every ${physicsStepSeconds} s physics step\n`);
  console.log('Run                        steps  overlaps  min ctr  signals  red  stop signs  real stops  crossings  conflicts  yield holds  red stops  lead stops  lead hold  any hold  fallbacks');

  for (const run of runs) {
    console.log(
      `${run.label.padEnd(26)} ${String(run.steps).padStart(6)}  ${String(run.overlaps).padStart(8)}  ${run.closestBodyGapMeters.toFixed(2).padStart(6)}m  ${String(run.signalPassages).padStart(7)}  ${String(run.redEntries).padStart(3)}  ${String(run.stopSignPassages).padStart(10)}  ${String(run.realStops).padStart(10)}  ${String(run.crossingPassages).padStart(9)}  ${String(run.crossingConflicts).padStart(9)}  ${String(run.yieldHolds).padStart(11)}  ${String(run.redStops).padStart(9)}  ${String(run.leadStops).padStart(10)}  ${run.longestLeadHoldSeconds.toFixed(1).padStart(8)}s  ${run.longestHoldSeconds.toFixed(1).padStart(7)}s  ${String(run.fallbacks.length).padStart(9)}`,
    );
  }

  for (const kind of ['classical', 'neural']) {
    const modeRuns = runs.filter((run) => run.label.endsWith(kind));
    const redStops = modeRuns.reduce((sum, run) => sum + run.redStops, 0);
    const leadStops = modeRuns.reduce((sum, run) => sum + run.leadStops, 0);
    record(`${kind}: stops at red lights and behind NPCs`, redStops > 0 && leadStops > 0, `${redStops} full stops held by a red light, ${leadStops} held behind a vehicle`);
  }

  const total = (pick: (run: IRunStats) => number): number => runs.reduce((sum, run) => sum + pick(run), 0);
  record('robotaxi body never overlaps an NPC (oriented boxes)', total((run) => run.overlaps) === 0, `${total((run) => run.overlaps)} overlapping samples over ${total((run) => run.steps)} steps`);
  record('robotaxi never enters a signal on red', total((run) => run.redEntries) === 0 && total((run) => run.signalPassages) > 0, `${total((run) => run.signalPassages)} signal stop lines crossed, ${total((run) => run.redEntries)} on red`);
  record(
    'robotaxi makes a real stop at stop signs',
    total((run) => run.stopSignPassages) > 0 && total((run) => run.stopSignPassages) === total((run) => run.realStops),
    `${total((run) => run.stopSignPassages)} stop lines crossed, ${total((run) => run.realStops)} after a stop under ${realStopSpeedMps} m/s`,
  );
  record(
    'robotaxi never shares the crossing with the other road',
    total((run) => run.crossingConflicts) === 0 && total((run) => run.crossingPassages) > 0,
    `${total((run) => run.crossingPassages)} crossing passages, ${total((run) => run.crossingConflicts)} shared samples`,
  );
  const longestLeadHold = holdRuns.reduce((longest, run) => (run.longestLeadHoldSeconds > longest.longestLeadHoldSeconds ? run : longest));
  record(
    `robotaxi never held behind a lead vehicle for ${maxLeadHoldSeconds} s or more`,
    longestLeadHold.longestLeadHoldSeconds < maxLeadHoldSeconds,
    `longest continuous lead hold ${longestLeadHold.longestLeadHoldSeconds.toFixed(1)} s sim (${longestLeadHold.label}) across ${holdRuns.length} traffic-on runs`,
  );
  const longestHold = holdRuns.reduce((longest, run) => (run.longestHoldSeconds > longest.longestHoldSeconds ? run : longest));
  record(
    `robotaxi never held for ${maxHoldSeconds} s or more by any cause`,
    longestHold.longestHoldSeconds < maxHoldSeconds,
    `longest continuous hold ${longestHold.longestHoldSeconds.toFixed(1)} s sim (${longestHold.longestHoldCause}, ${longestHold.label}); limit is one 41.5 s red plus one more 75 s cycle for a queue that misses a green`,
  );
  const fallbacks = runs.flatMap((run) => run.fallbacks.map((reason) => `${run.label}: ${reason}`));
  record('zero safety fallbacks with traffic on', fallbacks.length === 0, fallbacks.length === 0 ? `0 fallbacks; governor held on ${total((run) => run.governorHoldSteps)} steps; ${total((run) => run.deadlockReleases)} yield deadlock releases` : fallbacks.join('; '));

  const nameWidth = Math.max(...rows.map((row) => row.name.length), 5);
  console.log(`\n${'Check'.padEnd(nameWidth)}  Result  Details`);

  for (const row of rows) {
    console.log(`${row.name.padEnd(nameWidth)}  ${row.passed ? 'PASS  ' : 'FAIL  '}  ${row.details}`);
  }

  const failedCount = rows.filter((row) => !row.passed).length;
  console.log(`\n${rows.length - failedCount}/${rows.length} integration checks passed in ${((performance.now() - startedAt) / 1000).toFixed(1)} s`);
  process.exitCode = failedCount > 0 ? 1 : 0;
}

main();
