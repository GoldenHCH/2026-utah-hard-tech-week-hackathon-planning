import type { World } from '../world';
import {
  centreOffsetMetres,
  conflictMetres,
  exitClearMetres,
  bodyHalfLengthMetres,
  bodyHalfWidthMetres,
  boxGap,
  buildJunctionGeometry,
  findMovement,
  frontReachMetres,
  laneStride,
  movementPose,
  movementsConflict,
  narrowRoadMetres,
  obstacleMarginMetres,
  sweepNear,
} from './junctions';
import type { CrossingEntry, JunctionGeometry, Movement } from './junctions';
import { buildRoadNetwork, headingsAlign, nearestTravelLane, poseOnLane, poseWithOffset, projectOntoEdge, projectOntoNetwork, wrapAngle } from './lanes';
import type { EdgeGeometry, LanePoint, RoadNetwork } from './lanes';
import {
  collectSpawnSlots,
  createNpc,
  extendRoute,
  idmAcceleration,
  idmMaxAcceleration,
  idmMaxBrake,
  internalStepSeconds,
  minimumRearAxleGapMetres,
  spawnFleet,
  stopDwellSeconds,
  stoppedSpeedMps,
  stuckTimeoutSeconds,
  vehicleLengthMetres,
} from './npc';
import type { NpcVehicle, SpawnSlot } from './npc';
import { createRng } from './rng';
import type { Rng } from './rng';
import { buildSignalSystem, phaseAt, readIntersectionHints } from './signals';
import type { ApproachKind, SignalSystem } from './signals';
import type {
  BoxHoldReason,
  CrossingZone,
  DrivenPath,
  ExternalRoutePlacement,
  ExternalVehicle,
  JunctionAhead,
  LookAheadLead,
  LookAheadQuery,
  LookAheadResult,
  NetworkPlacement,
  NpcVehicleState,
  ObstacleQuery,
  PlannedLaneSample,
  SignalHeadState,
  SignalPhase,
  StopReason,
  TrafficMetrics,
  TrafficSystemOptions,
  VehicleBody,
} from './types';

type YieldBlock = 'none' | 'stopped' | 'moving';

interface PendingStop {
  node: number;
  lineAlong: number;
}

interface TrackedExternal {
  id: string;
  x: number;
  y: number;
  heading: number;
  speed: number;
  length: number;
  width: number;
  centreAhead: number;
  frontReach: number;
  cx: number;
  cy: number;
  edgeIndex: number;
  laneIndex: number;
  distance: number;
  projected: boolean;
  dwellNode: number;
  dwellTime: number;
  satisfiedNodes: Set<number>;
  key: number;
  lookRoute: number[];
  deniedCrossings: Set<number>;
  routePlacement: ExternalRoutePlacement | null;
  pendingStop: PendingStop | null;
  leadNpc: number;
  leadNpcTime: number;
  narrowWaitEdge: number;
  narrowWaitTime: number;
}

interface Gate {
  node: number;
  edge: number;
  lane: number;
  move: number;
  holdDist: number;
  lineDist: number;
  entry: boolean;
  kind: ApproachKind;
  level: number;
  high: boolean;
}

interface Obstacle {
  distance: number;
  speed: number;
  external: boolean;
}

interface Candidate {
  npc: number;
  x: number;
  y: number;
  heading: number;
  speed: number;
}

interface CrossingApproach {
  npc: number;
  road: number;
  hold: number;
  clear: number;
}

interface CrossingRef {
  crossing: number;
  entry: CrossingEntry;
}

interface Segment {
  edge: number;
  lane: number;
  inMove: number;
  outMove: number;
  base: number;
}

const geometryByWorld = new WeakMap<World, { network: RoadNetwork; junctions: JunctionGeometry }>();

function geometryFor(world: World): { network: RoadNetwork; junctions: JunctionGeometry } {
  const cached = geometryByWorld.get(world);

  if (cached) {
    return cached;
  }

  const network = buildRoadNetwork(world);
  const built = { network, junctions: buildJunctionGeometry(network) };
  geometryByWorld.set(world, built);

  return built;
}

const freeGapMetres = 1e6;
const gateLookMetres = 90;
const leaderLookMetres = 110;
const threatRangeMetres = 45;
const threatEtaSeconds = 5;
const yellowStopDecel = 4;
const releaseDecel = 4.5;
const plannedBrake = 1.5;
const emergencyDecel = 9;
const corridorRadius = 2.6;
const stationaryFootprint = 2.8;
const corridorStepMetres = 1;
const externalMatchMetres = 12;
const spawnExternalClearance = 15;
const exitRoomSpeedMps = 2.5;
const exitSearchMetres = 20;
const exitJoinToleranceMetres = 0.25;
const exitJoinHeadingRadians = Math.PI / 4;
const stopSignReachMetres = 2;
const oncomingPassMetres = 2.1;
const oncomingHeadingRadians = (3 * Math.PI) / 4;
const waitingOnExternalMetres = 15;
const narrowClaimReachMetres = 5;
const narrowClaimSeconds = 3;
const externalDeadlockSeconds = 20;
const leadMemorySeconds = 0.5;
const signalScanSeconds = 0.25;
const entryHoldGapMetres = 0.3;
const crossingHeadingRadians = Math.PI / 4;
const junctionSearchSlackMetres = 30;
const junctionWatchMetres = 25;
const entryCreepSpeedMps = 2;
const entrySlackSeconds = 2;
const entryScanLimitSeconds = 20;
const redLineBlockSeconds = 20;
const redLineBoxReachMetres = 1;
const stoppedAtBoxMetres = 8;
const atLineMetres = 1.5;
const routePathCapacity = 1024;
const routePathStepMetres = 0.5;
const obstacleReachSlackMetres = 12;
const sweptCentreStretch = 2;
const sameVehicleMetres = 0.5;
const npcBody: VehicleBody = { centreAheadMeters: centreOffsetMetres, lengthMeters: 2 * bodyHalfLengthMetres, widthMeters: 2 * bodyHalfWidthMetres };

export class TrafficSystem {
  private readonly _network: RoadNetwork;
  private readonly _signals: SignalSystem;
  private readonly _junctions: JunctionGeometry;
  private readonly _slots: SpawnSlot[];
  private readonly _vehicleCount: number;
  private readonly _buckets: number[][];
  private _occupiedBuckets: number[] = [];
  private readonly _entryNpc: number[][];
  private readonly _entryMove: number[][];
  private readonly _entryExternals: number[][];
  private _touchedNodes: number[] = [];
  private _externalNodes: number[] = [];
  private _segmentCache: Segment[][] = [];
  private readonly _nodeTouched: Uint8Array;
  private readonly _approachers: number[][];
  private _approacherNodes: number[] = [];
  private _gates: (Gate | null)[] = [];
  private _waitingOnExternal: boolean[] = [];
  private _externalDeadlockSeconds: number[] = [];
  private _gateBlockedByExternal: boolean[] = [];
  private _rng: Rng;
  private _seed: number;
  private _npcs: NpcVehicle[];
  private _time = 0;
  private _stuckRespawnCount = 0;
  private _deadEndRespawnCount = 0;
  private _redLightEntryCount = 0;
  private _emergencyBrakeCount = 0;
  private _externalDeadlockRespawnCount = 0;
  private _narrowRoadHoldCount = 0;
  private _redLineBlockRespawnCount = 0;
  private _redLineBlockSeconds: number[] = [];
  private _narrowHeld: boolean[] = [];
  private _externals: TrackedExternal[] = [];
  private readonly _externalById = new Map<string, TrackedExternal>();
  private _snapshot: readonly NpcVehicleState[] | null = null;
  private _stepRemaining = 0;
  private readonly _crossingsByEdge = new Map<number, CrossingRef[]>();
  private _crossingHolders: Set<number>[] = [];
  private _crossingQueues: number[][] = [];
  private _nextExternalKey = -1;
  private readonly _routePathX = new Float64Array(routePathCapacity);
  private readonly _routePathY = new Float64Array(routePathCapacity);
  private readonly _routePathHeading = new Float64Array(routePathCapacity);
  private readonly _routePathDistance = new Float64Array(routePathCapacity);
  private _routePathCount = 0;
  private _contactHeading = 0;

  public constructor(world: World, options: TrafficSystemOptions) {
    const geometry = geometryFor(world);
    this._network = geometry.network;
    this._signals = buildSignalSystem(
      this._network,
      readIntersectionHints(world.data),
      options.cycleSeconds ?? 75,
      options.yellowSeconds ?? 3,
      world.data.edges.map((edge) => edge.name),
      geometry.junctions,
    );
    this._junctions = this._signals.junctions;
    this._slots = collectSpawnSlots(this._network, this._signals);
    this._vehicleCount = Math.max(0, Math.floor(options.vehicleCount));
    this._seed = options.seed;
    this._rng = createRng(this._seed);
    this._buckets = Array.from({ length: this._network.edges.length * laneStride }, () => []);
    this._entryNpc = this._network.nodes.map(() => []);
    this._entryMove = this._network.nodes.map(() => []);
    this._entryExternals = this._network.nodes.map(() => []);
    this._nodeTouched = new Uint8Array(this._network.nodes.length);
    this._approachers = this._network.nodes.map(() => []);
    this._junctions.crossings.forEach((crossing, index) => {
      for (const entry of crossing.entries) {
        const list = this._crossingsByEdge.get(entry.edge) ?? [];
        list.push({ crossing: index, entry });
        this._crossingsByEdge.set(entry.edge, list);
      }
    });
    this._npcs = this._spawn();
    this._afterChange();
  }

  public step(dtSimSeconds: number, external: readonly ExternalVehicle[]): void {
    this._syncExternals(external);
    this._projectExternals();
    this._assignExternals();
    this._rebuildEntries();

    if (!Number.isFinite(dtSimSeconds) || dtSimSeconds <= 0) {
      return;
    }

    let remaining = dtSimSeconds;

    while (remaining > 1e-8) {
      const slice = Math.min(internalStepSeconds, remaining);
      this._stepRemaining = remaining;
      this._substep(slice);
      remaining -= slice;
    }

    this._snapshot = null;
  }

  public vehicles(): readonly NpcVehicleState[] {
    if (!this._snapshot) {
      this._snapshot = Object.freeze(
        this._npcs.map((npc) =>
          Object.freeze({
            id: npc.id,
            x: npc.x,
            y: npc.y,
            heading: npc.heading,
            speed: npc.speed,
            bodyType: npc.bodyType,
            colorIndex: npc.colorIndex,
            edgeId: npc.edgeId,
            laneIndex: npc.laneIndex,
            distanceAlongEdge: npc.distanceAlongEdge,
          }),
        ),
      );
    }

    return this._snapshot;
  }

  public signals(): readonly SignalHeadState[] {
    this._refreshPhases();

    return this._signals.heads;
  }

  public lookAhead(query: LookAheadQuery): LookAheadResult {
    const result: LookAheadResult = { stopLineDistance: null, stopReason: null, leadVehicle: null, boxHoldDistance: null, boxHoldReason: null, stopBlockersWaiting: false };
    const originEdge = this._edgeById(query.edgeId);

    if (!originEdge) {
      return result;
    }

    const origin = poseWithOffset(originEdge, query.distanceAlongEdge, query.laneOffsetMeters);
    const matched = query.drivenPath ? this._matchExternal(query.drivenPath.x, query.drivenPath.y) : this._matchExternal(origin.x, origin.y);
    const body = query.body ?? npcBody;
    const originLane = nearestTravelLane(originEdge, query.laneOffsetMeters);
    const fromKerb = Math.max(0, originEdge.laneOffsets.length - 1 - originLane);
    const horizon = Math.max(0, query.horizonMeters);
    const route = this._routeFrom(query);
    const planned = this._plannedOffsetsFrom(query);

    if (matched) {
      matched.lookRoute = route;
      matched.pendingStop = null;
    }

    const lanes: number[] = [];
    let travelled = 0;

    for (let routeIndex = 0; routeIndex < route.length; routeIndex += 1) {
      const edge = this._network.edges[route[routeIndex] ?? -1];

      if (!edge) {
        break;
      }

      const plannedOffset = offsetAlong(planned[routeIndex], edge.length);
      const keptLane = routeIndex === 0 ? originLane : Math.max(0, edge.laneOffsets.length - 1 - fromKerb);
      const lane = plannedOffset === undefined ? keptLane : nearestTravelLane(edge, plannedOffset);
      lanes.push(lane);
    }

    for (let routeIndex = 0; routeIndex < lanes.length; routeIndex += 1) {
      const edge = this._network.edges[route[routeIndex] ?? -1];

      if (!edge) {
        break;
      }

      const fromDistance = routeIndex === 0 ? query.distanceAlongEdge : 0;

      if (!result.stopReason && matched) {
        this._considerCrossing(result, edge, matched, fromDistance, travelled, horizon, body);
      }

      if (!result.stopReason) {
        this._considerStop(result, edge, lanes[routeIndex] ?? 0, route[routeIndex + 1], fromDistance, travelled, horizon, matched);
      }

      travelled += Math.max(0, edge.length - fromDistance);

      if (travelled > horizon) {
        break;
      }
    }

    const path = query.drivenPath ?? this._routePath(route, lanes, planned, query.distanceAlongEdge, query.laneOffsetMeters, horizon, origin);
    result.leadVehicle = this._obstacleOnPath(path, body, horizon, matched);
    const routeStart = query.edgeIds.indexOf(query.edgeId);
    const routeEnd = routeStart >= 0 && routeStart + route.length === query.edgeIds.length ? query.routeEndDistance : undefined;
    this._boxHold(result, route, query.distanceAlongEdge, horizon, matched, routeEnd, body, path);

    return result;
  }

  public obstacleAhead(query: ObstacleQuery): LookAheadLead | null {
    const matched = this._matchExternal(query.drivenPath.x, query.drivenPath.y);

    return this._obstacleOnPath(query.drivenPath, query.body, Math.max(0, query.horizonMeters), matched);
  }

  public junctionAhead(query: ObstacleQuery): JunctionAhead | null {
    const path = query.drivenPath;
    const horizon = Math.max(0, query.horizonMeters);
    const front = frontReachOf(query.body);
    const reach = horizon + front + junctionSearchSlackMetres;
    const nearby: number[] = [];

    for (const node of this._network.nodes) {
      if (this._junctions.reserve[node.index] && Math.abs(node.x - path.x) <= reach && Math.abs(node.y - path.y) <= reach && this._nodeControlled(node.index)) {
        nearby.push(node.index);
      }
    }

    const inside = (x: number, y: number, heading: number, nodeIndex: number): boolean => {
      const node = this._network.nodes[nodeIndex];
      const radius = this._junctions.boxRadius[nodeIndex] ?? 0;

      return node !== undefined && Math.hypot(x + Math.cos(heading) * front - node.x, y + Math.sin(heading) * front - node.y) <= radius;
    };
    const candidates = nearby.filter((nodeIndex) => !inside(path.x, path.y, path.heading, nodeIndex));

    for (let index = path.startIndex; index < path.endIndex && candidates.length > 0; index += 1) {
      const travel = (path.pointDistance[index] ?? 0) - path.startDistance;

      if (travel > horizon) {
        break;
      }

      for (const nodeIndex of candidates) {
        if (inside(path.pointX[index] ?? 0, path.pointY[index] ?? 0, path.pointHeading[index] ?? 0, nodeIndex)) {
          return { nodeId: this._network.nodes[nodeIndex]?.id ?? -1, distanceMeters: Math.max(0, travel) + front, clear: this._junctionClear(nodeIndex, path) };
        }
      }
    }

    return null;
  }

  public approachControl(edgeId: number): ApproachKind {
    const edge = this._edgeById(edgeId);
    const control = edge ? this._signals.controls[edge.index] : undefined;

    if (!edge || !control || !Number.isFinite(control.stopDistance) || !this._junctions.reserve[edge.toIndex]) {
      return 'none';
    }

    return control.kind;
  }

  public isPermissiveTurn(edgeId: number, nextEdgeId: number): boolean {
    const edge = this._edgeById(edgeId);
    const next = this._edgeById(nextEdgeId);
    const control = edge ? this._signals.controls[edge.index] : undefined;

    if (!edge || !next || control?.kind !== 'signals' || next.index === edge.oppositeIndex) {
      return false;
    }

    const movement = this._junctions.movements[findMovement(this._junctions, edge.index, 0, next.index)];

    return movement?.turn === 'left' || movement?.turn === 'u-turn';
  }

  public placeVehicle(vehicleIndex: number, edgeId: number, distanceAlongEdge: number, nextEdgeId: number, onlyLane?: number): boolean {
    const npc = this._npcs[vehicleIndex];
    const edge = this._edgeById(edgeId);
    const next = this._edgeById(nextEdgeId);

    if (!npc || !edge || !next) {
      return false;
    }

    for (let laneIndex = edge.laneOffsets.length - 1; laneIndex >= 0; laneIndex -= 1) {
      if (onlyLane !== undefined && laneIndex !== onlyLane) {
        continue;
      }

      const move = this._junctions.movements[findMovement(this._junctions, edge.index, laneIndex, next.index)];
      const slot: SpawnSlot = { edgeIndex: edge.index, distance: distanceAlongEdge, laneIndex };

      if (!move || !move.allowed) {
        continue;
      }

      if (!this._slotIsClear(slot, npc.id, onlyLane !== undefined)) {
        return false;
      }

      const fresh = createNpc(this._network, this._junctions, slot, npc.id, this._rng);
      fresh.route = [{ edge: move.toEdge, lane: move.toLane, move: move.id }];
      extendRoute(this._network, this._junctions, fresh, this._rng);
      this._dropClaim(vehicleIndex, npc);
      Object.assign(npc, { ...fresh, bodyType: npc.bodyType, colorIndex: npc.colorIndex });
      this._writePose(npc);
      this._snapshot = null;

      return true;
    }

    return false;
  }

  public timeSeconds(): number {
    return this._time;
  }

  public secondsUntilGreen(edgeId: number, atSeconds: number): number {
    const edge = this._edgeById(edgeId);
    const control = edge ? this._signals.controls[edge.index] : undefined;
    const intersection = edge ? this._signals.intersections[edge.toIndex] : undefined;
    const clock = intersection ? this._signals.clocks[intersection.clockIndex] : undefined;

    if (!control || control.kind !== 'signals' || !clock) {
      return 0;
    }

    for (let waited = 0; waited <= clock.cycle; waited += signalScanSeconds) {
      if (phaseAt(clock, control.phaseGroup, atSeconds + waited) === 'green') {
        return waited;
      }
    }

    return clock.cycle;
  }

  public locate(x: number, y: number, heading: number): NetworkPlacement | null {
    const projection = projectOntoNetwork(this._network, x, y, heading, true);
    const edge = projection ? this._network.edges[projection.edgeIndex] : undefined;

    if (!projection || !edge) {
      return null;
    }

    return { edgeId: edge.id, distanceAlongEdge: projection.distance, laneOffsetMeters: projection.offset };
  }

  public crossings(): readonly CrossingZone[] {
    return this._junctions.crossings.map((crossing) => ({
      x: crossing.x,
      y: crossing.y,
      entries: crossing.entries.map((entry) => ({
        edgeId: this._network.edges[entry.edge]?.id ?? -1,
        road: entry.road,
        enterDistance: entry.enter,
        exitDistance: entry.exit,
      })),
    }));
  }

  public reset(seed?: number): void {
    if (seed !== undefined) {
      this._seed = seed;
    }

    this._rng = createRng(this._seed);
    this._time = 0;
    this._stuckRespawnCount = 0;
    this._deadEndRespawnCount = 0;
    this._redLightEntryCount = 0;
    this._emergencyBrakeCount = 0;
    this._externalDeadlockRespawnCount = 0;
    this._narrowRoadHoldCount = 0;
    this._redLineBlockRespawnCount = 0;
    this._narrowHeld = [];

    for (const track of this._externals) {
      track.dwellNode = -1;
      track.dwellTime = 0;
      track.satisfiedNodes.clear();
      track.deniedCrossings.clear();
      track.pendingStop = null;
      track.leadNpc = -1;
      track.leadNpcTime = Number.NEGATIVE_INFINITY;
      track.narrowWaitEdge = -1;
      track.narrowWaitTime = Number.NEGATIVE_INFINITY;
    }

    this._npcs = this._spawn();
    this._afterChange();
  }

  public metrics(): TrafficMetrics {
    return {
      stuckRespawnCount: this._stuckRespawnCount,
      deadEndRespawnCount: this._deadEndRespawnCount,
      redLightEntryCount: this._redLightEntryCount,
      emergencyBrakeCount: this._emergencyBrakeCount,
      externalDeadlockRespawnCount: this._externalDeadlockRespawnCount,
      narrowRoadHoldCount: this._narrowRoadHoldCount,
      redLineBlockRespawnCount: this._redLineBlockRespawnCount,
    };
  }

  private _spawn(): NpcVehicle[] {
    return spawnFleet(this._network, this._junctions, this._slots, this._vehicleCount, this._rng, (slot) =>
      this._farFromExternals(slot),
    );
  }

  private _afterChange(): void {
    this._snapshot = null;
    this._crossingHolders = this._junctions.crossings.map(() => new Set<number>());
    this._crossingQueues = this._junctions.crossings.map(() => []);
    this._gates = this._npcs.map(() => null);
    this._waitingOnExternal = this._npcs.map(() => false);
    this._externalDeadlockSeconds = this._npcs.map(() => 0);
    this._redLineBlockSeconds = this._npcs.map(() => 0);
    this._gateBlockedByExternal = this._npcs.map(() => false);
    this._writePoses();
    this._rebuildBuckets();
    this._projectExternals();
    this._assignExternals();
    this._rebuildEntries();
    this._refreshPhases();
  }

  private _substep(dt: number): void {
    this._rebuildBuckets();
    this._rebuildEntries();
    this._planGates();
    const holds = this._decide();
    this._reserveCrossings(holds);
    const candidates = this._corridorCandidates();
    const count = this._npcs.length;
    const nextSpeed = new Float64Array(count);
    const advance = new Float64Array(count);

    for (let index = 0; index < count; index += 1) {
      const npc = this._npcs[index];

      if (npc) {
        this._plan(index, npc, holds[index] ?? Number.POSITIVE_INFINITY, candidates, dt, nextSpeed, advance);
      }
    }

    for (let index = 0; index < count; index += 1) {
      const npc = this._npcs[index];

      if (npc) {
        this._apply(npc, nextSpeed[index] ?? 0, advance[index] ?? 0);
      }
    }

    this._writePoses();
    this._updateTimers(dt, holds);
    this._time += dt;
    this._updateExternalDwell(dt);
    this._rebuildBuckets();
    this._rebuildEntries();
    this._refreshPhases();
  }

  private _segments(npc: NpcVehicle): Segment[] {
    const cached = this._npcs[npc.id] === npc ? this._segmentCache[npc.id] : undefined;

    return cached ?? this._buildSegments(npc);
  }

  private _buildSegments(npc: NpcVehicle): Segment[] {
    const segments: Segment[] = [
      { edge: npc.edgeIndex, lane: npc.laneIndex, inMove: npc.inMove, outMove: npc.route[0]?.move ?? -1, base: -npc.distance },
    ];
    let base = (this._network.edges[npc.edgeIndex]?.length ?? 0) - npc.distance;

    for (let index = 0; index < npc.route.length; index += 1) {
      const step = npc.route[index];

      if (!step) {
        break;
      }

      segments.push({ edge: step.edge, lane: step.lane, inMove: step.move, outMove: npc.route[index + 1]?.move ?? -1, base });
      base += this._network.edges[step.edge]?.length ?? 0;
    }

    return segments;
  }

  private _poseAt(edgeIndex: number, lane: number, distance: number, inMove: number, outMove: number): LanePoint {
    const edge = this._network.edges[edgeIndex];

    if (!edge) {
      return { x: 0, y: 0, heading: 0 };
    }

    const outgoing = outMove >= 0 ? this._junctions.movements[outMove] : undefined;

    if (outgoing && outgoing.span > 0 && distance > edge.length - outgoing.fromZone) {
      return movementPose(outgoing, distance - (edge.length - outgoing.fromZone));
    }

    const incoming = inMove >= 0 ? this._junctions.movements[inMove] : undefined;

    if (incoming && incoming.span > 0 && incoming.toEdge === edgeIndex && distance < incoming.toZone) {
      return movementPose(incoming, incoming.fromZone + Math.max(0, distance));
    }

    return poseOnLane(edge, distance, lane);
  }

  private _planGates(): void {
    this._segmentCache = this._npcs.map((npc) => this._buildSegments(npc));
    for (const nodeIndex of this._approacherNodes) {
      this._approachers[nodeIndex] = [];
    }

    this._approacherNodes = [];
    this._gates = this._npcs.map((npc, index) => {
      const gate = this._gateFor(npc);

      if (gate) {
        const list = this._approachers[gate.node];

        if (list) {
          if (list.length === 0) {
            this._approacherNodes.push(gate.node);
          }

          list.push(index);
        }
      }

      return gate;
    });
  }

  private _gateFor(npc: NpcVehicle, after = -1): Gate | null {
    let passed = after < 0;

    for (const segment of this._segments(npc)) {
      if (!passed) {
        passed = segment.edge === after;
        continue;
      }

      if (segment.base > gateLookMetres) {
        return null;
      }

      const edge = this._network.edges[segment.edge];

      if (!edge) {
        return null;
      }

      const nodeIndex = edge.toIndex;

      if (!this._junctions.reserve[nodeIndex]) {
        continue;
      }

      const move = this._junctions.movements[segment.outMove];

      if (!move) {
        return null;
      }

      if (npc.occupancies.some((occupancy) => occupancy.move === move.id)) {
        continue;
      }

      const control = this._signals.controls[segment.edge];

      if (!control) {
        return null;
      }

      const lineDist = segment.base + control.rearStopLimit;
      const entry = segment.base > 0.02 && this._entryHoldApplies(segment.edge);

      return {
        node: nodeIndex,
        edge: segment.edge,
        lane: segment.lane,
        move: move.id,
        holdDist: entry ? segment.base - frontReachMetres - entryHoldGapMetres : lineDist,
        lineDist,
        entry,
        kind: control.kind,
        level: levelOf(control.kind),
        high: move.turn === 'straight' || move.turn === 'right',
      };
    }

    return null;
  }

  private _decide(): number[] {
    const holds = this._npcs.map(() => Number.POSITIVE_INFINITY);
    this._gateBlockedByExternal = this._npcs.map(() => false);
    const order: number[] = [];

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];
      const gate = this._gates[index];

      if (!npc || !gate) {
        continue;
      }

      const window = Math.max(25, (npc.speed * npc.speed) / 4 + 15);

      if (gate.holdDist <= window || npc.claimMove === gate.move) {
        order.push(index);
      }
    }

    order.sort((first, second) => {
      const a = this._npcs[first];
      const b = this._npcs[second];
      const ga = this._gates[first];
      const gb = this._gates[second];

      if (!a || !b || !ga || !gb) {
        return first - second;
      }

      const claimedDelta = Number(b.claimMove === gb.move) - Number(a.claimMove === ga.move);

      if (claimedDelta !== 0) {
        return claimedDelta;
      }

      if (ga.level !== gb.level) {
        return gb.level - ga.level;
      }

      if (Math.abs(a.waitTime - b.waitTime) > 1e-6) {
        return b.waitTime - a.waitTime;
      }

      if (Math.abs(ga.holdDist - gb.holdDist) > 1e-6) {
        return ga.holdDist - gb.holdDist;
      }

      return a.id - b.id;
    });

    for (const index of order) {
      const npc = this._npcs[index];
      const gate = this._gates[index];

      if (!npc || !gate) {
        continue;
      }

      const claimed = npc.claimMove === gate.move;
      const go = this._permitted(index, npc, gate);

      if (go) {
        if (!claimed) {
          this._dropClaim(index, npc);
          npc.claimNode = gate.node;
          npc.claimMove = gate.move;
          this._entryNpc[gate.node]?.push(index);
          this._entryMove[gate.node]?.push(gate.move);
          this._touch(gate.node);
        }

        continue;
      }

      const firm = gate.kind === 'signals' && this._signalPhase(gate.edge) !== 'green';
      const canStop = gate.holdDist > 0.02 && (npc.speed * npc.speed) / (2 * gate.holdDist) <= (firm ? idmMaxBrake : releaseDecel);

      if (claimed && !canStop) {
        continue;
      }

      if (claimed) {
        this._dropClaim(index, npc);
      }

      holds[index] = gate.holdDist;
    }

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];
      const gate = this._gates[index];

      if (npc && gate) {
        holds[index] = Math.min(holds[index] ?? Number.POSITIVE_INFINITY, this._holdBeyond(index, npc, gate));
      }
    }

    return holds;
  }

  private _reserveCrossings(holds: number[]): void {
    if (this._junctions.crossings.length === 0) {
      return;
    }

    const approaches: CrossingApproach[][] = this._junctions.crossings.map(() => []);

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];

      if (!npc) {
        continue;
      }

      const window = Math.max(25, (npc.speed * npc.speed) / 4 + 15);
      const seen = new Set<number>();

      for (const segment of this._segments(npc)) {
        if (segment.base > gateLookMetres) {
          break;
        }

        for (const ref of this._crossingsByEdge.get(segment.edge) ?? []) {
          const hold = segment.base + ref.entry.hold;
          const clear = segment.base + ref.entry.clear;

          if (seen.has(ref.crossing) || clear <= 0) {
            continue;
          }

          seen.add(ref.crossing);

          if (hold <= window) {
            approaches[ref.crossing]?.push({ npc: index, road: ref.entry.road, hold, clear });
          }
        }
      }
    }

    this._addExternalApproaches(approaches);

    approaches.forEach((list, crossing) => {
      const holders = this._crossingHolders[crossing] ?? new Set<number>();
      const queue = this._crossingQueues[crossing] ?? [];
      const roadOf = new Map(list.map((approach) => [approach.npc, approach.road]));
      const occupied = new Set<number>();

      for (const holder of [...holders]) {
        const approach = list.find((candidate) => candidate.npc === holder);
        const speed = this._approachSpeed(holder);

        if (!approach || speed === null || (approach.hold > 0.5 && speed < stoppedSpeedMps)) {
          holders.delete(holder);
        } else {
          occupied.add(approach.road);
        }
      }

      for (const external of this._externals) {
        for (const ref of external.projected ? (this._crossingsByEdge.get(external.edgeIndex) ?? []) : []) {
          if (ref.crossing === crossing && external.distance >= ref.entry.hold && external.distance < ref.entry.clear) {
            occupied.add(ref.entry.road);
          }
        }
      }

      const waiting = queue.filter((index) => roadOf.has(index) && !holders.has(index));
      queue.length = 0;
      queue.push(...waiting);
      const pending = list.filter((approach) => !holders.has(approach.npc)).sort((first, second) => first.hold - second.hold || first.npc - second.npc);

      for (const approach of pending) {
        const speed = this._approachSpeed(approach.npc);

        if (speed === null) {
          continue;
        }

        const committed = approach.hold <= 0.05 || (speed * speed) / (2 * approach.hold) > releaseDecel;
        const otherHeld = [...occupied].some((road) => road !== approach.road);
        const place = queue.indexOf(approach.npc);
        const ahead = place < 0 ? queue : queue.slice(0, place);
        const otherQueued = ahead.some((index) => roadOf.get(index) !== approach.road);

        if (committed || (!otherHeld && !otherQueued)) {
          holders.add(approach.npc);
          occupied.add(approach.road);

          if (place >= 0) {
            queue.splice(place, 1);
          }

          continue;
        }

        if (approach.npc < 0) {
          this._externalByKey(approach.npc)?.deniedCrossings.add(crossing);
        } else {
          holds[approach.npc] = Math.min(holds[approach.npc] ?? Number.POSITIVE_INFINITY, approach.hold);
        }

        if (place < 0) {
          queue.push(approach.npc);
        }
      }
    });
  }

  private _addExternalApproaches(approaches: CrossingApproach[][]): void {
    for (const external of this._externals) {
      external.deniedCrossings.clear();

      if (!external.projected) {
        continue;
      }

      const window = Math.max(25, (external.speed * external.speed) / 4 + 15);
      const routeStart = external.lookRoute.indexOf(external.edgeIndex);
      const edges = routeStart < 0 ? [external.edgeIndex] : external.lookRoute.slice(routeStart);
      const seen = new Set<number>();
      let base = -external.distance;

      for (const edgeIndex of edges) {
        const edge = this._network.edges[edgeIndex];

        if (!edge || base > gateLookMetres) {
          break;
        }

        for (const ref of this._crossingsByEdge.get(edgeIndex) ?? []) {
          const hold = base + ref.entry.hold;
          const clear = base + ref.entry.clear;

          if (seen.has(ref.crossing) || clear <= 0) {
            continue;
          }

          seen.add(ref.crossing);

          if (hold <= window) {
            approaches[ref.crossing]?.push({ npc: external.key, road: ref.entry.road, hold, clear });
          }
        }

        base += edge.length;
      }
    }
  }

  private _approachSpeed(key: number): number | null {
    if (key < 0) {
      return this._externalByKey(key)?.speed ?? null;
    }

    return this._npcs[key]?.speed ?? null;
  }

  private _externalByKey(key: number): TrackedExternal | undefined {
    return this._externals.find((external) => external.key === key);
  }

  private _considerCrossing(
    result: LookAheadResult,
    edge: EdgeGeometry,
    matched: TrackedExternal,
    fromDistance: number,
    travelled: number,
    horizon: number,
    body: VehicleBody,
  ): void {
    if (matched.deniedCrossings.size === 0) {
      return;
    }

    for (const ref of this._crossingsByEdge.get(edge.index) ?? []) {
      if (!matched.deniedCrossings.has(ref.crossing)) {
        continue;
      }

      const along = travelled + ref.entry.hold + frontReachOf(body) - fromDistance;

      if (along >= -0.25 && along <= horizon) {
        result.stopReason = 'yield';
        result.stopLineDistance = Math.max(0, along);

        return;
      }
    }
  }

  private _holdBeyond(index: number, npc: NpcVehicle, gate: Gate): number {
    const next = this._gateFor(npc, gate.edge);

    if (!next || next.holdDist > gateLookMetres) {
      return Number.POSITIVE_INFINITY;
    }

    return this._permitted(index, npc, next) ? Number.POSITIVE_INFINITY : next.holdDist;
  }

  private _shouldStopOnYellow(speed: number, holdDist: number, edgeIndex: number): boolean {
    if (holdDist <= 0.02) {
      return speed < 1 && holdDist > -0.05;
    }

    if ((speed * speed) / (2 * holdDist) <= yellowStopDecel) {
      return true;
    }

    return holdDist / Math.max(speed, 0.1) > this._secondsUntilRed(edgeIndex) - 0.2;
  }

  private _secondsUntilRed(edgeIndex: number): number {
    const control = this._signals.controls[edgeIndex];
    const edge = this._network.edges[edgeIndex];
    const intersection = edge ? this._signals.intersections[edge.toIndex] : undefined;
    const clock = intersection ? this._signals.clocks[intersection.clockIndex] : undefined;

    if (!control || !clock) {
      return Number.POSITIVE_INFINITY;
    }

    for (let ahead = 0; ahead <= clock.yellow + 0.05; ahead += 0.05) {
      if (phaseAt(clock, control.phaseGroup, this._time + ahead) === 'red') {
        return ahead;
      }
    }

    return Number.POSITIVE_INFINITY;
  }

  private _junctionClear(nodeIndex: number, path: DrivenPath): boolean {
    const node = this._network.nodes[nodeIndex];

    if (!node) {
      return false;
    }

    const radius = (this._junctions.boxRadius[nodeIndex] ?? 0) + junctionWatchMetres;
    const approaching = (x: number, y: number, heading: number, speed: number): boolean => {
      const distance = Math.hypot(x - node.x, y - node.y);

      if (distance > radius) {
        return false;
      }

      const inBox = distance <= (this._junctions.boxRadius[nodeIndex] ?? 0);

      return inBox || (speed > stoppedSpeedMps && (node.x - x) * Math.cos(heading) + (node.y - y) * Math.sin(heading) > 0);
    };

    if (this._npcs.some((npc) => approaching(npc.x, npc.y, npc.heading, npc.speed))) {
      return false;
    }

    return this._externals.every((external) => Math.hypot(external.x - path.x, external.y - path.y) < 1 || !approaching(external.x, external.y, external.heading, external.speed));
  }

  private _nodeControlled(nodeIndex: number): boolean {
    const node = this._network.nodes[nodeIndex];

    return node !== undefined && node.incoming.some((edgeIndex) => {
      const kind = this._signals.controls[edgeIndex]?.kind;

      return kind === 'signals' || kind === 'stop' || kind === 'yield';
    });
  }

  private _entryHoldApplies(edgeIndex: number): boolean {
    const edge = this._network.edges[edgeIndex];

    return (
      edge !== undefined &&
      this._junctions.waitOverlap[edgeIndex] === true &&
      this._signals.controls[edgeIndex]?.kind === 'signals' &&
      !this._junctions.reserve[edge.fromIndex]
    );
  }

  private _entryOpen(edgeIndex: number, lineDistance: number, speed: number): boolean {
    const need = Math.max(0, lineDistance) / Math.max(speed, entryCreepSpeedMps) + entrySlackSeconds;

    return this._greenRemaining(edgeIndex, Math.min(need, entryScanLimitSeconds)) >= Math.min(need, entryScanLimitSeconds);
  }

  private _greenRemaining(edgeIndex: number, limit: number): number {
    const control = this._signals.controls[edgeIndex];
    const edge = this._network.edges[edgeIndex];
    const intersection = edge ? this._signals.intersections[edge.toIndex] : undefined;
    const clock = intersection ? this._signals.clocks[intersection.clockIndex] : undefined;

    if (!control || !clock) {
      return 0;
    }

    for (let ahead = 0; ahead <= limit; ahead += signalScanSeconds) {
      if (phaseAt(clock, control.phaseGroup, this._time + ahead) !== 'green') {
        return ahead;
      }
    }

    return limit;
  }

  private _blocksStoppedExternal(index: number, npc: NpcVehicle): boolean {
    const gate = this._gates[index];

    if (npc.speed >= stoppedSpeedMps || !gate || gate.kind !== 'signals' || gate.entry || Math.abs(gate.lineDist) > atLineMetres || this._signalPhase(gate.edge) === 'green') {
      return false;
    }

    return this._externals.some(
      (external) =>
        external.leadNpc === index &&
        this._time - external.leadNpcTime <= leadMemorySeconds &&
        external.speed < stoppedSpeedMps &&
        Math.abs(wrapAngle(external.heading - npc.heading)) > crossingHeadingRadians &&
        !this._waitsForNarrowRoadFrom(external, npc.edgeIndex) &&
        this._boxesStoppedAt(external).some((nodeIndex) => this._nearBlockedBox(npc, nodeIndex)),
    );
  }

  private _boxesStoppedAt(external: TrackedExternal): number[] {
    const first = this._network.edges[external.lookRoute[0] ?? -1];
    const gapTo = (nodeIndex: number): number => this._boxGap(external.cx, external.cy, external.heading, external.length / 2, external.width / 2, nodeIndex);
    const boxes: number[] = [];

    if (first && this._junctions.reserve[first.fromIndex] && gapTo(first.fromIndex) <= stoppedAtBoxMetres) {
      boxes.push(first.fromIndex);
    }

    for (const edgeIndex of external.lookRoute) {
      const edge = this._network.edges[edgeIndex];

      if (!edge) {
        break;
      }

      if (!this._junctions.reserve[edge.toIndex]) {
        continue;
      }

      if (gapTo(edge.toIndex) > stoppedAtBoxMetres) {
        break;
      }

      boxes.push(edge.toIndex);
    }

    return boxes;
  }

  private _nearBlockedBox(npc: NpcVehicle, nodeIndex: number): boolean {
    const cx = npc.x + Math.cos(npc.heading) * centreOffsetMetres;
    const cy = npc.y + Math.sin(npc.heading) * centreOffsetMetres;

    return this._boxGap(cx, cy, npc.heading, bodyHalfLengthMetres, bodyHalfWidthMetres, nodeIndex) <= redLineBoxReachMetres;
  }

  private _boxGap(cx: number, cy: number, heading: number, halfLength: number, halfWidth: number, nodeIndex: number): number {
    const node = this._network.nodes[nodeIndex];

    if (!node) {
      return Number.POSITIVE_INFINITY;
    }

    const dx = node.x - cx;
    const dy = node.y - cy;
    const along = dx * Math.cos(heading) + dy * Math.sin(heading);
    const across = -dx * Math.sin(heading) + dy * Math.cos(heading);
    const outside = Math.hypot(Math.max(0, Math.abs(along) - halfLength), Math.max(0, Math.abs(across) - halfWidth));

    return outside - (this._junctions.boxRadius[nodeIndex] ?? 0);
  }

  private _permitted(index: number, npc: NpcVehicle, gate: Gate): boolean {
    if (gate.holdDist < -0.05) {
      return true;
    }

    if (gate.kind === 'signals') {
      const phase = this._signalPhase(gate.edge);

      if (phase === 'red') {
        return false;
      }

      if (phase === 'yellow' && this._shouldStopOnYellow(npc.speed, gate.holdDist, gate.edge)) {
        return false;
      }
    }

    if (gate.kind === 'stop' && npc.stopSatisfiedNode !== gate.node) {
      return false;
    }

    if (gate.entry && !this._entryOpen(gate.edge, gate.lineDist, npc.speed)) {
      return false;
    }

    const move = this._junctions.movements[gate.move];

    if (!move) {
      return false;
    }

    if (!this._boxClear(index, gate.node, move, npc.distance, npc.edgeIndex)) {
      return false;
    }

    if (this._threatened(index, gate, move)) {
      return false;
    }

    if (!this._exitHasRoom(npc, move, gate)) {
      return false;
    }

    return this._chainClear(move, Math.max(0, gate.lineDist) + move.span, npc.speed);
  }

  private _chainClear(move: Movement, distanceToExit: number, speed: number): boolean {
    const exit = this._network.edges[move.toEdge];

    if (!exit || !this._junctions.reserve[exit.toIndex]) {
      return true;
    }

    const control = this._signals.controls[exit.index];
    const startZone = this._junctions.startZone[exit.index] ?? 0;

    if (!control || control.rearStopLimit >= startZone + exitClearMetres) {
      return true;
    }

    if (control.kind === 'signals' && this._signalPhase(exit.index) !== 'green') {
      return false;
    }

    if (control.kind === 'signals' && this._junctions.waitOverlap[exit.index] === true && !this._entryOpen(exit.index, distanceToExit + control.rearStopLimit - move.toZone, speed)) {
      return false;
    }

    const wait = this._poseAt(exit.index, move.toLane, control.rearStopLimit, move.id, -1);
    const cx = wait.x + Math.cos(wait.heading) * centreOffsetMetres;
    const cy = wait.y + Math.sin(wait.heading) * centreOffsetMetres;

    for (const otherMove of this._entryMove[exit.toIndex] ?? []) {
      const theirs = this._junctions.movements[otherMove];

      if (theirs && sweepNear(theirs, cx, cy, stationaryFootprint)) {
        return false;
      }
    }

    return true;
  }

  private _boxClear(index: number, nodeIndex: number, move: Movement, ourDistance: number, ourEdge: number): boolean {
    const npcs = this._entryNpc[nodeIndex] ?? [];
    const moves = this._entryMove[nodeIndex] ?? [];

    for (let entry = 0; entry < npcs.length; entry += 1) {
      if (npcs[entry] === index) {
        continue;
      }

      if (this._entryConflicts(move, npcs[entry] ?? -1, moves[entry] ?? -1)) {
        return false;
      }
    }

    for (const externalIndex of this._entryExternals[nodeIndex] ?? []) {
      const external = this._externals[externalIndex];

      if (external && this._externalConflicts(external, nodeIndex, move, ourDistance, ourEdge)) {
        this._gateBlockedByExternal[index] = true;

        return false;
      }
    }

    for (const otherIndex of this._approachers[nodeIndex] ?? []) {
      const other = this._npcs[otherIndex];
      const theirs = this._gates[otherIndex];

      if (
        otherIndex === index ||
        !other ||
        !theirs ||
        theirs.node !== nodeIndex ||
        theirs.holdDist > 15 ||
        theirs.entry ||
        other.claimMove === theirs.move ||
        (theirs.edge === move.fromEdge && theirs.lane === move.fromLane)
      ) {
        continue;
      }

      const control = this._signals.controls[theirs.edge];
      const inMove =
        theirs.edge === other.edgeIndex ? other.inMove : (other.route.find((step) => step.edge === theirs.edge)?.move ?? -1);
      const spot = this._poseAt(theirs.edge, theirs.lane, control?.rearStopLimit ?? 0, inMove, -1);
      const cx = spot.x + Math.cos(spot.heading) * centreOffsetMetres;
      const cy = spot.y + Math.sin(spot.heading) * centreOffsetMetres;

      if (sweepNear(move, cx, cy, stationaryFootprint)) {
        return false;
      }
    }

    return true;
  }

  private _entryConflicts(move: Movement, otherIndex: number, otherMove: number): boolean {
    const other = this._npcs[otherIndex];
    const theirs = this._junctions.movements[otherMove];

    if (!other || !theirs) {
      return false;
    }

    if (other.edgeIndex === theirs.toEdge && (other.distance >= theirs.toZone || other.speed < 0.3)) {
      return sweepNear(
        move,
        other.x + Math.cos(other.heading) * centreOffsetMetres,
        other.y + Math.sin(other.heading) * centreOffsetMetres,
        stationaryFootprint,
      );
    }

    return movementsConflict(this._junctions, move.id, otherMove);
  }

  private _externalConflicts(external: TrackedExternal, nodeIndex: number, move: Movement, ourDistance: number, ourEdge: number): boolean {
    if (
      external.projected &&
      external.edgeIndex === ourEdge &&
      external.edgeIndex === move.fromEdge &&
      external.laneIndex === move.fromLane &&
      external.distance > ourDistance
    ) {
      return false;
    }

    if (external.speed <= 0.3) {
      return sweepNear(move, external.cx, external.cy, stationaryFootprint);
    }

    for (let horizon = 0; horizon <= 3; horizon += 1) {
      const reach = Math.min(external.speed * horizon, 30);

      if (
        sweepNear(move, external.cx + Math.cos(external.heading) * reach, external.cy + Math.sin(external.heading) * reach, conflictMetres)
      ) {
        return true;
      }
    }

    const edge = external.projected ? this._network.edges[external.edgeIndex] : undefined;

    if (edge && edge.toIndex === nodeIndex) {
      for (const candidateId of this._junctions.movementsByNode[nodeIndex] ?? []) {
        const candidate = this._junctions.movements[candidateId];

        if (candidate && candidate.fromEdge === edge.index && !candidate.reversing && movementsConflict(this._junctions, move.id, candidateId)) {
          return true;
        }
      }
    }

    return false;
  }

  private _threatened(index: number, gate: Gate, move: Movement): boolean {
    for (const otherIndex of this._approachers[gate.node] ?? []) {
      if (otherIndex === index) {
        continue;
      }

      const other = this._npcs[otherIndex];
      const theirs = this._gates[otherIndex];

      if (!other || !theirs || other.claimMove === theirs.move) {
        continue;
      }

      if (theirs.edge === gate.edge && theirs.lane === gate.lane) {
        continue;
      }

      if (!(theirs.level > gate.level || (theirs.level === gate.level && theirs.high && !gate.high))) {
        continue;
      }

      if (this._obligedToStop(other, theirs) || !inThreatWindow(theirs.holdDist, other.speed)) {
        continue;
      }

      if (movementsConflict(this._junctions, move.id, theirs.move)) {
        return true;
      }
    }

    const npc = this._npcs[index];

    for (const external of this._externals) {
      if (npc && this._queuedBehind(external, gate.edge, npc.distance)) {
        continue;
      }

      if (this._externalThreat(external, gate.node, gate.level, gate.high, move)) {
        this._gateBlockedByExternal[index] = true;

        return true;
      }
    }

    return false;
  }

  private _queuedBehind(external: TrackedExternal, edgeIndex: number, distance: number): boolean {
    return external.projected && external.edgeIndex === edgeIndex && external.distance < distance && external.speed < stoppedSpeedMps;
  }

  private _externalThreat(external: TrackedExternal, nodeIndex: number, ourLevel: number, ourHigh: boolean, move: Movement): boolean {
    const edge = external.projected ? this._network.edges[external.edgeIndex] : undefined;
    const control = edge ? this._signals.controls[edge.index] : undefined;

    if (!edge || !control || edge.toIndex !== nodeIndex || !Number.isFinite(control.rearStopLimit)) {
      return false;
    }

    const holdDist = control.rearStopLimit - external.distance;

    if (holdDist < -external.frontReach) {
      return false;
    }

    let level = levelOf(control.kind);
    const speed = external.speed;

    if (control.kind === 'signals') {
      const phase = this._signalPhase(edge.index);

      if (phase === 'red') {
        level = speed > 2 && holdDist < (speed * speed) / 10 ? 3 : -1;
      }
    } else if (control.kind === 'stop' && speed > 3 && holdDist < 8 && !external.satisfiedNodes.has(nodeIndex)) {
      level = 3;
    }

    if (level < 0 || !(level > ourLevel || (level === ourLevel && !ourHigh))) {
      return false;
    }

    if (this._waitsForNarrowRoadFrom(external, move.fromEdge)) {
      return false;
    }

    if (!inThreatWindow(Math.max(0, holdDist), speed)) {
      return false;
    }

    for (const candidateId of this._junctions.movementsByNode[nodeIndex] ?? []) {
      const candidate = this._junctions.movements[candidateId];

      if (candidate && candidate.fromEdge === edge.index && !candidate.reversing && movementsConflict(this._junctions, move.id, candidateId)) {
        return true;
      }
    }

    return false;
  }

  private _obligedToStop(npc: NpcVehicle, gate: Gate): boolean {
    if (gate.holdDist < -0.05) {
      return false;
    }

    if (gate.kind === 'signals') {
      const phase = this._signalPhase(gate.edge);

      if (phase === 'red') {
        return gate.holdDist > 0.3 ? (npc.speed * npc.speed) / (2 * gate.holdDist) <= idmMaxBrake : npc.speed < 1;
      }

      if (phase === 'yellow') {
        return this._shouldStopOnYellow(npc.speed, gate.holdDist, gate.edge);
      }

      return false;
    }

    return gate.kind === 'stop' && npc.stopSatisfiedNode !== gate.node;
  }

  private _exitHasRoom(npc: NpcVehicle, move: Movement, gate: Gate): boolean {
    const need = (this._junctions.startZone[move.toEdge] ?? 0) + exitClearMetres + vehicleLengthMetres + 1;
    let base = 0;
    let edgeIndex = move.toEdge;
    let lane = move.toLane;
    const routeIndex = npc.route.findIndex((step) => step.move === gate.move);

    for (let hop = 0; hop < 3; hop += 1) {
      const edge = this._network.edges[edgeIndex];

      if (!edge) {
        return true;
      }

      const first = this._firstOnLane(edgeIndex, lane, -1, npc.id);

      if (first) {
        return base + first.distance >= need || first.speed > exitRoomSpeedMps;
      }

      base += edge.length;

      if (base >= need) {
        return true;
      }

      const next = npc.route[routeIndex + 1 + hop];

      if (!next) {
        return true;
      }

      edgeIndex = next.edge;
      lane = next.lane;
    }

    return true;
  }

  private _firstOnLane(edgeIndex: number, lane: number, after: number, ignoreId: number, viewer?: NpcVehicle): Obstacle | null {
    let best: Obstacle | null = null;

    for (const otherIndex of this._buckets[edgeIndex * laneStride + lane] ?? []) {
      const other = this._npcs[otherIndex];

      if (other && other.id !== ignoreId && other.distance > after + 0.01) {
        best = { distance: other.distance, speed: other.speed, external: false };
        break;
      }
    }

    for (const external of this._externals) {
      if (
        external.projected &&
        external.edgeIndex === edgeIndex &&
        external.laneIndex === lane &&
        external.distance > after + 0.01 &&
        (!best || external.distance < best.distance) &&
        (!viewer || isAheadOf(viewer, external.cx, external.cy))
      ) {
        best = { distance: external.distance, speed: external.speed, external: true };
      }
    }

    return best;
  }

  private _dropClaim(index: number, npc: NpcVehicle): void {
    if (npc.claimNode < 0) {
      return;
    }

    const npcs = this._entryNpc[npc.claimNode];
    const moves = this._entryMove[npc.claimNode];

    if (npcs && moves) {
      for (let entry = npcs.length - 1; entry >= 0; entry -= 1) {
        if (npcs[entry] === index && moves[entry] === npc.claimMove) {
          npcs.splice(entry, 1);
          moves.splice(entry, 1);
        }
      }
    }

    npc.claimNode = -1;
    npc.claimMove = -1;
  }

  private _plan(
    index: number,
    npc: NpcVehicle,
    hold: number,
    candidates: readonly Candidate[],
    dt: number,
    nextSpeed: Float64Array,
    advance: Float64Array,
  ): void {
    const edge = this._network.edges[npc.edgeIndex];

    if (!edge) {
      return;
    }

    const speed = npc.speed;
    const segments = this._segments(npc);
    let desired = edge.desiredSpeedMps;
    let acceleration = idmAcceleration(speed, desired, freeGapMetres, speed);
    let cap = Number.POSITIVE_INFINITY;

    for (const segment of segments) {
      if (segment.base > leaderLookMetres) {
        break;
      }

      const segmentEdge = this._network.edges[segment.edge];
      const move = this._junctions.movements[segment.outMove];

      if (!segmentEdge) {
        break;
      }

      if (segment.base > 0) {
        acceleration = Math.min(acceleration, approachAcceleration(speed, segmentEdge.desiredSpeedMps, segment.base));
      }

      if (move) {
        const turnSpeed = turnSpeedFor(move.turn);

        if (turnSpeed < Number.POSITIVE_INFINITY) {
          const zoneStart = segment.base + segmentEdge.length - move.fromZone;

          if (zoneStart <= 0) {
            desired = Math.min(desired, turnSpeed);
            acceleration = Math.min(acceleration, idmAcceleration(speed, desired, freeGapMetres, speed));
          } else {
            acceleration = Math.min(acceleration, approachAcceleration(speed, turnSpeed, zoneStart));
          }
        }
      }
    }

    const inMove = this._junctions.movements[npc.inMove];

    if (inMove && npc.distance < inMove.toZone) {
      const turnSpeed = turnSpeedFor(inMove.turn);

      if (turnSpeed < desired) {
        desired = turnSpeed;
        acceleration = Math.min(acceleration, idmAcceleration(speed, desired, freeGapMetres, speed));
      }
    }

    const leader = this._leaderAlong(npc, segments);
    const obstacle = this._corridor(index, npc, segments, candidates);
    const narrowHold = this._externalOnNarrowRoadAhead(npc, segments);
    const narrowHolding = Number.isFinite(narrowHold);
    this._waitingOnExternal[index] =
      (leader !== null && leader.external && leader.distance < waitingOnExternalMetres) ||
      (obstacle !== null && obstacle.external && obstacle.distance < waitingOnExternalMetres) ||
      (Number.isFinite(hold) && this._gateBlockedByExternal[index] === true) ||
      (narrowHolding && narrowHold <= hold + 0.05);

    if (leader) {
      acceleration = Math.min(acceleration, idmAcceleration(speed, desired, leader.distance - vehicleLengthMetres, leader.speed));
      cap = Math.min(cap, leader.distance - minimumRearAxleGapMetres);
    }

    if (narrowHolding && this._narrowHeld[index] !== true) {
      this._narrowRoadHoldCount += 1;
    }

    this._narrowHeld[index] = narrowHolding;

    if (narrowHold < hold) {
      hold = narrowHold;
    }

    if (Number.isFinite(hold) && hold >= -0.05) {
      acceleration = Math.min(acceleration, stopAcceleration(speed, hold, dt));
      cap = Math.min(cap, Math.max(0, hold));
    }

    if (obstacle) {
      acceleration = Math.min(acceleration, idmAcceleration(speed, desired, obstacle.distance - 1, obstacle.speed));
      cap = Math.min(cap, obstacle.distance - 0.3);
    }

    acceleration = Math.max(-idmMaxBrake, Math.min(idmMaxAcceleration, acceleration));
    let newSpeed = Math.max(0, speed + acceleration * dt);
    let moved = ((speed + newSpeed) / 2) * dt;
    const allowed = Math.max(0, cap);

    if (moved > allowed) {
      moved = allowed;
      newSpeed = Math.max(0, Math.min(newSpeed, (2 * moved) / dt - speed));
    }

    if ((speed - newSpeed) / dt > emergencyDecel) {
      this._emergencyBrakeCount += 1;
    }

    nextSpeed[index] = newSpeed;
    advance[index] = moved;
  }

  private _leaderAlong(npc: NpcVehicle, segments: readonly Segment[]): Obstacle | null {
    for (let index = 0; index < segments.length; index += 1) {
      const segment = segments[index];

      if (!segment || segment.base > leaderLookMetres) {
        return null;
      }

      const first = this._firstOnLane(segment.edge, segment.lane, index === 0 ? npc.distance : -1, npc.id, index === 0 ? npc : undefined);

      if (first) {
        return { distance: segment.base + first.distance, speed: first.speed, external: first.external };
      }
    }

    return null;
  }

  private _corridorCandidates(): Candidate[] {
    const candidates: Candidate[] = [];

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];
      const edge = npc ? this._network.edges[npc.edgeIndex] : undefined;

      if (!npc || !edge) {
        continue;
      }

      const endZone = this._junctions.endZone[edge.index] ?? 0;
      const startZone = this._junctions.startZone[edge.index] ?? 0;

      const nearCrossing = this._junctions.crossings.some((point) => Math.abs(point.x - npc.x) < 20 && Math.abs(point.y - npc.y) < 20);

      if (nearCrossing || (endZone > 0 && npc.distance >= edge.length - endZone - 4.5) || (startZone > 0 && npc.distance <= startZone + 3)) {
        candidates.push({
          npc: index,
          x: npc.x + Math.cos(npc.heading) * centreOffsetMetres,
          y: npc.y + Math.sin(npc.heading) * centreOffsetMetres,
          heading: npc.heading,
          speed: npc.speed,
        });
      }
    }

    const lead = Math.min(1.5, this._stepRemaining + 0.5);

    for (const external of this._externals) {
      const reaches = external.speed > 0.3 ? [0, lead / 2, lead] : [0];

      for (const seconds of reaches) {
        const reach = external.speed * seconds;
        candidates.push({
          npc: -1,
          x: external.cx + Math.cos(external.heading) * reach,
          y: external.cy + Math.sin(external.heading) * reach,
          heading: external.heading,
          speed: external.speed,
        });
      }
    }

    return candidates;
  }

  private _corridor(index: number, npc: NpcVehicle, segments: readonly Segment[], candidates: readonly Candidate[]): Obstacle | null {
    const speed = npc.speed;
    const length = Math.min(75, Math.max(12, 8 + speed * 1.5 + (speed * speed) / 4));
    const cx = npc.x + Math.cos(npc.heading) * centreOffsetMetres;
    const cy = npc.y + Math.sin(npc.heading) * centreOffsetMetres;
    const near: Candidate[] = [];
    const forwardX = Math.cos(npc.heading);
    const forwardY = Math.sin(npc.heading);

    for (const candidate of candidates) {
      if (candidate.npc === index) {
        continue;
      }

      const dx = candidate.x - cx;
      const dy = candidate.y - cy;

      if (dx * dx + dy * dy > (length + 4) * (length + 4)) {
        continue;
      }

      const ahead = dx * forwardX + dy * forwardY;

      if (ahead < (candidate.npc >= 0 ? 0.5 : -2)) {
        continue;
      }

      near.push(candidate);
    }

    if (near.length === 0) {
      return null;
    }

    const limit = corridorRadius * corridorRadius;
    const oncomingLimit = oncomingPassMetres * oncomingPassMetres;
    let segmentIndex = 0;

    for (let along = 0; along <= length; along += corridorStepMetres) {
      while (segmentIndex + 1 < segments.length && along >= (segments[segmentIndex + 1]?.base ?? Number.POSITIVE_INFINITY)) {
        segmentIndex += 1;
      }

      const segment = segments[segmentIndex];

      if (!segment) {
        return null;
      }

      const edge = this._network.edges[segment.edge];

      if (!edge) {
        return null;
      }

      const local = along - segment.base;

      if (local > edge.length && segmentIndex === segments.length - 1) {
        return null;
      }

      const pose = this._poseAt(segment.edge, segment.lane, local, segment.inMove, segment.outMove);
      const px = pose.x + Math.cos(pose.heading) * centreOffsetMetres;
      const py = pose.y + Math.sin(pose.heading) * centreOffsetMetres;

      for (const candidate of near) {
        const dx = candidate.x - px;
        const dy = candidate.y - py;
        const relative = wrapAngle(candidate.heading - pose.heading);
        const radiusSquared = candidate.npc < 0 && Math.abs(relative) > oncomingHeadingRadians ? oncomingLimit : limit;

        if (dx * dx + dy * dy < radiusSquared) {
          return { distance: along, speed: Math.max(0, candidate.speed * Math.cos(relative)), external: candidate.npc < 0 };
        }
      }
    }

    return null;
  }

  private _apply(npc: NpcVehicle, speed: number, moved: number): void {
    const startEdge = npc.edgeIndex;
    const startDistance = npc.distance;
    npc.speed = speed;
    npc.distance += moved;
    this._noteRedEntry(npc, startEdge, startDistance);
    this._commitClaim(npc);

    for (let guard = 0; guard < 8; guard += 1) {
      const edge = this._network.edges[npc.edgeIndex];

      if (!edge || npc.distance < edge.length) {
        break;
      }

      const next = npc.route.shift();

      if (!next) {
        this._deadEndRespawnCount += 1;
        this._respawn(npc);

        return;
      }

      const move = this._junctions.movements[next.move];

      if (move && this._junctions.reserve[move.nodeIndex] && !npc.occupancies.some((occupancy) => occupancy.move === move.id)) {
        npc.occupancies.push({ node: move.nodeIndex, move: move.id, exitEdge: move.toEdge });
      }

      if (npc.claimMove === next.move) {
        npc.claimNode = -1;
        npc.claimMove = -1;
      }

      npc.distance -= edge.length;
      npc.edgeIndex = next.edge;
      npc.laneIndex = next.lane;
      npc.inMove = next.move;
      npc.stopDwell = 0;
      npc.stopSatisfiedNode = -1;
      extendRoute(this._network, this._junctions, npc, this._rng);
      this._commitClaim(npc);
    }

    extendRoute(this._network, this._junctions, npc, this._rng);
    npc.occupancies = npc.occupancies.filter((occupancy) => {
      const move = this._junctions.movements[occupancy.move];

      if (!move) {
        return false;
      }

      if (npc.edgeIndex === move.fromEdge) {
        return true;
      }

      if (npc.edgeIndex === occupancy.exitEdge) {
        return npc.distance < (this._junctions.startZone[occupancy.exitEdge] ?? 0) + exitClearMetres;
      }

      return false;
    });
  }

  private _commitClaim(npc: NpcVehicle): void {
    const move = this._junctions.movements[npc.claimMove];

    if (!move || move.fromEdge !== npc.edgeIndex) {
      return;
    }

    const control = this._signals.controls[npc.edgeIndex];

    if (control && npc.distance >= control.rearStopLimit - 0.01) {
      npc.occupancies.push({ node: move.nodeIndex, move: move.id, exitEdge: move.toEdge });
      npc.claimNode = -1;
      npc.claimMove = -1;
    }
  }

  private _noteRedEntry(npc: NpcVehicle, previousEdge: number, previousDistance: number): void {
    const control = this._signals.controls[previousEdge];

    if (!control || control.kind !== 'signals' || this._signalPhase(previousEdge) !== 'red') {
      return;
    }

    const line = control.rearStopLimit;

    if (previousDistance < line - 0.02 && (npc.edgeIndex !== previousEdge || npc.distance > line + 0.02)) {
      this._redLightEntryCount += 1;
    }
  }

  private _updateTimers(dt: number, holds: readonly number[]): void {
    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];

      if (!npc) {
        continue;
      }

      const edge = this._network.edges[npc.edgeIndex];
      const control = this._signals.controls[npc.edgeIndex];

      if (edge && control && control.kind === 'stop' && npc.stopSatisfiedNode !== edge.toIndex) {
        const nearLine =
          npc.speed < stoppedSpeedMps && npc.distance >= control.rearStopLimit - 1.4 && npc.distance <= control.stopDistance + 0.05;
        npc.stopDwell = nearLine ? npc.stopDwell + dt : 0;

        if (npc.stopDwell >= stopDwellSeconds) {
          npc.stopSatisfiedNode = edge.toIndex;
        }
      }

      if (npc.speed < 0.35 && Number.isFinite(holds[index] ?? Number.POSITIVE_INFINITY)) {
        npc.waitTime += dt;
      } else if (npc.speed > 1.2) {
        npc.waitTime = 0;
      }

      npc.stuckTime = npc.speed < stoppedSpeedMps ? npc.stuckTime + dt : 0;
      const deadlocked = this._mutualWaitWithExternal(index, npc);
      this._externalDeadlockSeconds[index] = deadlocked ? (this._externalDeadlockSeconds[index] ?? 0) + dt : 0;
      this._redLineBlockSeconds[index] = this._blocksStoppedExternal(index, npc) ? (this._redLineBlockSeconds[index] ?? 0) + dt : 0;
      const blockedTooLong = (this._redLineBlockSeconds[index] ?? 0) >= redLineBlockSeconds;

      if (npc.stuckTime >= stuckTimeoutSeconds || (this._externalDeadlockSeconds[index] ?? 0) >= externalDeadlockSeconds || blockedTooLong) {
        this._stuckRespawnCount += 1;

        if (blockedTooLong) {
          this._redLineBlockRespawnCount += 1;
        } else if (npc.stuckTime < stuckTimeoutSeconds) {
          this._externalDeadlockRespawnCount += 1;
        }

        this._externalDeadlockSeconds[index] = 0;
        this._redLineBlockSeconds[index] = 0;
        this._respawn(npc);
      }
    }
  }

  private _mutualWaitWithExternal(index: number, npc: NpcVehicle): boolean {
    if (npc.speed >= stoppedSpeedMps || this._waitingOnExternal[index] !== true) {
      return false;
    }

    return this._externals.some(
      (external) => external.leadNpc === index && this._time - external.leadNpcTime <= leadMemorySeconds && external.speed < stoppedSpeedMps,
    );
  }

  private _respawn(npc: NpcVehicle): void {
    if (this._slots.length === 0) {
      return;
    }

    let chosen: SpawnSlot | undefined;

    for (let attempt = 0; attempt < 32; attempt += 1) {
      const slot = this._slots[Math.floor(this._rng() * this._slots.length)];

      if (slot && this._slotIsClear(slot, npc.id)) {
        chosen = slot;
        break;
      }
    }

    if (!chosen) {
      npc.stuckTime = 0;

      return;
    }

    const fresh = createNpc(this._network, this._junctions, chosen, npc.id, this._rng);
    const index = this._npcs.indexOf(npc);
    this._dropClaim(index, npc);
    Object.assign(npc, { ...fresh, bodyType: npc.bodyType, colorIndex: npc.colorIndex });
    this._writePose(npc);
  }

  private _slotIsClear(slot: SpawnSlot, ignoreId: number, besideExternals = false): boolean {
    const edge = this._network.edges[slot.edgeIndex];
    const pose = edge ? poseOnLane(edge, slot.distance, slot.laneIndex) : undefined;

    for (const other of this._npcs) {
      if (other.id === ignoreId) {
        continue;
      }

      if (other.edgeIndex === slot.edgeIndex && other.laneIndex === slot.laneIndex && Math.abs(other.distance - slot.distance) < 15) {
        return false;
      }

      if (pose && Math.hypot(other.x - pose.x, other.y - pose.y) < 8) {
        return false;
      }
    }

    return besideExternals ? this._clearOfExternalBodies(pose) : this._farFromExternals(slot);
  }

  private _clearOfExternalBodies(pose: LanePoint | undefined): boolean {
    if (!pose) {
      return false;
    }

    const cx = pose.x + Math.cos(pose.heading) * centreOffsetMetres;
    const cy = pose.y + Math.sin(pose.heading) * centreOffsetMetres;

    return this._externals.every(
      (external) => boxGap(external.cx, external.cy, external.heading, external.length / 2, external.width / 2, cx, cy, pose.heading, bodyHalfLengthMetres, bodyHalfWidthMetres) > 0,
    );
  }

  private _farFromExternals(slot: SpawnSlot): boolean {
    if (this._externals.length === 0) {
      return true;
    }

    const edge = this._network.edges[slot.edgeIndex];

    if (!edge) {
      return false;
    }

    const pose = poseOnLane(edge, slot.distance, slot.laneIndex);

    return this._externals.every((external) => Math.hypot(external.x - pose.x, external.y - pose.y) >= spawnExternalClearance);
  }

  private _updateExternalDwell(dt: number): void {
    for (const track of this._externals) {
      const edge = track.projected ? this._network.edges[track.edgeIndex] : undefined;
      const control = edge ? this._signals.controls[edge.index] : undefined;

      const projectedNearLine =
        edge !== undefined &&
        control !== undefined &&
        control.kind === 'stop' &&
        Number.isFinite(control.rearStopLimit) &&
        track.distance >= control.rearStopLimit - 2 &&
        track.distance <= control.stopDistance + 0.5;
      const pending = track.pendingStop;
      const stopNode = projectedNearLine && edge ? edge.toIndex : pending && pending.lineAlong <= track.frontReach + stopSignReachMetres ? pending.node : -1;

      if (stopNode >= 0 && track.speed < stoppedSpeedMps) {
        if (track.dwellNode !== stopNode) {
          track.dwellNode = stopNode;
          track.dwellTime = 0;
        }

        track.dwellTime += dt;

        if (track.dwellTime >= stopDwellSeconds) {
          track.satisfiedNodes.add(stopNode);
        }
      } else if (track.speed >= stoppedSpeedMps) {
        track.dwellTime = 0;
      }

      for (const nodeIndex of [...track.satisfiedNodes]) {
        const node = this._network.nodes[nodeIndex];
        const stillThere = edge !== undefined && (edge.fromIndex === nodeIndex || edge.toIndex === nodeIndex);
        const leftJunction = edge !== undefined && edge.fromIndex === nodeIndex && track.distance > (this._junctions.startZone[edge.index] ?? 0) + exitClearMetres;

        if (!node || leftJunction || (!stillThere && Math.hypot(track.x - node.x, track.y - node.y) > 30)) {
          track.satisfiedNodes.delete(nodeIndex);
        }
      }
    }
  }

  private _syncExternals(external: readonly ExternalVehicle[]): void {
    const seen = new Set<string>();
    const next: TrackedExternal[] = [];

    for (const vehicle of external) {
      seen.add(vehicle.id);
      const track: TrackedExternal = this._externalById.get(vehicle.id) ?? {
        id: vehicle.id,
        x: vehicle.x,
        y: vehicle.y,
        heading: vehicle.heading,
        speed: vehicle.speed,
        length: vehicle.length,
        width: vehicle.width,
        centreAhead: centreOffsetMetres,
        frontReach: frontReachMetres,
        cx: vehicle.x,
        cy: vehicle.y,
        edgeIndex: -1,
        laneIndex: 0,
        distance: 0,
        projected: false,
        dwellNode: -1,
        dwellTime: 0,
        satisfiedNodes: new Set<number>(),
        key: this._nextExternalKey,
        lookRoute: [],
        deniedCrossings: new Set<number>(),
        routePlacement: null,
        pendingStop: null,
        leadNpc: -1,
        leadNpcTime: Number.NEGATIVE_INFINITY,
        narrowWaitEdge: -1,
        narrowWaitTime: Number.NEGATIVE_INFINITY,
      };

      if (track.key === this._nextExternalKey) {
        this._nextExternalKey -= 1;
      }

      track.x = vehicle.x;
      track.y = vehicle.y;
      track.heading = vehicle.heading;
      track.speed = Math.max(0, vehicle.speed);
      track.length = vehicle.length;
      track.width = vehicle.width;
      track.centreAhead = vehicle.centreAheadMeters ?? centreOffsetMetres;
      track.frontReach = track.centreAhead + vehicle.length / 2;
      track.cx = vehicle.x + Math.cos(vehicle.heading) * track.centreAhead;
      track.cy = vehicle.y + Math.sin(vehicle.heading) * track.centreAhead;
      track.routePlacement = vehicle.routePlacement ?? null;
      this._externalById.set(vehicle.id, track);
      next.push(track);
    }

    for (const id of [...this._externalById.keys()]) {
      if (!seen.has(id)) {
        this._externalById.delete(id);
      }
    }

    this._externals = next;
  }

  private _projectExternals(): void {
    for (const track of this._externals) {
      const aligned = projectOntoNetwork(this._network, track.x, track.y, track.heading, true);
      const projection = aligned ?? projectOntoNetwork(this._network, track.x, track.y, track.heading, false);
      const edge = projection ? this._network.edges[projection.edgeIndex] : undefined;

      if (!projection || !edge) {
        this._placeOnRoute(track);
        continue;
      }

      track.projected = true;
      track.edgeIndex = edge.index;
      track.distance = projection.distance;
      track.laneIndex = nearestTravelLane(edge, projection.offset);
    }
  }

  private _placeOnRoute(track: TrackedExternal): void {
    const placement = track.routePlacement;
    const edge = placement ? this._edgeById(placement.edgeId) : undefined;

    if (!placement || !edge) {
      track.projected = false;

      return;
    }

    track.projected = true;
    track.edgeIndex = edge.index;
    track.distance = Math.min(Math.max(placement.distanceAlongEdge, 0), edge.length);
    track.laneIndex = nearestTravelLane(edge, placement.laneOffsetMeters);
  }

  private _rebuildBuckets(): void {
    for (const key of this._occupiedBuckets) {
      const bucket = this._buckets[key];

      if (bucket) {
        bucket.length = 0;
      }
    }

    this._occupiedBuckets = [];

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];

      if (!npc) {
        continue;
      }

      const key = npc.edgeIndex * laneStride + npc.laneIndex;
      const bucket = this._buckets[key];

      if (!bucket) {
        continue;
      }

      if (bucket.length === 0) {
        this._occupiedBuckets.push(key);
      }

      bucket.push(index);
    }

    for (const key of this._occupiedBuckets) {
      const bucket = this._buckets[key];

      if (bucket && bucket.length > 1) {
        bucket.sort((first, second) => {
          const delta = (this._npcs[first]?.distance ?? 0) - (this._npcs[second]?.distance ?? 0);

          return Math.abs(delta) > 1e-9 ? delta : first - second;
        });
      }
    }
  }

  private _touch(nodeIndex: number): void {
    if (this._nodeTouched[nodeIndex] === 0) {
      this._nodeTouched[nodeIndex] = 1;
      this._touchedNodes.push(nodeIndex);
    }
  }

  private _rebuildEntries(): void {
    for (const nodeIndex of this._touchedNodes) {
      this._nodeTouched[nodeIndex] = 0;
      this._entryNpc[nodeIndex] = [];
      this._entryMove[nodeIndex] = [];
    }

    this._touchedNodes = [];

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];

      if (!npc) {
        continue;
      }

      for (const occupancy of npc.occupancies) {
        this._entryNpc[occupancy.node]?.push(index);
        this._entryMove[occupancy.node]?.push(occupancy.move);
        this._touch(occupancy.node);
      }

      if (npc.claimNode >= 0) {
        this._entryNpc[npc.claimNode]?.push(index);
        this._entryMove[npc.claimNode]?.push(npc.claimMove);
        this._touch(npc.claimNode);
      }
    }

  }

  private _assignExternals(): void {
    for (const nodeIndex of this._externalNodes) {
      this._entryExternals[nodeIndex] = [];
    }

    this._externalNodes = [];

    for (let index = 0; index < this._externals.length; index += 1) {
      const external = this._externals[index];

      if (!external) {
        continue;
      }

      const reach = external.speed > 0.3 ? Math.min(external.speed * 1.5, 15) : 0;

      for (const node of this._network.nodes) {
        if (!this._junctions.reserve[node.index]) {
          continue;
        }

        const radius = (this._junctions.boxRadius[node.index] ?? 0) + 3 + reach;

        if (Math.abs(external.cx - node.x) > radius || Math.abs(external.cy - node.y) > radius) {
          continue;
        }

        if (Math.hypot(external.cx - node.x, external.cy - node.y) <= radius) {
          if ((this._entryExternals[node.index]?.length ?? 0) === 0) {
            this._externalNodes.push(node.index);
          }

          this._entryExternals[node.index]?.push(index);
        }
      }
    }
  }

  private _writePoses(): void {
    for (const npc of this._npcs) {
      this._writePose(npc);
    }
  }

  private _writePose(npc: NpcVehicle): void {
    const edge = this._network.edges[npc.edgeIndex];

    if (!edge) {
      return;
    }

    const pose = this._poseAt(npc.edgeIndex, npc.laneIndex, npc.distance, npc.inMove, npc.route[0]?.move ?? -1);
    npc.x = pose.x;
    npc.y = pose.y;
    npc.heading = pose.heading;
    npc.edgeId = edge.id;
    npc.distanceAlongEdge = npc.distance;
  }

  private _considerStop(
    result: LookAheadResult,
    edge: EdgeGeometry,
    lane: number,
    nextEdgeId: number | undefined,
    fromDistance: number,
    travelled: number,
    horizon: number,
    matched: TrackedExternal | undefined,
  ): void {
    const control = this._signals.controls[edge.index];

    if (!control || !Number.isFinite(control.stopDistance) || !this._junctions.reserve[edge.toIndex]) {
      return;
    }

    const along = travelled + (control.stopDistance - fromDistance);

    if (along < -0.25 || along > horizon) {
      return;
    }

    const nextIndex = nextEdgeId === undefined ? -1 : (this._network.edgeIndexById.get(nextEdgeId) ?? -1);
    const move = this._junctions.movements[findMovement(this._junctions, edge.index, lane, nextIndex)];
    const nodeIndex = edge.toIndex;
    let reason: StopReason | null = null;

    if (travelled > 0.02 && this._entryHoldApplies(edge.index) && !this._entryOpen(edge.index, along, matched?.speed ?? 0)) {
      result.stopReason = this._signalPhase(edge.index) === 'red' ? 'red' : 'yellow';
      result.stopLineDistance = Math.max(0, travelled);

      return;
    }

    if (control.kind === 'signals') {
      const phase = this._signalPhase(edge.index);

      if (phase === 'red') {
        reason = 'red';
      } else if (phase === 'yellow') {
        reason = 'yellow';
      }
    } else if (control.kind === 'stop' && !matched?.satisfiedNodes.has(nodeIndex)) {
      reason = 'stop-sign';

      if (matched) {
        matched.pendingStop = { node: nodeIndex, lineAlong: along };
      }
    }

    const block = reason ? 'none' : this._yieldBlock(nodeIndex, edge, move, levelOf(control.kind), matched);

    if (block !== 'none') {
      reason = 'yield';
      result.stopBlockersWaiting = block === 'stopped';
    }

    if (reason) {
      result.stopReason = reason;
      result.stopLineDistance = Math.max(0, along);
    }
  }

  private _yieldBlock(nodeIndex: number, edge: EdgeGeometry, move: Movement | undefined, level: number, matched: TrackedExternal | undefined): YieldBlock {
    const candidates = move ? [move] : (this._junctions.movementsByNode[nodeIndex] ?? [])
      .map((id) => this._junctions.movements[id])
      .filter((candidate): candidate is Movement => candidate !== undefined && candidate.fromEdge === edge.index && !candidate.reversing);
    const high = move ? move.turn === 'straight' || move.turn === 'right' : false;
    let block: YieldBlock = 'none';
    const note = (speed: number): boolean => {
      block = speed >= stoppedSpeedMps ? 'moving' : 'stopped';

      return block === 'moving';
    };

    for (const ours of candidates) {
      const moves = this._entryMove[nodeIndex] ?? [];
      const owners = this._entryNpc[nodeIndex] ?? [];

      for (let entry = 0; entry < moves.length; entry += 1) {
        const owner = owners[entry] ?? -1;

        if (!this._waitingOnUs(owner, ours) && this._entryConflicts(ours, owner, moves[entry] ?? -1) && note(this._npcs[owner]?.speed ?? 0)) {
          return block;
        }
      }

      for (const externalIndex of this._entryExternals[nodeIndex] ?? []) {
        const external = this._externals[externalIndex];

        if (external && external !== matched && this._externalConflicts(external, nodeIndex, ours, -1, -1) && note(external.speed)) {
          return block;
        }
      }

      for (const otherIndex of this._approachers[nodeIndex] ?? []) {
        const other = this._npcs[otherIndex];
        const theirs = this._gates[otherIndex];

        if (!other || !theirs || theirs.node !== nodeIndex || other.claimMove === theirs.move || this._waitingOnUs(otherIndex, ours)) {
          continue;
        }

        if (!(theirs.level > level || (theirs.level === level && theirs.high && !high))) {
          continue;
        }

        if (this._obligedToStop(other, theirs) || !inThreatWindow(theirs.holdDist, other.speed)) {
          continue;
        }

        if (movementsConflict(this._junctions, ours.id, theirs.move) && note(other.speed)) {
          return block;
        }
      }

      for (const external of this._externals) {
        if (external !== matched && this._externalThreat(external, nodeIndex, level, high, ours) && note(external.speed)) {
          return block;
        }
      }
    }

    return block;
  }

  private _boxHold(
    result: LookAheadResult,
    route: readonly number[],
    startDistance: number,
    horizon: number,
    matched: TrackedExternal | undefined,
    routeEnd: number | undefined,
    body: VehicleBody,
    path: DrivenPath,
  ): void {
    const speed = matched?.speed ?? 0;
    let travelled = 0;

    for (let routeIndex = 0; routeIndex < route.length; routeIndex += 1) {
      const edge = this._network.edges[route[routeIndex] ?? -1];

      if (!edge || travelled > horizon) {
        return;
      }

      const fromDistance = routeIndex === 0 ? startDistance : 0;
      const exit = this._network.edges[route[routeIndex + 1] ?? -1];
      const control = this._signals.controls[edge.index];

      if (exit && control && Number.isFinite(control.stopDistance) && this._junctions.reserve[edge.toIndex]) {
        const lineAlong = travelled + control.stopDistance - fromDistance;
        const holdAlong = lineAlong - frontReachOf(body);

        if (holdAlong >= -0.25) {
          const exitStart = travelled + edge.length - fromDistance;
          const canStop = holdAlong <= 0.05 || (speed * speed) / (2 * holdAlong) <= releaseDecel;
          const endOnExit = routeIndex + 1 === route.length - 1 ? routeEnd : undefined;
          const oncoming = this._oncomingOnNarrowRoad(exit);
          const leadBlocks = this._leadBlocksExit(result.leadVehicle, holdAlong, this._exitStartOnPath(path, exit, exitStart), exit, endOnExit) || oncoming;
          const reason: BoxHoldReason | null = !this._exitChainClear(exit, endOnExit, exitStart, speed) ? 'red' : leadBlocks ? 'lead' : null;

          if (reason && canStop) {
            result.boxHoldDistance = Math.max(0, lineAlong);
            result.boxHoldReason = reason;
          }

          const closeToHold = Math.max(0, holdAlong) <= Math.max(narrowClaimReachMetres, speed * narrowClaimSeconds);

          if (matched && canStop && closeToHold && (oncoming || matched.narrowWaitEdge === exit.index)) {
            matched.narrowWaitEdge = exit.index;
            matched.narrowWaitTime = this._time;
          }

          return;
        }
      }

      travelled += Math.max(0, edge.length - fromDistance);
    }
  }

  private _oncomingOnNarrowRoad(exit: EdgeGeometry): boolean {
    const opposite = exit.oppositeIndex;

    if (opposite < 0 || exit.width >= narrowRoadMetres) {
      return false;
    }

    return this._npcs.some((npc) => npc.edgeIndex === opposite);
  }

  private _waitsForNarrowRoadFrom(external: TrackedExternal, edgeIndex: number): boolean {
    const waitEdge = this._network.edges[external.narrowWaitEdge];

    return waitEdge !== undefined && waitEdge.oppositeIndex === edgeIndex && this._time - external.narrowWaitTime <= leadMemorySeconds;
  }

  private _claimsNarrowRoad(external: TrackedExternal, edgeIndex: number): boolean {
    const waiting = external.narrowWaitEdge === edgeIndex && this._time - external.narrowWaitTime <= leadMemorySeconds;

    return waiting || (external.projected && external.edgeIndex === edgeIndex);
  }

  private _externalOnNarrowRoadAhead(npc: NpcVehicle, segments: readonly Segment[]): number {
    for (let index = 1; index < segments.length; index += 1) {
      const segment = segments[index];
      const previous = segments[index - 1];
      const edge = segment ? this._network.edges[segment.edge] : undefined;

      if (!segment || !previous || !edge || segment.base > gateLookMetres) {
        return Number.POSITIVE_INFINITY;
      }

      if (edge.oppositeIndex < 0 || edge.width >= narrowRoadMetres || !this._externals.some((external) => this._claimsNarrowRoad(external, edge.oppositeIndex))) {
        continue;
      }

      const control = this._signals.controls[previous.edge];
      const hold = control && Number.isFinite(control.rearStopLimit) ? previous.base + control.rearStopLimit : segment.base - frontReachMetres;
      const canStop = hold >= -0.25 && (hold <= 0.05 || (npc.speed * npc.speed) / (2 * hold) <= releaseDecel);

      return canStop ? Math.max(0, hold) : Number.POSITIVE_INFINITY;
    }

    return Number.POSITIVE_INFINITY;
  }

  private _exitStartOnPath(path: DrivenPath, exit: EdgeGeometry, routeExitStart: number): number {
    const startZone = this._junctions.startZone[exit.index] ?? 0;

    for (let index = path.startIndex; index < path.endIndex; index += 1) {
      const travel = (path.pointDistance[index] ?? 0) - path.startDistance;

      if (travel < routeExitStart - exitSearchMetres) {
        continue;
      }

      if (travel > routeExitStart + exitSearchMetres) {
        break;
      }

      const heading = path.pointHeading[index] ?? 0;
      const projection = projectOntoEdge(exit, path.pointX[index] ?? 0, path.pointY[index] ?? 0);

      if (projection.distance >= startZone - exitJoinToleranceMetres && projection.lateral <= exit.width / 2 && headingsAlign(heading, projection.heading, exitJoinHeadingRadians)) {
        return travel - projection.distance;
      }
    }

    return routeExitStart;
  }

  private _leadBlocksExit(lead: LookAheadResult['leadVehicle'], holdAlong: number, exitStart: number, exit: EdgeGeometry, endOnExit: number | undefined): boolean {
    if (!lead || lead.speed > exitRoomSpeedMps || lead.distance <= holdAlong + 0.5) {
      return false;
    }

    const exitRoom = (this._junctions.startZone[exit.index] ?? 0) + exitClearMetres + vehicleLengthMetres + 1;
    const need = endOnExit === undefined ? exitRoom : Math.min(exitRoom, endOnExit + vehicleLengthMetres + 1);

    return lead.distance - exitStart < need;
  }

  private _exitChainClear(exit: EdgeGeometry, endOnExit: number | undefined, exitStart: number, speed: number): boolean {
    const control = this._signals.controls[exit.index];
    const startZone = this._junctions.startZone[exit.index] ?? 0;

    if (!control || !this._junctions.reserve[exit.toIndex] || control.rearStopLimit >= startZone + exitClearMetres || (endOnExit !== undefined && endOnExit < control.rearStopLimit)) {
      return true;
    }

    if (control.kind !== 'signals') {
      return true;
    }

    if (this._junctions.waitOverlap[exit.index] === true) {
      return this._entryOpen(exit.index, exitStart + control.rearStopLimit, speed);
    }

    return this._signalPhase(exit.index) === 'green';
  }

  private _waitingOnUs(index: number, ours: Movement): boolean {
    const npc = this._npcs[index];

    if (!npc || this._waitingOnExternal[index] !== true || npc.speed >= stoppedSpeedMps) {
      return false;
    }

    return !sweepNear(ours, npc.x + Math.cos(npc.heading) * centreOffsetMetres, npc.y + Math.sin(npc.heading) * centreOffsetMetres, stationaryFootprint);
  }

  private _routePath(
    route: readonly number[],
    lanes: readonly number[],
    planned: readonly (readonly PlannedLaneSample[] | undefined)[],
    startDistance: number,
    startOffset: number,
    horizon: number,
    origin: LanePoint,
  ): DrivenPath {
    this._routePathCount = 0;
    let travelled = 0;
    let fromDistance = startDistance;

    for (let routeIndex = 0; routeIndex < lanes.length && travelled <= horizon; routeIndex += 1) {
      const edge = this._network.edges[route[routeIndex] ?? -1];

      if (!edge) {
        break;
      }

      const lane = lanes[routeIndex] ?? 0;
      const move = this._junctions.movements[findMovement(this._junctions, edge.index, lane, route[routeIndex + 1] ?? -1)];
      const turning = move !== undefined && move.span > 0 && routeIndex + 1 < lanes.length;
      const endDistance = turning ? edge.length - move.fromZone : edge.length;

      for (let distance = fromDistance + routePathStepMetres; distance < endDistance; distance += routePathStepMetres) {
        const offset = routeIndex === 0 ? startOffset : (offsetAlong(planned[routeIndex], distance) ?? edge.laneOffsets[lane] ?? 0);
        const pose = poseWithOffset(edge, distance, offset);
        this._pushRoutePoint(pose.x, pose.y, pose.heading, travelled + distance - fromDistance);
      }

      travelled += Math.max(0, endDistance - fromDistance);

      if (!turning) {
        fromDistance = 0;
        continue;
      }

      const samples = move.px.length;

      for (let index = 0; index < samples; index += 1) {
        const along = samples > 1 ? (move.span * index) / (samples - 1) : 0;
        this._pushRoutePoint(move.px[index] ?? 0, move.py[index] ?? 0, move.ph[index] ?? 0, travelled + along);
      }

      travelled += move.span;
      fromDistance = move.toZone;
    }

    return {
      x: origin.x,
      y: origin.y,
      heading: origin.heading,
      pointX: this._routePathX,
      pointY: this._routePathY,
      pointHeading: this._routePathHeading,
      pointDistance: this._routePathDistance,
      startIndex: 0,
      endIndex: this._routePathCount,
      startDistance: 0,
    };
  }

  private _pushRoutePoint(x: number, y: number, heading: number, distance: number): void {
    const index = this._routePathCount;

    if (index >= routePathCapacity) {
      return;
    }

    this._routePathX[index] = x;
    this._routePathY[index] = y;
    this._routePathHeading[index] = heading;
    this._routePathDistance[index] = distance;
    this._routePathCount = index + 1;
  }

  private _obstacleOnPath(path: DrivenPath, body: VehicleBody, horizon: number, matched: TrackedExternal | undefined): LookAheadLead | null {
    const reach = horizon + body.lengthMeters + obstacleReachSlackMetres;
    let bestTravel = Number.POSITIVE_INFINITY;
    let bestSpeed = 0;
    let bestNpc = -1;

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];

      if (!npc || Math.abs(npc.x - path.x) > reach || Math.abs(npc.y - path.y) > reach) {
        continue;
      }

      const cx = npc.x + Math.cos(npc.heading) * centreOffsetMetres;
      const cy = npc.y + Math.sin(npc.heading) * centreOffsetMetres;
      const travel = this._firstContact(path, body, Math.min(horizon, bestTravel), cx, cy, npc.heading, bodyHalfLengthMetres, bodyHalfWidthMetres);

      if (travel < bestTravel) {
        bestTravel = travel;
        bestSpeed = Math.max(0, npc.speed * Math.cos(wrapAngle(npc.heading - this._contactHeading)));
        bestNpc = index;
      }
    }

    for (const external of this._externals) {
      if (external === matched || Math.abs(external.x - path.x) > reach || Math.abs(external.y - path.y) > reach) {
        continue;
      }

      const travel = this._firstContact(path, body, Math.min(horizon, bestTravel), external.cx, external.cy, external.heading, external.length / 2, external.width / 2);

      if (travel < bestTravel) {
        bestTravel = travel;
        bestSpeed = Math.max(0, external.speed * Math.cos(wrapAngle(external.heading - this._contactHeading)));
        bestNpc = -1;
      }
    }

    if (matched) {
      matched.leadNpc = bestNpc;
      matched.leadNpcTime = this._time;
    }

    return Number.isFinite(bestTravel) ? { distance: bestTravel + obstacleMarginMetres + vehicleLengthMetres, speed: bestSpeed } : null;
  }

  private _firstContact(
    path: DrivenPath,
    body: VehicleBody,
    limit: number,
    cx: number,
    cy: number,
    heading: number,
    halfLength: number,
    halfWidth: number,
  ): number {
    const ourHalfLength = body.lengthMeters / 2;
    const ourHalfWidth = body.widthMeters / 2;
    const ahead = body.centreAheadMeters;
    const startX = path.x + Math.cos(path.heading) * ahead;
    const startY = path.y + Math.sin(path.heading) * ahead;
    const relative = heading - path.heading;

    if (Math.hypot(cx - startX, cy - startY) < sameVehicleMetres && Math.abs(wrapAngle(relative)) < crossingHeadingRadians) {
      return Number.POSITIVE_INFINITY;
    }

    const along = (cx - startX) * Math.cos(path.heading) + (cy - startY) * Math.sin(path.heading);
    const forwardReach = Math.abs(halfLength * Math.cos(relative)) + Math.abs(halfWidth * Math.sin(relative));
    const clearance = Math.hypot(ourHalfLength, ourHalfWidth) + Math.hypot(halfLength, halfWidth) + obstacleMarginMetres;
    const startGap = this._pathGap(path, -1, body, cx, cy, heading, halfLength, halfWidth);
    let counting = along + forwardReach >= -ourHalfLength || startGap >= obstacleMarginMetres;

    if (counting && startGap < obstacleMarginMetres) {
      this._contactHeading = path.heading;

      return 0;
    }

    let previousIndex = -1;
    let previousTravel = 0;
    let previousGap = startGap;
    let index = path.startIndex;

    while (index < path.endIndex) {
      const travel = (path.pointDistance[index] ?? 0) - path.startDistance;

      if (travel > limit) {
        return Number.POSITIVE_INFINITY;
      }

      const pointHeading = path.pointHeading[index] ?? 0;
      const centreX = (path.pointX[index] ?? 0) + Math.cos(pointHeading) * ahead;
      const centreY = (path.pointY[index] ?? 0) + Math.sin(pointHeading) * ahead;
      const spare = Math.hypot(centreX - cx, centreY - cy) - clearance;

      if (spare > 0) {
        counting = true;
        const skipTo = travel + spare / sweptCentreStretch;
        previousIndex = index;
        previousTravel = travel;
        previousGap = Number.NaN;
        index += 1;

        while (index < path.endIndex && (path.pointDistance[index] ?? 0) - path.startDistance < skipTo) {
          previousIndex = index;
          previousTravel = (path.pointDistance[index] ?? 0) - path.startDistance;
          index += 1;
        }

        continue;
      }

      const gap = boxGap(centreX, centreY, pointHeading, ourHalfLength, ourHalfWidth, cx, cy, heading, halfLength, halfWidth);
      counting = counting || gap >= obstacleMarginMetres;

      if (counting && gap < obstacleMarginMetres) {
        const before = Number.isNaN(previousGap) ? this._pathGap(path, previousIndex, body, cx, cy, heading, halfLength, halfWidth) : previousGap;
        const share = before - gap > 1e-9 ? Math.min(1, Math.max(0, (before - obstacleMarginMetres) / (before - gap))) : 1;
        this._contactHeading = pointHeading;

        return Math.min(limit, previousTravel + share * (travel - previousTravel));
      }

      previousIndex = index;
      previousTravel = travel;
      previousGap = gap;
      index += 1;
    }

    return Number.POSITIVE_INFINITY;
  }

  private _pathGap(path: DrivenPath, index: number, body: VehicleBody, cx: number, cy: number, heading: number, halfLength: number, halfWidth: number): number {
    const pointHeading = index < 0 ? path.heading : (path.pointHeading[index] ?? 0);
    const pointX = (index < 0 ? path.x : (path.pointX[index] ?? 0)) + Math.cos(pointHeading) * body.centreAheadMeters;
    const pointY = (index < 0 ? path.y : (path.pointY[index] ?? 0)) + Math.sin(pointHeading) * body.centreAheadMeters;

    return boxGap(pointX, pointY, pointHeading, body.lengthMeters / 2, body.widthMeters / 2, cx, cy, heading, halfLength, halfWidth);
  }

  private _routeFrom(query: LookAheadQuery): number[] {
    const route: number[] = [];
    const start = query.edgeIds.indexOf(query.edgeId);

    if (start < 0) {
      route.push(query.edgeId);

      return route;
    }

    for (let index = start; index < query.edgeIds.length && route.length < 48; index += 1) {
      const edgeId = query.edgeIds[index];

      if (edgeId === undefined) {
        break;
      }

      route.push(edgeId);
    }

    return route.map((edgeId) => this._network.edgeIndexById.get(edgeId) ?? -1);
  }

  private _plannedOffsetsFrom(query: LookAheadQuery): (readonly PlannedLaneSample[] | undefined)[] {
    const plannedLanes = query.plannedLanes;
    const start = query.edgeIds.indexOf(query.edgeId);

    if (!plannedLanes || plannedLanes.length !== query.edgeIds.length || start < 0) {
      return [];
    }

    return plannedLanes.slice(start, start + 48).map((samples) => (samples.length > 0 ? samples : undefined));
  }

  private _matchExternal(x: number, y: number): TrackedExternal | undefined {
    let best: TrackedExternal | undefined;
    let bestDistance = externalMatchMetres;

    for (const external of this._externals) {
      const distance = Math.hypot(external.x - x, external.y - y);

      if (distance < bestDistance) {
        bestDistance = distance;
        best = external;
      }
    }

    return best;
  }

  private _signalPhase(edgeIndex: number): SignalPhase {
    const control = this._signals.controls[edgeIndex];
    const edge = this._network.edges[edgeIndex];

    if (!control || control.kind !== 'signals' || !edge) {
      return 'off';
    }

    const intersection = this._signals.intersections[edge.toIndex];
    const clock = intersection ? this._signals.clocks[intersection.clockIndex] : undefined;

    return clock ? phaseAt(clock, control.phaseGroup, this._time) : 'off';
  }

  private _refreshPhases(): void {
    for (const head of this._signals.heads) {
      const clock = head.kind === 'signal' ? this._signals.clocks[head.clockIndex] : undefined;

      if (clock) {
        head.phase = phaseAt(clock, head.phaseGroup, this._time);
      }
    }
  }

  private _edgeById(edgeId: number): EdgeGeometry | undefined {
    const index = this._network.edgeIndexById.get(edgeId);

    return index === undefined ? undefined : this._network.edges[index];
  }
}

function offsetAlong(samples: readonly PlannedLaneSample[] | undefined, distance: number): number | undefined {
  const first = samples?.[0];

  if (!samples || !first) {
    return undefined;
  }

  if (distance <= first.distanceAlongEdge) {
    return first.offsetMeters;
  }

  for (let index = 1; index < samples.length; index += 1) {
    const before = samples[index - 1];
    const after = samples[index];

    if (!before || !after || distance > after.distanceAlongEdge) {
      continue;
    }

    const span = after.distanceAlongEdge - before.distanceAlongEdge;
    const share = span > 1e-9 ? (distance - before.distanceAlongEdge) / span : 1;

    return before.offsetMeters + (after.offsetMeters - before.offsetMeters) * share;
  }

  return samples[samples.length - 1]?.offsetMeters;
}

function frontReachOf(body: VehicleBody): number {
  return body.centreAheadMeters + body.lengthMeters / 2;
}

function isAheadOf(npc: NpcVehicle, x: number, y: number): boolean {
  const centreX = npc.x + Math.cos(npc.heading) * centreOffsetMetres;
  const centreY = npc.y + Math.sin(npc.heading) * centreOffsetMetres;

  return (x - centreX) * Math.cos(npc.heading) + (y - centreY) * Math.sin(npc.heading) > 0;
}

function levelOf(kind: ApproachKind): number {
  if (kind === 'stop') {
    return 0;
  }

  if (kind === 'yield') {
    return 1;
  }

  return 2;
}

function inThreatWindow(holdDist: number, speed: number): boolean {
  if (holdDist > threatRangeMetres) {
    return false;
  }

  if (speed < 0.3 && holdDist > 8) {
    return false;
  }

  return holdDist < 12 || holdDist / Math.max(speed, 0.5) < threatEtaSeconds;
}

function turnSpeedFor(turn: Movement['turn']): number {
  if (turn === 'u-turn') {
    return 4;
  }

  if (turn === 'left') {
    return 7;
  }

  if (turn === 'right') {
    return 6;
  }

  return Number.POSITIVE_INFINITY;
}

function approachAcceleration(speed: number, target: number, distance: number): number {
  if (speed <= target) {
    return Number.POSITIVE_INFINITY;
  }

  const required = (speed * speed - target * target) / (2 * Math.max(distance, 0.5));

  return required >= plannedBrake ? -required : Number.POSITIVE_INFINITY;
}

function stopAcceleration(speed: number, gap: number, dt: number): number {
  if (gap <= 0.05) {
    return -speed / dt;
  }

  const required = (speed * speed) / (2 * gap);

  if (required >= plannedBrake) {
    return -required;
  }

  const cruise = Math.sqrt(2 * plannedBrake * gap);

  return (cruise - speed) / dt;
}

export function createTrafficSystem(world: World, options: TrafficSystemOptions): TrafficSystem {
  return new TrafficSystem(world, options);
}
