import type { World } from '../world';
import { headingsOppose, nearestTravelLane, poseOnLane, poseWithOffset, projectOntoNetwork } from './lanes';
import type { RoadNetwork, TurnKind } from './lanes';
import { buildRoadNetwork } from './lanes';
import {
  chooseNextEdge,
  collectSpawnSlots,
  idmAcceleration,
  idmComfortableBrake,
  idmDesiredGapMetres,
  internalStepSeconds,
  minimumRearAxleGapMetres,
  movementsConflict,
  spawnFleet,
  stopDwellSeconds,
  stoppedSpeedMps,
  stuckTimeoutSeconds,
  turnBetween,
  vehicleLengthMetres,
} from './npc';
import type { NpcVehicle, SpawnSlot } from './npc';
import { createRng } from './rng';
import type { Rng } from './rng';
import { buildSignalSystem, phaseAt, readIntersectionHints } from './signals';
import type { IntersectionRuntime, SignalSystem } from './signals';
import type {
  ExternalVehicle,
  LookAheadQuery,
  LookAheadResult,
  NpcVehicleState,
  SignalHeadState,
  SignalPhase,
  StopReason,
  TrafficMetrics,
  TrafficSystemOptions,
} from './types';

interface TrackedExternal {
  id: string;
  x: number;
  y: number;
  heading: number;
  speed: number;
  length: number;
  width: number;
  edgeIndex: number;
  laneIndex: number;
  distance: number;
  projected: boolean;
  dwellNode: number;
  dwellTime: number;
  satisfiedNodes: Set<number>;
}

interface Hold {
  mode: 'free' | 'fixed' | 'gap';
  limit: number;
}

interface VirtualEntrant {
  nodeIndex: number;
  fromEdge: number;
  toEdge: number;
  heading: number;
  turn: TurnKind;
}

interface AheadVehicle {
  distance: number;
  speed: number;
}

const laneStride = 8;
const freeGapMetres = 400;
const gapAcceptMetres = 55;
const opposeRadians = (40 * Math.PI) / 180;
const minimumOverlapMetres = 3.5;

export class TrafficSystem {
  private readonly _network: RoadNetwork;
  private readonly _signals: SignalSystem;
  private readonly _slots: SpawnSlot[];
  private readonly _vehicleCount: number;
  private readonly _buckets: number[][];
  private readonly _nodeSeen: number[];
  private _rng: Rng;
  private _seed: number;
  private _npcs: NpcVehicle[];
  private _time = 0;
  private _stuckRespawnCount = 0;
  private _redLightEntryCount = 0;
  private _sameLaneOverlapCount = 0;
  private _occupiedBuckets: number[] = [];
  private _occupiedNodes: number[] = [];
  private _externals: TrackedExternal[] = [];
  private readonly _externalById = new Map<string, TrackedExternal>();
  private _seenGeneration = 1;

  public constructor(world: World, options: TrafficSystemOptions) {
    this._network = buildRoadNetwork(world);
    this._signals = buildSignalSystem(
      this._network,
      readIntersectionHints(world.data),
      options.cycleSeconds ?? 75,
      options.yellowSeconds ?? 3,
    );
    this._slots = collectSpawnSlots(this._network, this._signals);
    this._vehicleCount = Math.max(0, Math.floor(options.vehicleCount));
    this._seed = options.seed;
    this._rng = createRng(this._seed);
    this._npcs = spawnFleet(this._network, this._slots, this._vehicleCount, this._rng);
    this._buckets = Array.from({ length: this._network.edges.length * laneStride }, () => []);
    this._nodeSeen = new Array<number>(this._network.nodes.length).fill(0);
    this._refreshPhases();
  }

  public step(dtSimSeconds: number, external: readonly ExternalVehicle[]): void {
    this._syncExternals(external);

    if (!Number.isFinite(dtSimSeconds) || dtSimSeconds <= 0) {
      return;
    }

    let remaining = dtSimSeconds;

    while (remaining > 1e-8) {
      const slice = Math.min(internalStepSeconds, remaining);
      this._substep(slice);
      remaining -= slice;
    }
  }

  public vehicles(): readonly NpcVehicleState[] {
    return this._npcs;
  }

  public signals(): readonly SignalHeadState[] {
    this._refreshPhases();

    return this._signals.heads;
  }

  public lookAhead(query: LookAheadQuery): LookAheadResult {
    const result: LookAheadResult = { stopLineDistance: null, stopReason: null, leadVehicle: null };
    const originEdge = this._edgeById(query.edgeId);

    if (!originEdge) {
      return result;
    }

    const origin = poseWithOffset(originEdge, query.distanceAlongEdge, query.laneOffsetMeters);
    const matched = this._matchExternal(origin.x, origin.y);
    const laneIndex = nearestTravelLane(originEdge, query.laneOffsetMeters);
    const horizon = Math.max(0, query.horizonMeters);
    const route = this._routeFrom(query);
    let travelled = 0;

    for (let routeIndex = 0; routeIndex < route.length; routeIndex += 1) {
      const edgeId = route[routeIndex];
      const edge = edgeId === undefined ? undefined : this._edgeById(edgeId);

      if (!edge) {
        break;
      }

      const fromDistance = routeIndex === 0 ? query.distanceAlongEdge : 0;
      const lane = Math.min(laneIndex, Math.max(0, edge.laneOffsets.length - 1));
      this._considerLeads(result, edge.index, lane, fromDistance, travelled, horizon, matched);
      this._considerStop(result, edge.index, fromDistance, travelled, horizon, matched, route[routeIndex + 1]);

      travelled += Math.max(0, edge.length - fromDistance);

      if (travelled > horizon) {
        break;
      }
    }

    return result;
  }

  public reset(seed?: number): void {
    if (seed !== undefined) {
      this._seed = seed;
    }

    this._rng = createRng(this._seed);
    this._time = 0;
    this._stuckRespawnCount = 0;
    this._redLightEntryCount = 0;
    this._sameLaneOverlapCount = 0;
    this._npcs = spawnFleet(this._network, this._slots, this._vehicleCount, this._rng);
    this._externals = [];
    this._externalById.clear();
    this._refreshPhases();
  }

  public metrics(): TrafficMetrics {
    return {
      stuckRespawnCount: this._stuckRespawnCount,
      redLightEntryCount: this._redLightEntryCount,
      sameLaneOverlapCount: this._sameLaneOverlapCount,
    };
  }

  private _substep(dt: number): void {
    this._projectExternals();
    this._rebuildBuckets();
    this._rebuildOccupants();
    const holds = this._planHolds();

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];
      const hold = holds[index];

      if (!npc || !hold) {
        continue;
      }

      const previousEdge = npc.edgeIndex;
      const previousDistance = npc.distance;
      this._integrate(npc, hold.limit, dt);
      this._enforceControlLine(npc, previousDistance);
      this._transition(npc);
      this._noteRedEntry(npc, previousEdge, previousDistance);
    }

    this._rebuildBuckets();
    this._separateAlongTrack();
    this._writePoses();
    this._separateEuclidean();
    this._countOverlaps();
    this._updateNpcTimers(dt);
    this._updateExternalDwell(dt);
    this._time += dt;
    this._refreshPhases();
  }

  private _planHolds(): Hold[] {
    const holds: Hold[] = [];
    const gapCandidates: number[] = [];

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];

      if (!npc) {
        holds.push({ mode: 'free', limit: Number.POSITIVE_INFINITY });
        continue;
      }

      const hold = this._classify(npc);
      holds.push(hold);

      if (hold.mode === 'gap') {
        gapCandidates.push(index);
      }
    }

    gapCandidates.sort((first, second) => {
      const firstNpc = this._npcs[first];
      const secondNpc = this._npcs[second];
      const waitDelta = (secondNpc?.waitTime ?? 0) - (firstNpc?.waitTime ?? 0);

      if (Math.abs(waitDelta) > 1e-6) {
        return waitDelta;
      }

      return (firstNpc?.id ?? 0) - (secondNpc?.id ?? 0);
    });
    const virtuals: VirtualEntrant[] = [];

    for (const index of gapCandidates) {
      const npc = this._npcs[index];
      const control = npc ? this._signals.controls[npc.edgeIndex] : undefined;

      if (!npc || !control) {
        continue;
      }

      if (this._canEnter(npc, virtuals)) {
        holds[index] = { mode: 'free', limit: Number.POSITIVE_INFINITY };

        if (control.rearStopLimit - npc.distance < 10) {
          const edge = this._network.edges[npc.edgeIndex];
          virtuals.push({
            nodeIndex: edge?.toIndex ?? -1,
            fromEdge: npc.edgeIndex,
            toEdge: npc.nextEdgeIndex,
            heading: edge?.endHeading ?? npc.heading,
            turn: turnBetween(this._network, npc.edgeIndex, npc.nextEdgeIndex),
          });
        }
      } else {
        holds[index] = { mode: 'fixed', limit: this._stoppingLimit(control, npc) };
      }
    }

    return holds;
  }

  private _classify(npc: NpcVehicle): Hold {
    const control = this._signals.controls[npc.edgeIndex];

    if (!control || control.kind === 'none' || !Number.isFinite(control.stopDistance)) {
      return { mode: 'free', limit: Number.POSITIVE_INFINITY };
    }

    if (npc.distance >= control.stopDistance - 0.05) {
      return { mode: 'free', limit: Number.POSITIVE_INFINITY };
    }

    if (control.kind === 'signals') {
      const phase = this._signalPhase(npc.edgeIndex);

      if (phase === 'green') {
        if (control.rearStopLimit - npc.distance > gapAcceptMetres) {
          return { mode: 'free', limit: Number.POSITIVE_INFINITY };
        }

        return { mode: 'gap', limit: control.rearStopLimit };
      }

      if (phase === 'yellow') {
        const available = control.rearStopLimit - npc.distance;
        const stoppingDistance = (npc.speed * npc.speed) / (2 * idmComfortableBrake);

        if (available <= stoppingDistance + 1 || npc.distance > control.rearStopLimit + 0.05) {
          return { mode: 'free', limit: Number.POSITIVE_INFINITY };
        }

        return { mode: 'fixed', limit: this._stoppingLimit(control, npc) };
      }

      return { mode: 'fixed', limit: this._stoppingLimit(control, npc) };
    }

    if (control.kind === 'stop' && !npc.stopSatisfied) {
      return { mode: 'fixed', limit: this._stoppingLimit(control, npc) };
    }

    const preview = control.rearStopLimit - npc.distance;

    if (preview > (control.kind === 'yield' ? 45 : gapAcceptMetres)) {
      return { mode: 'free', limit: Number.POSITIVE_INFINITY };
    }

    return { mode: 'gap', limit: control.rearStopLimit };
  }

  private _stoppingLimit(control: { stopDistance: number; rearStopLimit: number }, npc: NpcVehicle): number {
    if (npc.distance > control.rearStopLimit + 0.05) {
      return control.stopDistance - 0.2;
    }

    return control.rearStopLimit;
  }

  private _canEnter(npc: NpcVehicle, virtuals: readonly VirtualEntrant[]): boolean {
    const edge = this._network.edges[npc.edgeIndex];
    const control = this._signals.controls[npc.edgeIndex];

    if (!edge || !control || npc.nextEdgeIndex < 0) {
      return false;
    }

    const nodeIndex = edge.toIndex;
    const intersection = this._signals.intersections[nodeIndex];
    const ourTurn = turnBetween(this._network, npc.edgeIndex, npc.nextEdgeIndex);
    const ourHeading = edge.endHeading;

    if (intersection) {
      for (const occupant of intersection.npcOccupants) {
        if (this._npcBlocks(nodeIndex, npc.edgeIndex, npc.nextEdgeIndex, npc.laneIndex, ourTurn, ourHeading, occupant)) {
          return false;
        }
      }

      for (const externalIndex of intersection.externalOccupants) {
        if (this._externalBlocks(nodeIndex, npc.edgeIndex, npc.nextEdgeIndex, ourTurn, ourHeading, externalIndex)) {
          return false;
        }
      }
    }

    for (const virtual of virtuals) {
      if (virtual.nodeIndex !== nodeIndex || virtual.fromEdge === npc.edgeIndex) {
        continue;
      }

      if (movementsConflict(ourHeading, ourTurn, virtual.heading, virtual.turn)) {
        return false;
      }
    }

    if (ourTurn === 'left' && this._oncomingStraightThreat(nodeIndex, npc.edgeIndex, ourHeading)) {
      return false;
    }

    if ((control.kind === 'stop' || control.kind === 'yield') && this._priorityApproachThreat(nodeIndex, npc, ourTurn, ourHeading)) {
      return false;
    }

    return true;
  }

  private _npcBlocks(
    nodeIndex: number,
    ourEdge: number,
    ourNext: number,
    ourLane: number,
    ourTurn: TurnKind,
    ourHeading: number,
    occupant: number,
  ): boolean {
    const them = this._npcs[occupant];
    const theirEdge = them ? this._network.edges[them.edgeIndex] : undefined;

    if (!them || !theirEdge || them.edgeIndex === ourEdge) {
      return false;
    }

    if (them.edgeIndex === ourNext && them.laneIndex === this._clampedLane(ourNext, ourLane)) {
      return false;
    }

    if (theirEdge.toIndex === nodeIndex) {
      return movementsConflict(
        ourHeading,
        ourTurn,
        theirEdge.endHeading,
        turnBetween(this._network, them.edgeIndex, them.nextEdgeIndex),
      );
    }

    return true;
  }

  private _externalBlocks(
    nodeIndex: number,
    ourEdge: number,
    ourNext: number,
    ourTurn: TurnKind,
    ourHeading: number,
    externalIndex: number,
  ): boolean {
    const external = this._externals[externalIndex];
    const theirEdge = external ? this._network.edges[external.edgeIndex] : undefined;

    if (!external || !external.projected || !theirEdge || external.edgeIndex === ourEdge) {
      return false;
    }

    if (external.edgeIndex === ourNext) {
      return false;
    }

    if (theirEdge.toIndex === nodeIndex) {
      return movementsConflict(ourHeading, ourTurn, theirEdge.endHeading, 'straight');
    }

    return true;
  }

  private _oncomingStraightThreat(nodeIndex: number, ourEdge: number, ourHeading: number): boolean {
    const intersection = this._signals.intersections[nodeIndex];

    if (!intersection) {
      return false;
    }

    for (const approachIndex of intersection.approachEdges) {
      if (approachIndex === ourEdge) {
        continue;
      }

      const approach = this._network.edges[approachIndex];

      if (!approach || !headingsOppose(approach.endHeading, ourHeading, opposeRadians)) {
        continue;
      }

      if (this._signalPhase(approachIndex) === 'red') {
        continue;
      }

      for (const npc of this._npcs) {
        if (npc.edgeIndex !== approachIndex || turnBetween(this._network, npc.edgeIndex, npc.nextEdgeIndex) !== 'straight') {
          continue;
        }

        const remaining = approach.length - npc.distance;

        if (remaining > 32) {
          continue;
        }

        if (npc.speed < stoppedSpeedMps + 0.05 && remaining > 16) {
          continue;
        }

        return true;
      }

      for (const external of this._externals) {
        if (!external.projected || external.edgeIndex !== approachIndex) {
          continue;
        }

        const remaining = approach.length - external.distance;

        if (remaining <= 32 && (external.speed >= stoppedSpeedMps || remaining <= 16)) {
          return true;
        }
      }
    }

    return false;
  }

  private _priorityApproachThreat(nodeIndex: number, npc: NpcVehicle, ourTurn: TurnKind, ourHeading: number): boolean {
    const intersection = this._signals.intersections[nodeIndex];

    if (!intersection) {
      return false;
    }

    for (const approachIndex of intersection.approachEdges) {
      if (approachIndex === npc.edgeIndex) {
        continue;
      }

      const approach = this._network.edges[approachIndex];
      const theirControl = this._signals.controls[approachIndex];

      if (!approach || !theirControl || theirControl.kind === 'stop') {
        continue;
      }

      if (theirControl.kind === 'signals' && this._signalPhase(approachIndex) === 'red') {
        continue;
      }

      for (const other of this._npcs) {
        if (other.edgeIndex !== approachIndex || other.id === npc.id) {
          continue;
        }

        const theirTurn = turnBetween(this._network, other.edgeIndex, other.nextEdgeIndex);

        if (!movementsConflict(ourHeading, ourTurn, approach.endHeading, theirTurn)) {
          continue;
        }

        const remaining = approach.length - other.distance;

        if (remaining > 45) {
          continue;
        }

        if (other.speed < 0.4 && remaining > 8) {
          continue;
        }

        const eta = remaining / Math.max(other.speed, 0.3);

        if (eta < 4.5 || remaining < 14) {
          return true;
        }
      }

      for (const external of this._externals) {
        if (!external.projected || external.edgeIndex !== approachIndex) {
          continue;
        }

        if (!movementsConflict(ourHeading, ourTurn, approach.endHeading, 'straight')) {
          continue;
        }

        const remaining = approach.length - external.distance;

        if (remaining > 45) {
          continue;
        }

        if (external.speed < 0.4 && remaining > 8) {
          continue;
        }

        const eta = remaining / Math.max(external.speed, 0.3);

        if (eta < 4.5 || remaining < 14) {
          return true;
        }
      }
    }

    return false;
  }

  private _integrate(npc: NpcVehicle, limit: number, dt: number): void {
    const edge = this._network.edges[npc.edgeIndex];

    if (!edge) {
      return;
    }

    let desired = edge.desiredSpeedMps;
    const remaining = edge.length - npc.distance;

    if (remaining < 28 && npc.nextEdgeIndex >= 0) {
      const turn = turnBetween(this._network, npc.edgeIndex, npc.nextEdgeIndex);

      if (turn === 'u-turn') {
        desired = Math.min(desired, 4);
      } else if (turn === 'left' || turn === 'right') {
        desired = Math.min(desired, 8);
      }
    }

    let acceleration = idmAcceleration(npc.speed, desired, freeGapMetres, npc.speed);
    const leader = this._leaderAhead(npc);

    if (leader) {
      const netGap = leader.distance - vehicleLengthMetres;
      acceleration = Math.min(acceleration, idmAcceleration(npc.speed, desired, netGap, leader.speed));
    }

    if (Number.isFinite(limit)) {
      const netGap = limit + idmDesiredGapMetres - npc.distance;
      acceleration = Math.min(acceleration, idmAcceleration(npc.speed, desired, netGap, 0));
    }

    const newSpeed = Math.min(desired, Math.max(0, npc.speed + acceleration * dt));
    let newDistance = npc.distance + ((npc.speed + newSpeed) * 0.5) * dt;

    if (Number.isFinite(limit) && npc.distance <= limit + 0.05 && newDistance > limit) {
      newDistance = limit;
      npc.speed = 0;
    } else {
      npc.speed = newSpeed;
    }

    npc.distance = newDistance;
  }

  private _leaderAhead(npc: NpcVehicle): AheadVehicle | null {
    let bestGap = Number.POSITIVE_INFINITY;
    let bestSpeed = 0;
    const bucket = this._bucket(npc.edgeIndex, npc.laneIndex);

    for (const otherIndex of bucket) {
      const other = this._npcs[otherIndex];

      if (!other || other.id === npc.id || other.distance <= npc.distance + 0.05) {
        continue;
      }

      const gap = other.distance - npc.distance;

      if (gap < bestGap) {
        bestGap = gap;
        bestSpeed = other.speed;
      }
    }

    for (const external of this._externals) {
      if (!external.projected || external.edgeIndex !== npc.edgeIndex || external.laneIndex !== npc.laneIndex) {
        continue;
      }

      if (external.distance <= npc.distance + 0.05) {
        continue;
      }

      const gap = external.distance - npc.distance;

      if (gap < bestGap) {
        bestGap = gap;
        bestSpeed = external.speed;
      }
    }

    const edge = this._network.edges[npc.edgeIndex];
    const next = this._network.edges[npc.nextEdgeIndex];

    if (edge && next) {
      const remaining = edge.length - npc.distance;
      const nextLane = this._clampedLane(next.index, npc.laneIndex);
      let nearest = Number.POSITIVE_INFINITY;
      let nearestSpeed = 0;

      for (const otherIndex of this._bucket(next.index, nextLane)) {
        const other = this._npcs[otherIndex];

        if (!other) {
          continue;
        }

        if (other.distance < nearest) {
          nearest = other.distance;
          nearestSpeed = other.speed;
        }
      }

      for (const external of this._externals) {
        if (!external.projected || external.edgeIndex !== next.index || external.laneIndex !== nextLane) {
          continue;
        }

        if (external.distance < nearest) {
          nearest = external.distance;
          nearestSpeed = external.speed;
        }
      }

      if (Number.isFinite(nearest)) {
        const gap = remaining + nearest;

        if (gap < bestGap) {
          bestGap = gap;
          bestSpeed = nearestSpeed;
        }
      }
    }

    if (!Number.isFinite(bestGap)) {
      return null;
    }

    return { distance: npc.distance + bestGap, speed: bestSpeed };
  }

  private _enforceControlLine(npc: NpcVehicle, previousDistance: number): void {
    const control = this._signals.controls[npc.edgeIndex];

    if (!control || !Number.isFinite(control.stopDistance) || previousDistance >= control.stopDistance - 0.05) {
      return;
    }

    const phase = this._signalPhase(npc.edgeIndex);
    const mustHold =
      (control.kind === 'signals' && phase === 'red') || (control.kind === 'stop' && !npc.stopSatisfied);

    if (!mustHold) {
      return;
    }

    const barrier = control.stopDistance - 0.2;

    if (npc.distance > barrier) {
      npc.distance = barrier;
      npc.speed = 0;
    }
  }

  private _transition(npc: NpcVehicle): void {
    for (let guard = 0; guard < 8; guard += 1) {
      const edge = this._network.edges[npc.edgeIndex];

      if (!edge || npc.distance < edge.length) {
        return;
      }

      const next = this._network.edges[npc.nextEdgeIndex];

      if (!next) {
        this._respawn(npc);

        return;
      }

      const overflow = npc.distance - edge.length;
      const nextLane = this._clampedLane(next.index, npc.laneIndex);
      const nextControl = this._signals.controls[next.index];
      const landing = Math.max(0, overflow);

      if (
        nextControl &&
        nextControl.kind === 'signals' &&
        this._signalPhase(next.index) === 'red' &&
        landing > nextControl.stopDistance - 0.2
      ) {
        npc.distance = Math.max(0, edge.length - 0.05);
        npc.speed = 0;

        return;
      }

      if (!this._laneHasRoom(next.index, nextLane, landing + minimumRearAxleGapMetres, npc.id)) {
        npc.distance = Math.max(0, edge.length - 0.05);
        npc.speed = 0;

        return;
      }

      npc.edgeIndex = next.index;
      npc.edgeId = next.id;
      npc.laneIndex = nextLane;
      npc.distance = landing;
      npc.nextEdgeIndex = chooseNextEdge(this._network, next.index, this._rng);
      npc.stopDwell = 0;
      npc.stopSatisfied = false;
      npc.waitTime = 0;
    }
  }

  private _laneHasRoom(edgeIndex: number, lane: number, clearance: number, ignoreId: number): boolean {
    for (const other of this._npcs) {
      if (other.id === ignoreId || other.edgeIndex !== edgeIndex || other.laneIndex !== lane) {
        continue;
      }

      if (other.distance < clearance) {
        return false;
      }
    }

    for (const external of this._externals) {
      if (external.projected && external.edgeIndex === edgeIndex && external.laneIndex === lane && external.distance < clearance) {
        return false;
      }
    }

    return true;
  }

  private _noteRedEntry(npc: NpcVehicle, previousEdge: number, previousDistance: number): void {
    const control = this._signals.controls[previousEdge];

    if (!control || control.kind !== 'signals' || !Number.isFinite(control.stopDistance)) {
      return;
    }

    if (this._signalPhase(previousEdge) !== 'red') {
      return;
    }

    const crossed =
      npc.edgeIndex === previousEdge &&
      previousDistance < control.stopDistance - 0.05 &&
      npc.distance >= control.stopDistance - 0.02;
    const leftEdgeEarly = npc.edgeIndex !== previousEdge && previousDistance < control.stopDistance - 0.05;

    if (crossed || leftEdgeEarly) {
      this._redLightEntryCount += 1;
    }
  }

  private _separateAlongTrack(): void {
    for (const key of this._occupiedBuckets) {
      const bucket = this._buckets[key];

      if (!bucket || bucket.length < 2) {
        continue;
      }

      bucket.sort((first, second) => {
        const firstNpc = this._npcs[first];
        const secondNpc = this._npcs[second];
        const distanceDelta = (firstNpc?.distance ?? 0) - (secondNpc?.distance ?? 0);

        if (Math.abs(distanceDelta) > 1e-6) {
          return distanceDelta;
        }

        return (firstNpc?.id ?? 0) - (secondNpc?.id ?? 0);
      });

      for (let index = bucket.length - 2; index >= 0; index -= 1) {
        const follower = this._npcs[bucket[index] ?? -1];
        const leader = this._npcs[bucket[index + 1] ?? -1];

        if (!follower || !leader || follower.edgeIndex !== leader.edgeIndex) {
          continue;
        }

        if (leader.distance - follower.distance < minimumRearAxleGapMetres) {
          follower.distance = Math.max(0, leader.distance - minimumRearAxleGapMetres);

          if (follower.speed > leader.speed) {
            follower.speed = leader.speed;
          }
        }
      }
    }
  }

  private _separateEuclidean(): void {
    for (let pass = 0; pass < 4; pass += 1) {
      let pushed = false;

      for (const key of this._occupiedBuckets) {
        const bucket = this._buckets[key];

        if (!bucket) {
          continue;
        }

        for (let index = 0; index < bucket.length - 1; index += 1) {
          const follower = this._npcs[bucket[index] ?? -1];
          const leader = this._npcs[bucket[index + 1] ?? -1];

          if (!follower || !leader || follower.edgeIndex !== leader.edgeIndex || follower.laneIndex !== leader.laneIndex) {
            continue;
          }

          if (Math.hypot(leader.x - follower.x, leader.y - follower.y) < minimumOverlapMetres + 0.15) {
            follower.distance = Math.max(0, follower.distance - 0.45);
            follower.speed = Math.min(follower.speed, leader.speed);
            this._writePose(follower);
            pushed = true;
          }
        }
      }

      if (!pushed) {
        break;
      }
    }
  }

  private _countOverlaps(): void {
    for (const key of this._occupiedBuckets) {
      const bucket = this._buckets[key];

      if (!bucket || bucket.length < 2) {
        continue;
      }

      for (let left = 0; left < bucket.length; left += 1) {
        const first = this._npcs[bucket[left] ?? -1];

        if (!first) {
          continue;
        }

        for (let right = left + 1; right < bucket.length; right += 1) {
          const second = this._npcs[bucket[right] ?? -1];

          if (!second || first.edgeIndex !== second.edgeIndex || first.laneIndex !== second.laneIndex) {
            continue;
          }

          if (Math.hypot(first.x - second.x, first.y - second.y) < minimumOverlapMetres) {
            this._sameLaneOverlapCount += 1;
          }
        }
      }
    }
  }

  private _updateNpcTimers(dt: number): void {
    for (const npc of this._npcs) {
      const control = this._signals.controls[npc.edgeIndex];

      if (control && control.kind === 'stop' && !npc.stopSatisfied && Number.isFinite(control.rearStopLimit)) {
        const nearLine =
          npc.speed < stoppedSpeedMps &&
          npc.distance >= control.rearStopLimit - 1.4 &&
          npc.distance <= control.stopDistance + 0.05;

        if (nearLine) {
          npc.stopDwell += dt;
        } else {
          npc.stopDwell = 0;
        }

        if (npc.stopDwell >= stopDwellSeconds) {
          npc.stopSatisfied = true;
        }
      }

      if (control && Number.isFinite(control.rearStopLimit) && npc.speed < 0.35 && npc.distance >= control.rearStopLimit - 4) {
        npc.waitTime += dt;
      } else if (npc.speed > 1.2) {
        npc.waitTime = 0;
      }

      if (npc.speed < stoppedSpeedMps) {
        npc.stuckTime += dt;
      } else {
        npc.stuckTime = 0;
      }

      if (npc.stuckTime >= stuckTimeoutSeconds) {
        this._respawn(npc);
      }
    }
  }

  private _respawn(npc: NpcVehicle): void {
    if (this._slots.length === 0) {
      return;
    }

    let chosen = this._slots[0];

    for (let attempt = 0; attempt < 24; attempt += 1) {
      const slot = this._slots[Math.floor(this._rng() * this._slots.length)];

      if (!slot) {
        continue;
      }

      chosen = slot;

      if (this._slotIsClear(slot, npc.id)) {
        break;
      }
    }

    if (!chosen) {
      return;
    }

    const edge = this._network.edges[chosen.edgeIndex];
    const pose = edge ? poseOnLane(edge, chosen.distance, chosen.laneIndex) : { x: npc.x, y: npc.y, heading: npc.heading };
    npc.edgeIndex = chosen.edgeIndex;
    npc.edgeId = edge?.id ?? npc.edgeId;
    npc.laneIndex = chosen.laneIndex;
    npc.distance = chosen.distance;
    npc.distanceAlongEdge = chosen.distance;
    npc.speed = 0;
    npc.x = pose.x;
    npc.y = pose.y;
    npc.heading = pose.heading;
    npc.nextEdgeIndex = chooseNextEdge(this._network, chosen.edgeIndex, this._rng);
    npc.stopDwell = 0;
    npc.stopSatisfied = false;
    npc.stuckTime = 0;
    npc.waitTime = 0;
    this._stuckRespawnCount += 1;
  }

  private _slotIsClear(slot: SpawnSlot, ignoreId: number): boolean {
    const edge = this._network.edges[slot.edgeIndex];
    const pose = edge ? poseOnLane(edge, slot.distance, slot.laneIndex) : undefined;

    for (const other of this._npcs) {
      if (other.id === ignoreId) {
        continue;
      }

      if (other.edgeIndex === slot.edgeIndex && other.laneIndex === slot.laneIndex && Math.abs(other.distance - slot.distance) < 15) {
        return false;
      }

      if (pose && Math.hypot(other.x - pose.x, other.y - pose.y) < minimumRearAxleGapMetres) {
        return false;
      }
    }

    return true;
  }

  private _updateExternalDwell(dt: number): void {
    for (const track of this._externals) {
      const edge = this._network.edges[track.edgeIndex];
      const control = this._signals.controls[track.edgeIndex];

      if (track.projected && edge && control && control.kind === 'stop' && Number.isFinite(control.rearStopLimit)) {
        const nearLine =
          track.speed < stoppedSpeedMps &&
          track.distance >= control.rearStopLimit - 2 &&
          track.distance <= control.stopDistance + 0.5;

        if (nearLine) {
          if (track.dwellNode !== edge.toIndex) {
            track.dwellNode = edge.toIndex;
            track.dwellTime = 0;
          }

          track.dwellTime += dt;

          if (track.dwellTime >= stopDwellSeconds) {
            track.satisfiedNodes.add(edge.toIndex);
          }
        } else if (track.speed >= stoppedSpeedMps) {
          track.dwellTime = 0;
        }
      }

      if (!edge) {
        continue;
      }

      for (const nodeIndex of [...track.satisfiedNodes]) {
        const node = this._network.nodes[nodeIndex];
        const stillThere = node !== undefined && (edge.fromIndex === nodeIndex || edge.toIndex === nodeIndex);

        if (!node || (!stillThere && Math.hypot(track.x - node.x, track.y - node.y) > 30)) {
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
      const existing = this._externalById.get(vehicle.id);
      const track: TrackedExternal = existing ?? {
        id: vehicle.id,
        x: vehicle.x,
        y: vehicle.y,
        heading: vehicle.heading,
        speed: vehicle.speed,
        length: vehicle.length,
        width: vehicle.width,
        edgeIndex: -1,
        laneIndex: 0,
        distance: 0,
        projected: false,
        dwellNode: -1,
        dwellTime: 0,
        satisfiedNodes: new Set<number>(),
      };
      track.x = vehicle.x;
      track.y = vehicle.y;
      track.heading = vehicle.heading;
      track.speed = vehicle.speed;
      track.length = vehicle.length;
      track.width = vehicle.width;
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
        track.projected = false;
        continue;
      }

      track.projected = true;
      track.edgeIndex = edge.index;
      track.distance = projection.distance;
      track.laneIndex = nearestTravelLane(edge, projection.offset);
    }
  }

  private _rebuildBuckets(): void {
    for (const key of this._occupiedBuckets) {
      const bucket = this._buckets[key];

      if (bucket) {
        bucket.length = 0;
      }
    }

    this._occupiedBuckets.length = 0;

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];

      if (!npc) {
        continue;
      }

      npc.laneIndex = this._clampedLane(npc.edgeIndex, npc.laneIndex);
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
  }

  private _rebuildOccupants(): void {
    for (const nodeIndex of this._occupiedNodes) {
      const intersection = this._signals.intersections[nodeIndex];

      if (intersection) {
        intersection.npcOccupants.length = 0;
        intersection.externalOccupants.length = 0;
      }
    }

    this._occupiedNodes.length = 0;
    this._seenGeneration += 1;

    for (let index = 0; index < this._npcs.length; index += 1) {
      const npc = this._npcs[index];
      const edge = npc ? this._network.edges[npc.edgeIndex] : undefined;
      const control = npc ? this._signals.controls[npc.edgeIndex] : undefined;

      if (!npc || !edge || !control) {
        continue;
      }

      if (this._occupiesEndBox(control, edge.length, npc.distance)) {
        this._touchNode(edge.toIndex)?.npcOccupants.push(index);
      }

      if (this._occupiesStartBox(control, edge, npc.distance)) {
        this._touchNode(edge.fromIndex)?.npcOccupants.push(index);
      }
    }

    for (let index = 0; index < this._externals.length; index += 1) {
      const external = this._externals[index];
      const edge = external?.projected ? this._network.edges[external.edgeIndex] : undefined;
      const control = external?.projected ? this._signals.controls[external.edgeIndex] : undefined;

      if (!external || !edge || !control) {
        continue;
      }

      if (this._occupiesEndBox(control, edge.length, external.distance)) {
        this._touchNode(edge.toIndex)?.externalOccupants.push(index);
      }

      if (this._occupiesStartBox(control, edge, external.distance)) {
        this._touchNode(edge.fromIndex)?.externalOccupants.push(index);
      }
    }
  }

  private _occupiesEndBox(control: { kind: string; stopDistance: number; endBoxRadius: number }, length: number, distance: number): boolean {
    if (control.endBoxRadius <= 0) {
      return false;
    }

    if (control.kind === 'none') {
      return length - distance <= control.endBoxRadius;
    }

    return Number.isFinite(control.stopDistance) && distance >= control.stopDistance - 0.05;
  }

  private _occupiesStartBox(
    control: { rearStopLimit: number; startBoxRadius: number },
    edge: { fromIndex: number; toIndex: number },
    distance: number,
  ): boolean {
    if (control.startBoxRadius <= 0 || distance > control.startBoxRadius || edge.fromIndex === edge.toIndex) {
      return false;
    }

    const waitingForEnd = Number.isFinite(control.rearStopLimit) && distance <= control.rearStopLimit + 0.4;

    return !waitingForEnd;
  }

  private _touchNode(nodeIndex: number): IntersectionRuntime | undefined {
    const intersection = this._signals.intersections[nodeIndex];

    if (!intersection || intersection.boxRadius <= 0) {
      return undefined;
    }

    if (this._nodeSeen[nodeIndex] !== this._seenGeneration) {
      this._nodeSeen[nodeIndex] = this._seenGeneration;
      intersection.npcOccupants.length = 0;
      intersection.externalOccupants.length = 0;
      this._occupiedNodes.push(nodeIndex);
    }

    return intersection;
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

    npc.laneIndex = this._clampedLane(edge.index, npc.laneIndex);
    npc.distance = Math.max(0, npc.distance);

    const pose = poseOnLane(edge, npc.distance, npc.laneIndex);
    npc.x = pose.x;
    npc.y = pose.y;
    npc.heading = pose.heading;
    npc.edgeId = edge.id;
    npc.distanceAlongEdge = npc.distance;
  }

  private _considerLeads(
    result: LookAheadResult,
    edgeIndex: number,
    lane: number,
    fromDistance: number,
    travelled: number,
    horizon: number,
    matched: TrackedExternal | undefined,
  ): void {
    const consider = (distanceAlongEdge: number, speed: number): void => {
      const along = travelled + (distanceAlongEdge - fromDistance);

      if (along <= 0.2 || along > horizon) {
        return;
      }

      if (!result.leadVehicle || along < result.leadVehicle.distance) {
        result.leadVehicle = { distance: along, speed };
      }
    };

    for (const npc of this._npcs) {
      if (npc.edgeIndex === edgeIndex && npc.laneIndex === lane) {
        consider(npc.distance, npc.speed);
      }
    }

    for (const external of this._externals) {
      if (external === matched || !external.projected || external.edgeIndex !== edgeIndex || external.laneIndex !== lane) {
        continue;
      }

      consider(external.distance, external.speed);
    }
  }

  private _considerStop(
    result: LookAheadResult,
    edgeIndex: number,
    fromDistance: number,
    travelled: number,
    horizon: number,
    matched: TrackedExternal | undefined,
    nextEdgeId: number | undefined,
  ): void {
    if (result.stopReason) {
      return;
    }

    const control = this._signals.controls[edgeIndex];
    const edge = this._network.edges[edgeIndex];

    if (!control || !edge || !Number.isFinite(control.stopDistance) || control.stopDistance + 0.01 < fromDistance) {
      return;
    }

    const reason = this._stopReason(edgeIndex, matched, nextEdgeId);

    if (!reason) {
      return;
    }

    const along = travelled + (control.stopDistance - fromDistance);

    if (along < -0.25 || along > horizon) {
      return;
    }

    result.stopReason = reason;
    result.stopLineDistance = Math.max(0, along);
  }

  private _stopReason(edgeIndex: number, matched: TrackedExternal | undefined, nextEdgeId: number | undefined): StopReason | null {
    const control = this._signals.controls[edgeIndex];
    const edge = this._network.edges[edgeIndex];

    if (!control || !edge || control.kind === 'none') {
      return null;
    }

    if (control.kind === 'signals') {
      const phase = this._signalPhase(edgeIndex);

      if (phase === 'red') {
        return 'red';
      }

      if (phase === 'yellow') {
        return 'yellow';
      }

      return null;
    }

    if (control.kind === 'stop') {
      if (matched?.satisfiedNodes.has(edge.toIndex)) {
        return null;
      }

      return 'stop-sign';
    }

    if (control.kind === 'yield') {
      const nextEdge = nextEdgeId === undefined ? undefined : this._edgeById(nextEdgeId);
      this._rebuildOccupants();

      if (this._yieldBlocked(edgeIndex, nextEdge?.index ?? -1, matched?.id)) {
        return 'yield';
      }
    }

    return null;
  }

  private _yieldBlocked(fromEdge: number, toEdge: number, ignoreExternalId: string | undefined): boolean {
    const edge = this._network.edges[fromEdge];
    const intersection = edge ? this._signals.intersections[edge.toIndex] : undefined;

    if (!edge || !intersection) {
      return false;
    }

    const ourTurn = toEdge >= 0 ? turnBetween(this._network, fromEdge, toEdge) : 'straight';

    for (const occupant of intersection.npcOccupants) {
      const npc = this._npcs[occupant];
      const theirEdge = npc ? this._network.edges[npc.edgeIndex] : undefined;

      if (!npc || !theirEdge) {
        continue;
      }

      const theirTurn = turnBetween(this._network, npc.edgeIndex, npc.nextEdgeIndex);

      if (npc.edgeIndex !== fromEdge && movementsConflict(edge.endHeading, ourTurn, theirEdge.endHeading, theirTurn)) {
        return true;
      }
    }

    for (const approachIndex of intersection.approachEdges) {
      const approach = this._network.edges[approachIndex];

      if (!approach || approachIndex === fromEdge) {
        continue;
      }

      for (const npc of this._npcs) {
        if (npc.edgeIndex !== approachIndex) {
          continue;
        }

        const remaining = approach.length - npc.distance;

        if (remaining > intersection.boxRadius + 20) {
          continue;
        }

        if (movementsConflict(edge.endHeading, ourTurn, approach.endHeading, turnBetween(this._network, npc.edgeIndex, npc.nextEdgeIndex))) {
          return true;
        }
      }

      for (const external of this._externals) {
        if (external.id === ignoreExternalId || !external.projected || external.edgeIndex !== approachIndex) {
          continue;
        }

        const remaining = approach.length - external.distance;

        if (remaining > intersection.boxRadius + 20) {
          continue;
        }

        if (movementsConflict(edge.endHeading, ourTurn, approach.endHeading, 'straight')) {
          return true;
        }
      }
    }

    return false;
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

    return route;
  }

  private _matchExternal(x: number, y: number): TrackedExternal | undefined {
    let best: TrackedExternal | undefined;
    let bestDistance = 12;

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

    if (!clock) {
      return 'off';
    }

    return phaseAt(clock, control.phaseGroup, this._time);
  }

  private _refreshPhases(): void {
    for (const head of this._signals.heads) {
      if (head.kind !== 'signal') {
        continue;
      }

      const clock = this._signals.clocks[head.clockIndex];

      if (!clock) {
        continue;
      }

      head.phase = phaseAt(clock, head.phaseGroup, this._time);
    }
  }

  private _bucket(edgeIndex: number, lane: number): number[] {
    return this._buckets[edgeIndex * laneStride + lane] ?? [];
  }

  private _clampedLane(edgeIndex: number, laneIndex: number): number {
    const edge = this._network.edges[edgeIndex];
    const count = edge?.laneOffsets.length ?? 1;

    if (count <= 0) {
      return 0;
    }

    return Math.min(Math.max(0, laneIndex), count - 1);
  }

  private _edgeById(edgeId: number): RoadNetwork['edges'][number] | undefined {
    const index = this._network.edgeIndexById.get(edgeId);

    if (index === undefined) {
      return undefined;
    }

    return this._network.edges[index];
  }
}

export function createTrafficSystem(world: World, options: TrafficSystemOptions): TrafficSystem {
  return new TrafficSystem(world, options);
}
