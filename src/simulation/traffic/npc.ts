import { findMovement } from './junctions';
import type { JunctionGeometry } from './junctions';
import { poseOnLane } from './lanes';
import type { RoadNetwork } from './lanes';
import type { SignalSystem } from './signals';
import type { Rng } from './rng';
import { randomInt, shuffle } from './rng';

export interface RouteStep {
  edge: number;
  lane: number;
  move: number;
}

export interface Occupancy {
  node: number;
  move: number;
  exitEdge: number;
}

export interface NpcVehicle {
  id: number;
  x: number;
  y: number;
  heading: number;
  speed: number;
  bodyType: number;
  colorIndex: number;
  edgeId: number;
  laneIndex: number;
  distanceAlongEdge: number;
  distance: number;
  edgeIndex: number;
  inMove: number;
  route: RouteStep[];
  stopDwell: number;
  stopSatisfiedNode: number;
  stuckTime: number;
  waitTime: number;
  claimNode: number;
  claimMove: number;
  occupancies: Occupancy[];
}

export interface SpawnSlot {
  edgeIndex: number;
  distance: number;
  laneIndex: number;
}

export const vehicleLengthMetres = 4.5;
export const minimumRearAxleGapMetres = 4.8;
export const idmDesiredGapMetres = 2;
export const idmTimeHeadwaySeconds = 1.5;
export const idmMaxAcceleration = 1.5;
export const idmComfortableBrake = 2;
export const idmMaxBrake = 8;
export const stoppedSpeedMps = 0.2;
export const stopDwellSeconds = 1;
export const stuckTimeoutSeconds = 120;
export const internalStepSeconds = 0.1;
export const bodyTypeCount = 6;
export const colorCount = 12;

const spawnSignalClearanceMetres = 60;
const spawnStrideMetres = 15;
const routeLookMetres = 110;
const routeMaxSteps = 12;

export function idmAcceleration(speed: number, desiredSpeed: number, netGap: number, leaderSpeed: number): number {
  const safeGap = Math.max(0.3, netGap);
  const closingSpeed = speed - leaderSpeed;
  const interaction = 2 * Math.sqrt(idmMaxAcceleration * idmComfortableBrake);
  const desiredGap =
    idmDesiredGapMetres + Math.max(0, speed * idmTimeHeadwaySeconds + (speed * closingSpeed) / interaction);
  const freeRoad = 1 - (speed / Math.max(desiredSpeed, 0.5)) ** 4;
  const acceleration = idmMaxAcceleration * (freeRoad - (desiredGap / safeGap) ** 2);

  return Math.max(-idmMaxBrake, Math.min(idmMaxAcceleration, acceleration));
}

export function collectSpawnSlots(network: RoadNetwork, signals: SignalSystem): SpawnSlot[] {
  const slots: SpawnSlot[] = [];

  for (const edge of network.edges) {
    if (edge.length < 20 || edge.laneOffsets.length === 0) {
      continue;
    }

    const startZone = signals.junctions.startZone[edge.index] ?? 0;
    const endZone = signals.junctions.endZone[edge.index] ?? 0;

    for (let distance = 8; distance <= edge.length - 8; distance += spawnStrideMetres) {
      if (distance <= startZone + 8 || edge.length - distance <= endZone + 8) {
        continue;
      }

      for (let laneIndex = 0; laneIndex < edge.laneOffsets.length; laneIndex += 1) {
        const point = poseOnLane(edge, distance, laneIndex);

        if (nearSignal(signals, point.x, point.y)) {
          continue;
        }

        slots.push({ edgeIndex: edge.index, distance, laneIndex });
      }
    }
  }

  return slots;
}

export function createNpc(network: RoadNetwork, junctions: JunctionGeometry, slot: SpawnSlot, id: number, rng: Rng): NpcVehicle {
  const edge = network.edges[slot.edgeIndex];
  const pose = edge ? poseOnLane(edge, slot.distance, slot.laneIndex) : { x: 0, y: 0, heading: 0 };
  const npc: NpcVehicle = {
    id,
    x: pose.x,
    y: pose.y,
    heading: pose.heading,
    speed: 0,
    bodyType: randomInt(rng, bodyTypeCount),
    colorIndex: randomInt(rng, colorCount),
    edgeId: edge?.id ?? 0,
    laneIndex: slot.laneIndex,
    distanceAlongEdge: slot.distance,
    distance: slot.distance,
    edgeIndex: slot.edgeIndex,
    inMove: -1,
    route: [],
    stopDwell: 0,
    stopSatisfiedNode: -1,
    stuckTime: 0,
    waitTime: 0,
    claimNode: -1,
    claimMove: -1,
    occupancies: [],
  };
  extendRoute(network, junctions, npc, rng);

  return npc;
}

export function spawnFleet(
  network: RoadNetwork,
  junctions: JunctionGeometry,
  slots: readonly SpawnSlot[],
  count: number,
  rng: Rng,
  isClear: (slot: SpawnSlot) => boolean,
): NpcVehicle[] {
  const deck = slots.slice();
  shuffle(deck, rng);
  const fleet: NpcVehicle[] = [];

  for (const slot of deck) {
    if (fleet.length >= count) {
      break;
    }

    if (!isClear(slot)) {
      continue;
    }

    fleet.push(createNpc(network, junctions, slot, fleet.length, rng));
  }

  return fleet;
}

export function extendRoute(network: RoadNetwork, junctions: JunctionGeometry, npc: NpcVehicle, rng: Rng): void {
  let lastEdge = npc.edgeIndex;
  let lastLane = npc.laneIndex;
  let lastStart = -npc.distance;
  let lastLength = network.edges[npc.edgeIndex]?.length ?? 0;

  for (const step of npc.route) {
    lastStart += lastLength;
    lastEdge = step.edge;
    lastLane = step.lane;
    lastLength = network.edges[step.edge]?.length ?? 0;
  }

  while (npc.route.length < routeMaxSteps && (npc.route.length < 2 || lastStart + lastLength < routeLookMetres)) {
    const step = chooseNextStep(network, junctions, lastEdge, lastLane, rng);

    if (!step) {
      return;
    }

    npc.route.push(step);
    lastStart += lastLength;
    lastEdge = step.edge;
    lastLane = step.lane;
    lastLength = network.edges[step.edge]?.length ?? 0;
  }
}

export function chooseNextStep(
  network: RoadNetwork,
  junctions: JunctionGeometry,
  edgeIndex: number,
  laneIndex: number,
  rng: Rng,
): RouteStep | null {
  const edge = network.edges[edgeIndex];

  if (!edge || edge.outgoing.length === 0) {
    return null;
  }

  const forward: number[] = [];
  const reversing: number[] = [];

  for (const candidateIndex of edge.outgoing) {
    if (candidateIndex === edgeIndex) {
      continue;
    }

    const move = junctions.movements[findMovement(junctions, edgeIndex, laneIndex, candidateIndex)];

    if (!move) {
      continue;
    }

    if (move.reversing) {
      reversing.push(move.id);
    } else {
      forward.push(move.id);
    }
  }

  const pool = forward.length > 0 ? forward : reversing;
  const allowed = pool.filter((id) => junctions.movements[id]?.allowed === true);
  const choices = allowed.length > 0 ? allowed : pool;

  if (choices.length === 0) {
    return null;
  }

  const move = junctions.movements[choices[randomInt(rng, choices.length)] ?? -1];

  if (!move) {
    return null;
  }

  return { edge: move.toEdge, lane: move.toLane, move: move.id };
}

function nearSignal(signals: SignalSystem, x: number, y: number): boolean {
  for (const node of signals.signalNodes) {
    if (Math.hypot(node.x - x, node.y - y) < spawnSignalClearanceMetres) {
      return true;
    }
  }

  return false;
}
