import { poseOnLane, turnKind } from './lanes';
import type { RoadNetwork, TurnKind } from './lanes';
import type { SignalSystem } from './signals';
import type { Rng } from './rng';
import { randomInt, shuffle } from './rng';
import type { NpcVehicleState } from './types';

export interface NpcVehicle extends NpcVehicleState {
  distance: number;
  edgeIndex: number;
  nextEdgeIndex: number;
  stopDwell: number;
  stopSatisfied: boolean;
  stuckTime: number;
  waitTime: number;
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
export const stoppedSpeedMps = 0.2;
export const stopDwellSeconds = 1;
export const stuckTimeoutSeconds = 120;
export const internalStepSeconds = 0.1;
export const bodyTypeCount = 6;
export const colorCount = 12;

const spawnSignalClearanceMetres = 60;
const spawnStrideMetres = 15;
const alignmentRadians = (40 * Math.PI) / 180;

export function idmAcceleration(speed: number, desiredSpeed: number, netGap: number, leaderSpeed: number): number {
  const safeGap = Math.max(0.3, netGap);
  const closingSpeed = speed - leaderSpeed;
  const interaction = 2 * Math.sqrt(idmMaxAcceleration * idmComfortableBrake);
  const desiredGap =
    idmDesiredGapMetres + Math.max(0, speed * idmTimeHeadwaySeconds + (speed * closingSpeed) / interaction);
  const freeRoad = 1 - (speed / Math.max(desiredSpeed, 0.5)) ** 4;
  const acceleration = idmMaxAcceleration * (freeRoad - (desiredGap / safeGap) ** 2);

  return Math.max(-8, Math.min(idmMaxAcceleration, acceleration));
}

export function movementsConflict(ourHeading: number, ourTurn: TurnKind, theirHeading: number, theirTurn: TurnKind): boolean {
  const difference = Math.abs(wrapDifference(ourHeading, theirHeading));

  if (difference < alignmentRadians) {
    return false;
  }

  const opposing = difference > Math.PI - alignmentRadians;

  if (!opposing) {
    return true;
  }

  if (ourTurn === 'straight' && theirTurn === 'straight') {
    return false;
  }

  if (ourTurn === 'left' && theirTurn === 'left') {
    return false;
  }

  if (ourTurn === 'right' && (theirTurn === 'straight' || theirTurn === 'right')) {
    return false;
  }

  if (ourTurn === 'straight' && theirTurn === 'right') {
    return false;
  }

  return true;
}

export function collectSpawnSlots(network: RoadNetwork, signals: SignalSystem): SpawnSlot[] {
  const slots: SpawnSlot[] = [];

  for (const edge of network.edges) {
    if (edge.length < 20 || edge.laneOffsets.length === 0) {
      continue;
    }

    const control = signals.controls[edge.index];

    for (let distance = 8; distance <= edge.length - 8; distance += spawnStrideMetres) {
      if (control && control.startBoxRadius > 0 && distance <= control.startBoxRadius + 8) {
        continue;
      }

      if (control && control.endBoxRadius > 0 && edge.length - distance <= control.endBoxRadius + 8) {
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

export function createNpc(network: RoadNetwork, slot: SpawnSlot, id: number, rng: Rng): NpcVehicle {
  const edge = network.edges[slot.edgeIndex];
  const pose = edge ? poseOnLane(edge, slot.distance, slot.laneIndex) : { x: 0, y: 0, heading: 0 };

  return {
    id,
    x: pose.x,
    y: pose.y,
    heading: pose.heading,
    speed: 0,
    bodyType: randomInt(rng, bodyTypeCount),
    colorIndex: randomInt(rng, colorCount),
    edgeId: edge?.id ?? 0,
    laneIndex: slot.laneIndex,
    distance: slot.distance,
    distanceAlongEdge: slot.distance,
    edgeIndex: slot.edgeIndex,
    nextEdgeIndex: chooseNextEdge(network, slot.edgeIndex, rng),
    stopDwell: 0,
    stopSatisfied: false,
    stuckTime: 0,
    waitTime: 0,
  };
}

export function spawnFleet(network: RoadNetwork, slots: readonly SpawnSlot[], count: number, rng: Rng): NpcVehicle[] {
  const deck = slots.slice();
  shuffle(deck, rng);
  const fleet: NpcVehicle[] = [];
  const limit = Math.min(count, deck.length);

  for (let id = 0; id < limit; id += 1) {
    const slot = deck[id];

    if (!slot) {
      break;
    }

    fleet.push(createNpc(network, slot, id, rng));
  }

  return fleet;
}

export function chooseNextEdge(network: RoadNetwork, edgeIndex: number, rng: Rng): number {
  const edge = network.edges[edgeIndex];

  if (!edge || edge.outgoing.length === 0) {
    return -1;
  }

  const preferred: number[] = [];

  for (const candidateIndex of edge.outgoing) {
    if (candidateIndex === edgeIndex) {
      continue;
    }

    const candidate = network.edges[candidateIndex];

    if (!candidate) {
      continue;
    }

    const reversing = candidateIndex === edge.oppositeIndex || turnKind(edge.endHeading, candidate.startHeading) === 'u-turn';

    if (!reversing) {
      preferred.push(candidateIndex);
    }
  }

  const choices = preferred.length > 0 ? preferred : edge.outgoing.filter((candidateIndex) => candidateIndex !== edgeIndex);

  if (choices.length === 0) {
    return edge.outgoing[0] ?? -1;
  }

  return choices[randomInt(rng, choices.length)] ?? -1;
}

export function turnBetween(network: RoadNetwork, fromIndex: number, toIndex: number): TurnKind {
  const fromEdge = network.edges[fromIndex];
  const toEdge = network.edges[toIndex];

  if (!fromEdge || !toEdge) {
    return 'straight';
  }

  return turnKind(fromEdge.endHeading, toEdge.startHeading);
}

function nearSignal(signals: SignalSystem, x: number, y: number): boolean {
  for (const node of signals.signalNodes) {
    if (Math.hypot(node.x - x, node.y - y) < spawnSignalClearanceMetres) {
      return true;
    }
  }

  return false;
}

function wrapDifference(first: number, second: number): number {
  let difference = first - second;

  while (difference > Math.PI) {
    difference -= Math.PI * 2;
  }

  while (difference < -Math.PI) {
    difference += Math.PI * 2;
  }

  return difference;
}
