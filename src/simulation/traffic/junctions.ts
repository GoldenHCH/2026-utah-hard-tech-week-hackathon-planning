import { clamp, poseWithOffset, projectOntoEdge, turnKind, wrapAngle } from './lanes';
import type { EdgeGeometry, LanePoint, NodeGeometry, RoadNetwork, TurnKind } from './lanes';

export interface Movement {
  id: number;
  nodeIndex: number;
  fromEdge: number;
  fromLane: number;
  toEdge: number;
  toLane: number;
  turn: TurnKind;
  allowed: boolean;
  reversing: boolean;
  fromZone: number;
  toZone: number;
  span: number;
  px: Float64Array;
  py: Float64Array;
  ph: Float64Array;
  sweepX: Float64Array;
  sweepY: Float64Array;
  minX: number;
  minY: number;
  maxX: number;
  maxY: number;
}

export interface CrossingEntry {
  edge: number;
  road: number;
  hold: number;
  clear: number;
  enter: number;
  exit: number;
}

export interface Crossing {
  x: number;
  y: number;
  entries: CrossingEntry[];
}

export interface JunctionGeometry {
  roadCount: number[];
  junction: boolean[];
  reserve: boolean[];
  boxRadius: number[];
  endZone: number[];
  startZone: number[];
  holdSetback: number[];
  waitOverlap: boolean[];
  movements: Movement[];
  movementsByNode: number[][];
  movementKeys: Map<number, number>;
  conflictCache: Map<number, boolean>;
  edgeCount: number;
  crossings: Crossing[];
}

export const laneStride = 8;
export const centreOffsetMetres = 1.25;
export const frontReachMetres = 3.5;
export const conflictMetres = 3.4;
export const exitClearMetres = 1.5;
export const bodyHalfLengthMetres = 2.25;
export const bodyHalfWidthMetres = 0.9;
export const obstacleMarginMetres = 0.3;
export const narrowRoadMetres = 4;

const sampleSpacingMetres = 0.5;
export const holdClearanceMetres = 3.0;
const holdSetbackMarginMetres = 0.3;
const setbackStepMetres = 0.05;
const setbackCoarseStepMetres = 0.25;
const collinearRadians = (30 * Math.PI) / 180;
const zoneShareOfEdge = 0.9;
const maximumBlendMetres = 14;
const crossingMarginMetres = 1.5;
const rearOverhangMetres = 1;

export function headingAtNode(edge: EdgeGeometry, nodeIndex: number): number {
  return edge.toIndex === nodeIndex ? edge.endHeading : edge.startHeading;
}

export function axialGap(first: number, second: number): number {
  const difference = Math.abs(wrapAngle(first - second));

  return Math.min(difference, Math.PI - difference);
}

export function touchingEdgeIndices(node: NodeGeometry): number[] {
  const seen = new Set<number>();
  const result: number[] = [];

  for (const edgeIndex of [...node.incoming, ...node.outgoing]) {
    if (!seen.has(edgeIndex)) {
      seen.add(edgeIndex);
      result.push(edgeIndex);
    }
  }

  return result;
}

export function undirectedRoadCount(network: RoadNetwork, node: NodeGeometry): number {
  const roads = new Set<number>();

  for (const edgeIndex of touchingEdgeIndices(node)) {
    const edge = network.edges[edgeIndex];

    if (edge) {
      roads.add(edge.oppositeIndex < 0 ? edge.index : Math.min(edge.index, edge.oppositeIndex));
    }
  }

  return roads.size;
}

export function crossingWidthAt(network: RoadNetwork, node: NodeGeometry, edge: EdgeGeometry): number {
  const axis = headingAtNode(edge, node.index);
  let crossing = 0;
  let other = 0;

  for (const edgeIndex of touchingEdgeIndices(node)) {
    if (edgeIndex === edge.index || edgeIndex === edge.oppositeIndex) {
      continue;
    }

    const candidate = network.edges[edgeIndex];

    if (!candidate) {
      continue;
    }

    other = Math.max(other, candidate.width);

    if (axialGap(headingAtNode(candidate, node.index), axis) > collinearRadians) {
      crossing = Math.max(crossing, candidate.width);
    }
  }

  if (crossing > 0) {
    return crossing;
  }

  return other > 0 ? other : edge.width;
}

export function kerbMappedLane(fromEdge: EdgeGeometry, fromLane: number, toEdge: EdgeGeometry): number {
  const fromKerb = Math.max(0, fromEdge.laneOffsets.length - 1 - fromLane);

  return Math.max(0, toEdge.laneOffsets.length - 1 - fromKerb);
}

export function laneOffsetOf(edge: EdgeGeometry, lane: number): number {
  return edge.laneOffsets[lane] ?? edge.laneOffsets[edge.laneOffsets.length - 1] ?? 0;
}

export function movementKey(geometry: JunctionGeometry, fromEdge: number, fromLane: number, toEdge: number): number {
  return (fromEdge * laneStride + fromLane) * geometry.edgeCount + toEdge;
}

export function findMovement(geometry: JunctionGeometry, fromEdge: number, fromLane: number, toEdge: number): number {
  return geometry.movementKeys.get(movementKey(geometry, fromEdge, fromLane, toEdge)) ?? -1;
}

export function movementPose(movement: Movement, s: number): LanePoint {
  const count = movement.px.length;

  if (count === 0 || movement.span <= 0) {
    return { x: 0, y: 0, heading: 0 };
  }

  const position = clamp(s / movement.span, 0, 1) * (count - 1);
  const index = Math.min(count - 2, Math.floor(position));
  const fraction = position - index;
  const x0 = movement.px[index] ?? 0;
  const y0 = movement.py[index] ?? 0;
  const h0 = movement.ph[index] ?? 0;
  const x1 = movement.px[index + 1] ?? x0;
  const y1 = movement.py[index + 1] ?? y0;
  const h1 = movement.ph[index + 1] ?? h0;

  return {
    x: x0 + (x1 - x0) * fraction,
    y: y0 + (y1 - y0) * fraction,
    heading: wrapAngle(h0 + wrapAngle(h1 - h0) * fraction),
  };
}

export function movementsConflict(geometry: JunctionGeometry, first: number, second: number): boolean {
  if (first === second || first < 0 || second < 0) {
    return false;
  }

  const total = geometry.movements.length;
  const key = first < second ? first * total + second : second * total + first;
  const cached = geometry.conflictCache.get(key);

  if (cached !== undefined) {
    return cached;
  }

  const a = geometry.movements[first];
  const b = geometry.movements[second];
  const result = a !== undefined && b !== undefined && computeConflict(a, b);
  geometry.conflictCache.set(key, result);

  return result;
}

export function sweepNear(movement: Movement, x: number, y: number, radius: number): boolean {
  if (x < movement.minX - radius || x > movement.maxX + radius || y < movement.minY - radius || y > movement.maxY + radius) {
    return false;
  }

  const radiusSquared = radius * radius;

  for (let index = 0; index < movement.sweepX.length; index += 1) {
    const dx = (movement.sweepX[index] ?? 0) - x;
    const dy = (movement.sweepY[index] ?? 0) - y;

    if (dx * dx + dy * dy < radiusSquared) {
      return true;
    }
  }

  return false;
}

export function sweepBodyGap(movement: Movement, x: number, y: number, heading: number): number {
  const reach = 2 * Math.hypot(bodyHalfLengthMetres, bodyHalfWidthMetres);
  let gap = Number.POSITIVE_INFINITY;

  if (x < movement.minX - reach - 1 || x > movement.maxX + reach + 1 || y < movement.minY - reach - 1 || y > movement.maxY + reach + 1) {
    return gap;
  }

  const count = movement.sweepX.length;

  for (let index = 0; index < count; index += 1) {
    const sx = movement.sweepX[index] ?? 0;
    const sy = movement.sweepY[index] ?? 0;

    if (Math.abs(sx - x) > reach + gap || Math.abs(sy - y) > reach + gap) {
      continue;
    }

    const before = Math.max(0, index - 1);
    const after = Math.min(count - 1, index + 1);
    const sweepHeading = Math.atan2((movement.sweepY[after] ?? sy) - (movement.sweepY[before] ?? sy), (movement.sweepX[after] ?? sx) - (movement.sweepX[before] ?? sx));
    gap = Math.min(gap, bodyGap(sx, sy, sweepHeading, x, y, heading));
  }

  return gap;
}

export function bodyGap(firstX: number, firstY: number, firstHeading: number, secondX: number, secondY: number, secondHeading: number): number {
  return boxGap(firstX, firstY, firstHeading, bodyHalfLengthMetres, bodyHalfWidthMetres, secondX, secondY, secondHeading, bodyHalfLengthMetres, bodyHalfWidthMetres);
}

export function boxGap(
  firstX: number,
  firstY: number,
  firstHeading: number,
  firstHalfLength: number,
  firstHalfWidth: number,
  secondX: number,
  secondY: number,
  secondHeading: number,
  secondHalfLength: number,
  secondHalfWidth: number,
): number {
  const firstCos = Math.cos(firstHeading);
  const firstSin = Math.sin(firstHeading);
  const secondCos = Math.cos(secondHeading);
  const secondSin = Math.sin(secondHeading);
  const dx = secondX - firstX;
  const dy = secondY - firstY;
  const alongCos = Math.abs(firstCos * secondCos + firstSin * secondSin);
  const alongSin = Math.abs(firstCos * secondSin - firstSin * secondCos);
  const onFirstLength = Math.abs(dx * firstCos + dy * firstSin) - firstHalfLength - secondHalfLength * alongCos - secondHalfWidth * alongSin;
  const onFirstWidth = Math.abs(-dx * firstSin + dy * firstCos) - firstHalfWidth - secondHalfLength * alongSin - secondHalfWidth * alongCos;
  const onSecondLength = Math.abs(dx * secondCos + dy * secondSin) - secondHalfLength - firstHalfLength * alongCos - firstHalfWidth * alongSin;
  const onSecondWidth = Math.abs(-dx * secondSin + dy * secondCos) - secondHalfWidth - firstHalfLength * alongSin - firstHalfWidth * alongCos;

  return Math.max(onFirstLength, onFirstWidth, onSecondLength, onSecondWidth);
}

export function buildJunctionGeometry(network: RoadNetwork, junctionOverride?: (node: NodeGeometry, roads: number) => boolean): JunctionGeometry {
  const roadCount = network.nodes.map((node) => undirectedRoadCount(network, node));
  const junction = network.nodes.map((node) => {
    const roads = roadCount[node.index] ?? 0;

    return junctionOverride ? junctionOverride(node, roads) : roads >= 3;
  });
  const endRaw = new Array<number>(network.edges.length).fill(0);
  const startRaw = new Array<number>(network.edges.length).fill(0);

  for (const node of network.nodes) {
    if (junction[node.index]) {
      for (const edgeIndex of node.incoming) {
        const edge = network.edges[edgeIndex];

        if (edge) {
          endRaw[edgeIndex] = Math.max(endRaw[edgeIndex] ?? 0, crossingWidthAt(network, node, edge) / 2 + 1.5);
        }
      }

      for (const edgeIndex of node.outgoing) {
        const edge = network.edges[edgeIndex];

        if (edge) {
          startRaw[edgeIndex] = Math.max(startRaw[edgeIndex] ?? 0, crossingWidthAt(network, node, edge) / 2 + 1.5);
        }
      }

      continue;
    }

    for (const fromIndex of node.incoming) {
      const from = network.edges[fromIndex];

      if (!from) {
        continue;
      }

      for (const toIndex of node.outgoing) {
        const to = network.edges[toIndex];

        if (!to || toIndex === fromIndex) {
          continue;
        }

        for (let lane = 0; lane < from.laneOffsets.length; lane += 1) {
          const toLane = kerbMappedLane(from, lane, to);
          const end = poseWithOffset(from, from.length, laneOffsetOf(from, lane));
          const start = poseWithOffset(to, 0, laneOffsetOf(to, toLane));
          const jump = Math.hypot(end.x - start.x, end.y - start.y);
          const bend = Math.abs(wrapAngle(start.heading - end.heading));
          const blend = jump < 0.05 && bend < 0.15 ? 0 : clamp(jump * 3.5 + bend * 3, 2, maximumBlendMetres);
          endRaw[fromIndex] = Math.max(endRaw[fromIndex] ?? 0, blend);
          startRaw[toIndex] = Math.max(startRaw[toIndex] ?? 0, blend);
        }
      }
    }
  }

  const endZone = new Array<number>(network.edges.length).fill(0);
  const startZone = new Array<number>(network.edges.length).fill(0);
  const applyZones = (): void => {
    for (const edge of network.edges) {
      const end = endRaw[edge.index] ?? 0;
      const start = startRaw[edge.index] ?? 0;
      const limit = edge.length * zoneShareOfEdge;
      const scale = end + start > limit && end + start > 0 ? limit / (end + start) : 1;
      endZone[edge.index] = end * scale;
      startZone[edge.index] = start * scale;
    }
  };
  applyZones();

  const geometry: JunctionGeometry = {
    roadCount,
    junction,
    reserve: new Array<boolean>(network.nodes.length).fill(false),
    boxRadius: new Array<number>(network.nodes.length).fill(0),
    endZone,
    startZone,
    holdSetback: new Array<number>(network.edges.length).fill(0),
    waitOverlap: new Array<boolean>(network.edges.length).fill(false),
    movements: [],
    movementsByNode: network.nodes.map(() => []),
    movementKeys: new Map<number, number>(),
    conflictCache: new Map<number, boolean>(),
    edgeCount: network.edges.length,
    crossings: unnodedCrossings(network),
  };

  buildAllMovements(network, geometry);

  for (let pass = 0; pass < 3; pass += 1) {
    let adjusted = false;

    for (const node of network.nodes) {
      if (!junction[node.index]) {
        continue;
      }

      for (const approachIndex of node.incoming) {
        const approach = network.edges[approachIndex];

        if (!approach) {
          continue;
        }

        const shortfall = holdShortfall(geometry, node, approach);

        if (shortfall > 0) {
          endRaw[approachIndex] = (endRaw[approachIndex] ?? 0) + shortfall + 0.3;
          adjusted = true;
        }
      }
    }

    if (!adjusted) {
      break;
    }

    applyZones();
    buildAllMovements(network, geometry);
  }

  for (const node of network.nodes) {
    if (!junction[node.index]) {
      continue;
    }

    for (const approachIndex of node.incoming) {
      const approach = network.edges[approachIndex];

      if (approach) {
        const setback = holdSetbackFor(geometry, approach);
        const stopLine = approach.length - (geometry.endZone[approachIndex] ?? 0) - setback;
        geometry.holdSetback[approachIndex] = setback;
        geometry.waitOverlap[approachIndex] = holdClearance(geometry, approach, holdRearDistance(stopLine), true).downstream < obstacleMarginMetres;
      }
    }
  }

  for (const node of network.nodes) {
    let radius = 0;

    for (const edgeIndex of node.incoming) {
      radius = Math.max(radius, endZone[edgeIndex] ?? 0);
    }

    for (const edgeIndex of node.outgoing) {
      radius = Math.max(radius, startZone[edgeIndex] ?? 0);
    }

    geometry.boxRadius[node.index] = radius;
    geometry.reserve[node.index] = junction[node.index] === true || nodeHasConflict(geometry, node.index);
  }

  return geometry;
}

export function holdRearDistance(stopLine: number): number {
  const roomAhead = Math.max(0.25, stopLine - 0.25);
  const frontReach = Math.min(frontReachMetres, roomAhead);

  return Math.max(0.2, stopLine - frontReach);
}

export interface HoldClearance {
  downstream: number;
  upstream: number;
}

export function holdClearance(geometry: JunctionGeometry, approach: EdgeGeometry, rear: number, ownRoadTurns: boolean): HoldClearance {
  let downstream = Number.POSITIVE_INFINITY;
  let upstream = Number.POSITIVE_INFINITY;

  for (let lane = 0; lane < approach.laneOffsets.length; lane += 1) {
    const pose = poseWithOffset(approach, rear, laneOffsetOf(approach, lane));
    const cx = pose.x + Math.cos(pose.heading) * centreOffsetMetres;
    const cy = pose.y + Math.sin(pose.heading) * centreOffsetMetres;
    downstream = Math.min(
      downstream,
      nearestSweptGap(geometry, approach.toIndex, cx, cy, pose.heading, (movement) => movement.fromEdge === approach.index || (!ownRoadTurns && movement.toEdge === approach.oppositeIndex)),
    );
    upstream = Math.min(
      upstream,
      nearestSweptGap(geometry, approach.fromIndex, cx, cy, pose.heading, (movement) => movement.toEdge === approach.index || movement.fromEdge === approach.oppositeIndex),
    );
  }

  return { downstream, upstream };
}

function nearestSweptGap(geometry: JunctionGeometry, nodeIndex: number, x: number, y: number, heading: number, skip: (movement: Movement) => boolean): number {
  let nearest = Number.POSITIVE_INFINITY;

  for (const movementId of geometry.movementsByNode[nodeIndex] ?? []) {
    const movement = geometry.movements[movementId];

    if (!movement || movement.span <= 0 || movement.reversing || skip(movement)) {
      continue;
    }

    nearest = Math.min(nearest, sweepBodyGap(movement, x, y, heading));
  }

  return nearest;
}

function holdSetbackFor(geometry: JunctionGeometry, approach: EdgeGeometry): number {
  const stopLine = approach.length - (geometry.endZone[approach.index] ?? 0);

  if (stopLine < frontReachMetres + 1) {
    return 0;
  }

  const ownRoadTurns = approach.width >= narrowRoadMetres;
  const clearanceAt = (setback: number): HoldClearance => holdClearance(geometry, approach, holdRearDistance(stopLine - setback), ownRoadTurns);
  const unset = clearanceAt(0);

  if (unset.downstream >= obstacleMarginMetres) {
    return 0;
  }

  const limit = Math.max(0, stopLine - frontReachMetres - 1);
  const upstreamFloor = Math.min(obstacleMarginMetres, unset.upstream);
  const acceptable = (clearance: HoldClearance): boolean => clearance.downstream >= obstacleMarginMetres && clearance.upstream >= upstreamFloor - 1e-9;
  let fallback = 0;
  let fallbackScore = Math.min(unset.downstream, unset.upstream);

  for (let coarse = setbackCoarseStepMetres; coarse <= limit + setbackCoarseStepMetres - 1e-9; coarse += setbackCoarseStepMetres) {
    const setback = Math.min(coarse, limit);
    const clearance = clearanceAt(setback);

    if (acceptable(clearance)) {
      let found = setback;

      for (let finer = setback - setbackStepMetres; finer > setback - setbackCoarseStepMetres + 1e-9 && finer > 0; finer -= setbackStepMetres) {
        if (!acceptable(clearanceAt(finer))) {
          break;
        }

        found = finer;
      }

      const padded = Math.min(limit, found + holdSetbackMarginMetres);

      return acceptable(clearanceAt(padded)) ? padded : found;
    }

    if (clearance.upstream < upstreamFloor - 1e-9) {
      break;
    }

    const score = Math.min(clearance.downstream, clearance.upstream);

    if (score > fallbackScore) {
      fallbackScore = score;
      fallback = setback;
    }
  }

  return fallback;
}

function holdShortfall(geometry: JunctionGeometry, node: NodeGeometry, approach: EdgeGeometry): number {
  const stopLine = approach.length - (geometry.endZone[approach.index] ?? 0);

  if (stopLine < frontReachMetres + 1) {
    return 0;
  }

  const hold = holdRearDistance(stopLine);
  let worst = 0;

  for (let lane = 0; lane < approach.laneOffsets.length; lane += 1) {
    const rear = poseWithOffset(approach, hold, laneOffsetOf(approach, lane));
    const cx = rear.x + Math.cos(rear.heading) * centreOffsetMetres;
    const cy = rear.y + Math.sin(rear.heading) * centreOffsetMetres;

    for (const movementId of geometry.movementsByNode[node.index] ?? []) {
      const movement = geometry.movements[movementId];

      if (!movement || movement.fromEdge === approach.index || movement.span <= 0) {
        continue;
      }

      for (let index = 0; index < movement.px.length; index += 1) {
        const heading = movement.ph[index] ?? 0;
        const mx = (movement.px[index] ?? 0) + Math.cos(heading) * centreOffsetMetres;
        const my = (movement.py[index] ?? 0) + Math.sin(heading) * centreOffsetMetres;
        const distance = Math.hypot(mx - cx, my - cy);

        if (distance < holdClearanceMetres) {
          worst = Math.max(worst, holdClearanceMetres - distance);
        }
      }
    }
  }

  return worst;
}

function nodeHasConflict(geometry: JunctionGeometry, nodeIndex: number): boolean {
  const list = geometry.movementsByNode[nodeIndex] ?? [];

  const usable = list.filter((id) => geometry.movements[id]?.reversing !== true);

  for (let first = 0; first < usable.length; first += 1) {
    for (let second = first + 1; second < usable.length; second += 1) {
      if (movementsConflict(geometry, usable[first] ?? -1, usable[second] ?? -1)) {
        return true;
      }
    }
  }

  return false;
}

function buildAllMovements(network: RoadNetwork, geometry: JunctionGeometry): void {
  geometry.movements = [];
  geometry.movementsByNode = network.nodes.map(() => []);
  geometry.movementKeys.clear();
  geometry.conflictCache.clear();

  for (const node of network.nodes) {
    const isJunction = geometry.junction[node.index] === true;

    for (const fromIndex of node.incoming) {
      const from = network.edges[fromIndex];

      if (!from) {
        continue;
      }

      for (const toIndex of node.outgoing) {
        const to = network.edges[toIndex];

        if (!to || toIndex === fromIndex) {
          continue;
        }

        const turn = turnKind(from.endHeading, to.startHeading);
        const reversing = toIndex === from.oppositeIndex || turn === 'u-turn';
        const laneCount = from.laneOffsets.length;

        for (let lane = 0; lane < laneCount; lane += 1) {
          let toLane = kerbMappedLane(from, lane, to);
          let allowed = true;

          if (isJunction) {
            if (turn === 'right') {
              toLane = to.laneOffsets.length - 1;
              allowed = laneCount === 1 || lane === laneCount - 1;
            } else if (turn === 'left' || turn === 'u-turn') {
              toLane = 0;
              allowed = laneCount === 1 || lane === 0;
            }
          }

          const id = geometry.movements.length;
          geometry.movements.push(
            buildMovement(id, node.index, from, lane, to, toLane, turn, allowed, reversing, geometry.endZone[fromIndex] ?? 0, geometry.startZone[toIndex] ?? 0),
          );
          geometry.movementsByNode[node.index]?.push(id);
          geometry.movementKeys.set(movementKey(geometry, fromIndex, lane, toIndex), id);
        }
      }
    }
  }
}

function buildMovement(
  id: number,
  nodeIndex: number,
  from: EdgeGeometry,
  fromLane: number,
  to: EdgeGeometry,
  toLane: number,
  turn: TurnKind,
  allowed: boolean,
  reversing: boolean,
  fromZone: number,
  toZone: number,
): Movement {
  const span = fromZone + toZone;
  const fromOffset = laneOffsetOf(from, fromLane);
  const toOffset = laneOffsetOf(to, toLane);
  const start = poseWithOffset(from, from.length - fromZone, fromOffset);
  const end = poseWithOffset(to, toZone, toOffset);
  const count = span > 0 ? Math.max(2, Math.ceil(span / sampleSpacingMetres) + 1) : 0;
  const px = new Float64Array(count);
  const py = new Float64Array(count);
  const ph = new Float64Array(count);
  const chord = Math.hypot(end.x - start.x, end.y - start.y);
  const reach = Math.max(0.45 * chord, 0.25 * span);
  const c0x = start.x + Math.cos(start.heading) * reach;
  const c0y = start.y + Math.sin(start.heading) * reach;
  const c1x = end.x - Math.cos(end.heading) * reach;
  const c1y = end.y - Math.sin(end.heading) * reach;
  let lastHeading = start.heading;

  for (let index = 0; index < count; index += 1) {
    const u = count === 1 ? 0 : index / (count - 1);
    const v = 1 - u;
    px[index] = v * v * v * start.x + 3 * v * v * u * c0x + 3 * v * u * u * c1x + u * u * u * end.x;
    py[index] = v * v * v * start.y + 3 * v * v * u * c0y + 3 * v * u * u * c1y + u * u * u * end.y;
    const dx = 3 * v * v * (c0x - start.x) + 6 * v * u * (c1x - c0x) + 3 * u * u * (end.x - c1x);
    const dy = 3 * v * v * (c0y - start.y) + 6 * v * u * (c1y - c0y) + 3 * u * u * (end.y - c1y);
    const heading = Math.hypot(dx, dy) > 1e-6 ? Math.atan2(dy, dx) : lastHeading;
    ph[index] = heading;
    lastHeading = heading;
  }

  const sweepX: number[] = [];
  const sweepY: number[] = [];
  const pushRear = (x: number, y: number, heading: number): void => {
    sweepX.push(x + Math.cos(heading) * centreOffsetMetres);
    sweepY.push(y + Math.sin(heading) * centreOffsetMetres);
  };
  const laneStart = Math.max(0, from.length - fromZone - frontReachMetres);

  for (let distance = laneStart; distance < from.length - fromZone; distance += sampleSpacingMetres) {
    const pose = poseWithOffset(from, distance, fromOffset);
    pushRear(pose.x, pose.y, pose.heading);
  }

  if (count > 0) {
    for (let index = 0; index < count; index += 1) {
      pushRear(px[index] ?? 0, py[index] ?? 0, ph[index] ?? 0);
    }
  } else {
    pushRear(start.x, start.y, start.heading);
  }

  const laneEnd = Math.min(to.length, toZone + exitClearMetres);

  for (let distance = toZone; distance <= laneEnd + 1e-6; distance += sampleSpacingMetres) {
    const pose = poseWithOffset(to, distance, toOffset);
    pushRear(pose.x, pose.y, pose.heading);
  }

  let minX = Number.POSITIVE_INFINITY;
  let minY = Number.POSITIVE_INFINITY;
  let maxX = Number.NEGATIVE_INFINITY;
  let maxY = Number.NEGATIVE_INFINITY;

  for (let index = 0; index < sweepX.length; index += 1) {
    const x = sweepX[index] ?? 0;
    const y = sweepY[index] ?? 0;
    minX = Math.min(minX, x);
    minY = Math.min(minY, y);
    maxX = Math.max(maxX, x);
    maxY = Math.max(maxY, y);
  }

  return {
    id,
    nodeIndex,
    fromEdge: from.index,
    fromLane,
    toEdge: to.index,
    toLane,
    turn,
    allowed,
    reversing,
    fromZone,
    toZone,
    span,
    px,
    py,
    ph,
    sweepX: Float64Array.from(sweepX),
    sweepY: Float64Array.from(sweepY),
    minX,
    minY,
    maxX,
    maxY,
  };
}

function computeConflict(first: Movement, second: Movement): boolean {
  if (first.fromEdge === second.fromEdge && first.fromLane === second.fromLane) {
    return false;
  }

  if (
    first.minX - conflictMetres > second.maxX ||
    second.minX - conflictMetres > first.maxX ||
    first.minY - conflictMetres > second.maxY ||
    second.minY - conflictMetres > first.maxY
  ) {
    return false;
  }

  const limit = conflictMetres * conflictMetres;

  for (let left = 0; left < first.sweepX.length; left += 1) {
    const x = first.sweepX[left] ?? 0;
    const y = first.sweepY[left] ?? 0;

    for (let right = 0; right < second.sweepX.length; right += 1) {
      const dx = (second.sweepX[right] ?? 0) - x;
      const dy = (second.sweepY[right] ?? 0) - y;

      if (dx * dx + dy * dy < limit) {
        return true;
      }
    }
  }

  return false;
}

function unnodedCrossings(network: RoadNetwork): Crossing[] {
  const crossings: Crossing[] = [];
  const roads = network.edges.filter((edge) => edge.oppositeIndex < 0 || edge.index < edge.oppositeIndex);

  for (let first = 0; first < roads.length; first += 1) {
    const a = roads[first];

    if (!a) {
      continue;
    }

    for (let second = first + 1; second < roads.length; second += 1) {
      const b = roads[second];

      if (!b || a.fromIndex === b.fromIndex || a.fromIndex === b.toIndex || a.toIndex === b.fromIndex || a.toIndex === b.toIndex) {
        continue;
      }

      const point = polylineIntersection(a, b);

      if (point) {
        crossings.push({
          x: point.x,
          y: point.y,
          entries: [...crossingEntries(network, a, 0, b.width, point), ...crossingEntries(network, b, 1, a.width, point)],
        });
      }
    }
  }

  return crossings;
}

function crossingEntries(network: RoadNetwork, road: EdgeGeometry, group: number, otherWidth: number, point: { x: number; y: number }): CrossingEntry[] {
  const directed = [road, network.edges[road.oppositeIndex]].filter((edge): edge is EdgeGeometry => edge !== undefined);
  const reach = otherWidth / 2 + crossingMarginMetres;

  return directed.map((edge) => {
    const at = projectOntoEdge(edge, point.x, point.y).distance;

    return {
      edge: edge.index,
      road: group,
      hold: at - reach - frontReachMetres,
      clear: at + reach + rearOverhangMetres,
      enter: at - reach,
      exit: at + reach,
    };
  });
}

function polylineIntersection(a: EdgeGeometry, b: EdgeGeometry): { x: number; y: number } | null {
  for (let i = 1; i < a.pointX.length; i += 1) {
    const px = a.pointX[i - 1] ?? 0;
    const py = a.pointY[i - 1] ?? 0;
    const qx = a.pointX[i] ?? px;
    const qy = a.pointY[i] ?? py;

    for (let j = 1; j < b.pointX.length; j += 1) {
      const rx = b.pointX[j - 1] ?? 0;
      const ry = b.pointY[j - 1] ?? 0;
      const sx = b.pointX[j] ?? rx;
      const sy = b.pointY[j] ?? ry;
      const denominator = (qx - px) * (sy - ry) - (qy - py) * (sx - rx);

      if (Math.abs(denominator) < 1e-9) {
        continue;
      }

      const t = ((rx - px) * (sy - ry) - (ry - py) * (sx - rx)) / denominator;
      const u = ((rx - px) * (qy - py) - (ry - py) * (qx - px)) / denominator;

      if (t > 0 && t < 1 && u > 0 && u < 1) {
        return { x: px + (qx - px) * t, y: py + (qy - py) * t };
      }
    }
  }

  return null;
}
