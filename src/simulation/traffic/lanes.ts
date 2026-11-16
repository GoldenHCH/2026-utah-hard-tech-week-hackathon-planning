import type { HighwayType, WorldEdge } from '../types';
import type { World } from '../world';

export interface LanePoint {
  x: number;
  y: number;
  heading: number;
}

export interface EdgeProjection {
  edgeIndex: number;
  distance: number;
  offset: number;
  heading: number;
  lateral: number;
}

export type TurnKind = 'straight' | 'left' | 'right' | 'u-turn';

export interface EdgeGeometry {
  id: number;
  index: number;
  fromNodeId: number;
  toNodeId: number;
  fromIndex: number;
  toIndex: number;
  highway: HighwayType;
  oneWay: boolean;
  width: number;
  laneCount: number;
  length: number;
  speedLimitMps: number;
  desiredSpeedMps: number;
  laneOffsets: number[];
  oppositeIndex: number;
  pointX: number[];
  pointY: number[];
  cumulative: number[];
  startHeading: number;
  endHeading: number;
  outgoing: number[];
}

export interface NodeGeometry {
  id: number;
  index: number;
  x: number;
  y: number;
  incoming: number[];
  outgoing: number[];
}

export interface RoadNetwork {
  edges: EdgeGeometry[];
  nodes: NodeGeometry[];
  edgeIndexById: Map<number, number>;
  nodeIndexById: Map<number, number>;
  grid: Map<string, number[]>;
  gridSize: number;
}

const speedLimitMpsByHighway: Record<HighwayType, number> = {
  primary: 13.4,
  secondary: 13.4,
  tertiary: 11.2,
  residential: 8.9,
  unclassified: 8.9,
};

const gridCellMetres = 40;
const turnRadians = (30 * Math.PI) / 180;
const uTurnRadians = (120 * Math.PI) / 180;
const defaultTwoWayOffsetMetres = 1.75;

export function wrapAngle(angle: number): number {
  let wrapped = angle;

  while (wrapped > Math.PI) {
    wrapped -= Math.PI * 2;
  }

  while (wrapped < -Math.PI) {
    wrapped += Math.PI * 2;
  }

  return wrapped;
}

export function clamp(value: number, minimum: number, maximum: number): number {
  return Math.min(maximum, Math.max(minimum, value));
}

export function travelLaneCenterOffsets(laneCount: number, width: number, oneWay: boolean): number[] {
  if (laneCount < 1 || width <= 0) {
    return [oneWay ? 0 : defaultTwoWayOffsetMetres];
  }

  const laneWidth = width / laneCount;
  const firstTravelLane = oneWay ? 0 : Math.ceil(laneCount / 2);
  const offsets: number[] = [];

  for (let lane = firstTravelLane; lane < laneCount; lane += 1) {
    offsets.push(-width / 2 + laneWidth * (lane + 0.5));
  }

  if (offsets.length === 0) {
    return [width / 4];
  }

  return offsets;
}

export function turnKind(fromHeading: number, toHeading: number): TurnKind {
  const change = wrapAngle(toHeading - fromHeading);

  if (Math.abs(change) > uTurnRadians) {
    return 'u-turn';
  }

  if (change > turnRadians) {
    return 'left';
  }

  if (change < -turnRadians) {
    return 'right';
  }

  return 'straight';
}

export function headingsAlign(first: number, second: number, toleranceRadians: number): boolean {
  return Math.abs(wrapAngle(first - second)) <= toleranceRadians;
}

export function headingsOppose(first: number, second: number, toleranceRadians: number): boolean {
  const difference = Math.abs(wrapAngle(first - second));

  return difference >= Math.PI - toleranceRadians;
}

export function buildRoadNetwork(world: World): RoadNetwork {
  const nodeIndexById = new Map<number, number>();
  const nodes: NodeGeometry[] = world.data.nodes.map((node, index) => {
    nodeIndexById.set(node.id, index);

    return {
      id: node.id,
      index,
      x: node.x,
      y: node.y,
      incoming: [],
      outgoing: [],
    };
  });
  const edgeIndexById = new Map<number, number>();
  const edges: EdgeGeometry[] = world.data.edges.map((edge, index) => {
    edgeIndexById.set(edge.id, index);

    return geometryForEdge(edge, index, nodeIndexById);
  });

  for (const edge of edges) {
    const oppositeId = world.data.edges[edge.index]?.oppositeEdgeId;
    edge.oppositeIndex = oppositeId === undefined ? -1 : (edgeIndexById.get(oppositeId) ?? -1);
    const fromNode = nodes[edge.fromIndex];
    const toNode = nodes[edge.toIndex];

    if (fromNode) {
      fromNode.outgoing.push(edge.index);
    }

    if (toNode) {
      toNode.incoming.push(edge.index);
    }
  }

  for (const edge of edges) {
    const destination = nodes[edge.toIndex];
    edge.outgoing = destination ? destination.outgoing.slice() : [];
  }

  return {
    edges,
    nodes,
    edgeIndexById,
    nodeIndexById,
    grid: buildEdgeGrid(edges),
    gridSize: gridCellMetres,
  };
}

export function sampleCenterline(edge: EdgeGeometry, distance: number): LanePoint {
  const pointCount = edge.pointX.length;

  if (pointCount === 0) {
    return { x: 0, y: 0, heading: edge.startHeading };
  }

  const firstX = edge.pointX[0] ?? 0;
  const firstY = edge.pointY[0] ?? 0;

  if (pointCount === 1 || edge.cumulative.length < 2) {
    return { x: firstX, y: firstY, heading: edge.startHeading };
  }

  const clamped = clamp(distance, 0, edge.length);

  for (let index = 1; index < edge.cumulative.length; index += 1) {
    const endDistance = edge.cumulative[index] ?? edge.length;

    if (clamped > endDistance && index < edge.cumulative.length - 1) {
      continue;
    }

    const startDistance = edge.cumulative[index - 1] ?? 0;
    const startX = edge.pointX[index - 1] ?? firstX;
    const startY = edge.pointY[index - 1] ?? firstY;
    const endX = edge.pointX[index] ?? startX;
    const endY = edge.pointY[index] ?? startY;
    const span = endDistance - startDistance;
    const fraction = span < 1e-6 ? 0 : (clamped - startDistance) / span;
    const heading = Math.atan2(endY - startY, endX - startX);

    return {
      x: startX + (endX - startX) * fraction,
      y: startY + (endY - startY) * fraction,
      heading: Number.isFinite(heading) ? heading : edge.endHeading,
    };
  }

  const lastX = edge.pointX[pointCount - 1] ?? firstX;
  const lastY = edge.pointY[pointCount - 1] ?? firstY;

  return { x: lastX, y: lastY, heading: edge.endHeading };
}

export function poseWithOffset(edge: EdgeGeometry, distance: number, offset: number): LanePoint {
  const center = sampleCenterline(edge, distance);

  return {
    x: center.x + Math.sin(center.heading) * offset,
    y: center.y - Math.cos(center.heading) * offset,
    heading: center.heading,
  };
}

export function poseOnLane(edge: EdgeGeometry, distance: number, laneIndex: number): LanePoint {
  const offset = edge.laneOffsets[laneIndex] ?? edge.laneOffsets[edge.laneOffsets.length - 1] ?? 0;

  return poseWithOffset(edge, distance, offset);
}

export function nearestTravelLane(edge: EdgeGeometry, offset: number): number {
  let bestIndex = 0;
  let bestDistance = Number.POSITIVE_INFINITY;

  for (let lane = 0; lane < edge.laneOffsets.length; lane += 1) {
    const laneOffset = edge.laneOffsets[lane] ?? 0;
    const difference = Math.abs(laneOffset - offset);

    if (difference < bestDistance) {
      bestDistance = difference;
      bestIndex = lane;
    }
  }

  return bestIndex;
}

export function projectOntoEdge(edge: EdgeGeometry, x: number, y: number): EdgeProjection {
  let bestDistance = 0;
  let bestOffset = 0;
  let bestHeading = edge.startHeading;
  let bestLateral = Number.POSITIVE_INFINITY;
  let travelled = 0;

  for (let index = 1; index < edge.pointX.length; index += 1) {
    const startX = edge.pointX[index - 1] ?? 0;
    const startY = edge.pointY[index - 1] ?? 0;
    const endX = edge.pointX[index] ?? startX;
    const endY = edge.pointY[index] ?? startY;
    const segmentX = endX - startX;
    const segmentY = endY - startY;
    const segmentLength = Math.hypot(segmentX, segmentY);

    if (segmentLength < 1e-6) {
      continue;
    }

    const fraction = clamp(((x - startX) * segmentX + (y - startY) * segmentY) / (segmentLength * segmentLength), 0, 1);
    const closestX = startX + segmentX * fraction;
    const closestY = startY + segmentY * fraction;
    const heading = Math.atan2(segmentY, segmentX);
    const offset = (x - closestX) * Math.sin(heading) + (y - closestY) * -Math.cos(heading);
    const lateral = Math.hypot(x - closestX, y - closestY);

    if (lateral < bestLateral) {
      bestLateral = lateral;
      bestOffset = offset;
      bestHeading = heading;
      bestDistance = travelled + segmentLength * fraction;
    }

    travelled += segmentLength;
  }

  return {
    edgeIndex: edge.index,
    distance: bestDistance,
    offset: bestOffset,
    heading: bestHeading,
    lateral: bestLateral,
  };
}

export function projectOntoNetwork(
  network: RoadNetwork,
  x: number,
  y: number,
  heading: number,
  respectHeading: boolean,
): EdgeProjection | null {
  const cellX = Math.floor(x / network.gridSize);
  const cellY = Math.floor(y / network.gridSize);
  let best: EdgeProjection | null = null;

  for (let offsetX = -1; offsetX <= 1; offsetX += 1) {
    for (let offsetY = -1; offsetY <= 1; offsetY += 1) {
      const bucket = network.grid.get(`${cellX + offsetX},${cellY + offsetY}`);

      if (!bucket) {
        continue;
      }

      for (const edgeIndex of bucket) {
        const edge = network.edges[edgeIndex];

        if (!edge) {
          continue;
        }

        const projection = projectOntoEdge(edge, x, y);

        if (projection.lateral > edge.width / 2 + 2.5) {
          continue;
        }

        if (respectHeading && !headingsAlign(projection.heading, heading, (55 * Math.PI) / 180)) {
          continue;
        }

        if (!best || projection.lateral < best.lateral) {
          best = projection;
        }
      }
    }
  }

  return best;
}

function geometryForEdge(edge: WorldEdge, index: number, nodeIndexById: Map<number, number>): EdgeGeometry {
  const pointX: number[] = [];
  const pointY: number[] = [];

  for (const point of edge.points) {
    const x = point[0];
    const y = point[1];
    const last = pointX.length - 1;

    if (last >= 0 && pointX[last] === x && pointY[last] === y) {
      continue;
    }

    pointX.push(x);
    pointY.push(y);
  }

  const cumulative: number[] = [0];
  let length = 0;

  for (let pointIndex = 1; pointIndex < pointX.length; pointIndex += 1) {
    const startX = pointX[pointIndex - 1] ?? 0;
    const startY = pointY[pointIndex - 1] ?? 0;
    const endX = pointX[pointIndex] ?? startX;
    const endY = pointY[pointIndex] ?? startY;
    length += Math.hypot(endX - startX, endY - startY);
    cumulative.push(length);
  }

  const oneWay = edge.oppositeEdgeId === undefined;
  const speedLimit = speedLimitMpsByHighway[edge.highway];

  return {
    id: edge.id,
    index,
    fromNodeId: edge.from,
    toNodeId: edge.to,
    fromIndex: nodeIndexById.get(edge.from) ?? 0,
    toIndex: nodeIndexById.get(edge.to) ?? 0,
    highway: edge.highway,
    oneWay,
    width: edge.width,
    laneCount: edge.lanes,
    length,
    speedLimitMps: speedLimit,
    desiredSpeedMps: Math.min(speedLimit, 13),
    laneOffsets: travelLaneCenterOffsets(edge.lanes, edge.width, oneWay),
    oppositeIndex: -1,
    pointX,
    pointY,
    cumulative,
    startHeading: headingAlong(pointX, pointY, true),
    endHeading: headingAlong(pointX, pointY, false),
    outgoing: [],
  };
}

function headingAlong(pointX: number[], pointY: number[], fromStart: boolean): number {
  if (fromStart) {
    for (let index = 1; index < pointX.length; index += 1) {
      const startX = pointX[index - 1] ?? 0;
      const startY = pointY[index - 1] ?? 0;
      const endX = pointX[index] ?? startX;
      const endY = pointY[index] ?? startY;

      if (Math.hypot(endX - startX, endY - startY) > 0.05) {
        return Math.atan2(endY - startY, endX - startX);
      }
    }
  } else {
    for (let index = pointX.length - 1; index > 0; index -= 1) {
      const startX = pointX[index - 1] ?? 0;
      const startY = pointY[index - 1] ?? 0;
      const endX = pointX[index] ?? startX;
      const endY = pointY[index] ?? startY;

      if (Math.hypot(endX - startX, endY - startY) > 0.05) {
        return Math.atan2(endY - startY, endX - startX);
      }
    }
  }

  return 0;
}

function buildEdgeGrid(edges: EdgeGeometry[]): Map<string, number[]> {
  const grid = new Map<string, number[]>();

  for (const edge of edges) {
    const seen = new Set<string>();

    for (let index = 0; index < edge.pointX.length; index += 1) {
      const x = edge.pointX[index] ?? 0;
      const y = edge.pointY[index] ?? 0;
      addGridCell(grid, seen, edge.index, x, y);

      const nextX = edge.pointX[index + 1];
      const nextY = edge.pointY[index + 1];

      if (nextX === undefined || nextY === undefined) {
        continue;
      }

      const span = Math.hypot(nextX - x, nextY - y);
      const steps = Math.ceil(span / gridCellMetres);

      for (let step = 1; step < steps; step += 1) {
        const fraction = step / steps;
        addGridCell(grid, seen, edge.index, x + (nextX - x) * fraction, y + (nextY - y) * fraction);
      }
    }
  }

  return grid;
}

function addGridCell(grid: Map<string, number[]>, seen: Set<string>, edgeIndex: number, x: number, y: number): void {
  const key = `${Math.floor(x / gridCellMetres)},${Math.floor(y / gridCellMetres)}`;

  if (seen.has(key)) {
    return;
  }

  seen.add(key);
  const bucket = grid.get(key);

  if (bucket) {
    bucket.push(edgeIndex);
  } else {
    grid.set(key, [edgeIndex]);
  }
}
