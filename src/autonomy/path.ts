import { clamp, pointAlongPolyline, polylineLength, projectOntoPolyline, slicePolyline, wrapAngle } from './geometry';
import { indexGraph } from './planner';
import type {
  IDrivablePath,
  IPathBuildOptions,
  IPathPoint,
  IPoint,
  IPose,
  IRoadEdge,
  IRoadGraph,
  IRoadLocation,
  ITripFound,
} from './types';

interface IOffsetSegment {
  startX: number;
  startY: number;
  endX: number;
  endY: number;
  directionX: number;
  directionY: number;
  offsetMeters: number;
  speedLimitMps: number;
}

interface IDenseVertex {
  x: number;
  y: number;
  speedLimitMps: number;
}

export const defaultPathBuildOptions: IPathBuildOptions = {
  startDistanceMeters: 0,
  endDistanceMeters: Number.POSITIVE_INFINITY,
  laneOffsetMeters: 1.75,
  cornerRadiusMeters: 7,
  sampleSpacingMeters: 1,
};

const minimumSegmentMeters = 0.05;
const duplicateVertexMeters = 0.5;
const straightJoinSine = 0.02;
const arcSampleMeters = 0.25;

export function buildDrivablePath(
  graph: IRoadGraph,
  edgeIds: string[],
  overrides: Partial<IPathBuildOptions> = {},
): IDrivablePath {
  const options: IPathBuildOptions = { ...defaultPathBuildOptions, ...overrides };
  const index = indexGraph(graph);
  const edges = edgeIds
    .map((edgeId) => index.edgesById.get(edgeId))
    .filter((edge): edge is IRoadEdge => edge !== undefined);
  const segments = collectOffsetSegments(edges, options);
  const firstSegment = segments[0];

  if (!firstSegment) {
    return { points: [], totalLengthMeters: 0 };
  }

  const corners = dropNearDuplicates(joinSegments(segments));
  const dense = filletCorners(corners, options.cornerRadiusMeters);

  return resamplePath(dense, options.sampleSpacingMeters, Math.atan2(firstSegment.directionY, firstSegment.directionX));
}

export function buildTripPath(
  graph: IRoadGraph,
  trip: ITripFound,
  overrides: Partial<IPathBuildOptions> = {},
): IDrivablePath {
  return buildDrivablePath(graph, trip.edgeIds, {
    ...overrides,
    startDistanceMeters: trip.startDistanceMeters,
    endDistanceMeters: trip.endDistanceMeters,
  });
}

export function poseAtLocation(
  graph: IRoadGraph,
  location: IRoadLocation,
  laneOffsetMeters: number = defaultPathBuildOptions.laneOffsetMeters,
): IPose {
  const edge = indexGraph(graph).edgesById.get(location.edgeId);

  if (!edge) {
    return { x: 0, y: 0, heading: 0 };
  }

  const edgeLength = polylineLength(edge.points);
  const distance = clamp(location.distanceAlongEdgeMeters, 0, edgeLength);
  const center = pointAlongPolyline(edge.points, distance);
  const ahead = pointAlongPolyline(edge.points, Math.min(edgeLength, distance + 0.5));
  const behind = pointAlongPolyline(edge.points, Math.max(0, distance - 0.5));
  const heading = Math.atan2(ahead.y - behind.y, ahead.x - behind.x);
  const offsetMeters = edge.isOneWay ? 0 : laneOffsetMeters;

  return {
    x: center.x + Math.sin(heading) * offsetMeters,
    y: center.y - Math.cos(heading) * offsetMeters,
    heading,
  };
}

export function locateOnEdge(graph: IRoadGraph, edgeId: string, position: IPoint): IRoadLocation {
  const edge = indexGraph(graph).edgesById.get(edgeId);

  return { edgeId, distanceAlongEdgeMeters: edge ? projectOntoPolyline(edge.points, position) : 0 };
}

function collectOffsetSegments(edges: IRoadEdge[], options: IPathBuildOptions): IOffsetSegment[] {
  const segments: IOffsetSegment[] = [];

  edges.forEach((edge, edgeIndex) => {
    const isFirstEdge = edgeIndex === 0;
    const isLastEdge = edgeIndex === edges.length - 1;
    const edgeLength = polylineLength(edge.points);
    const fromDistance = isFirstEdge ? clamp(options.startDistanceMeters, 0, edgeLength) : 0;
    const toDistance = isLastEdge ? clamp(options.endDistanceMeters, fromDistance, edgeLength) : edgeLength;
    const points = isFirstEdge || isLastEdge ? slicePolyline(edge.points, fromDistance, toDistance) : edge.points;
    const offsetMeters = edge.isOneWay ? 0 : options.laneOffsetMeters;

    for (let i = 1; i < points.length; i++) {
      const start = points[i - 1];
      const end = points[i];

      if (!start || !end) {
        continue;
      }

      const segmentLength = Math.hypot(end.x - start.x, end.y - start.y);

      if (segmentLength < minimumSegmentMeters) {
        continue;
      }

      const directionX = (end.x - start.x) / segmentLength;
      const directionY = (end.y - start.y) / segmentLength;
      const rightX = directionY;
      const rightY = -directionX;
      segments.push({
        startX: start.x + rightX * offsetMeters,
        startY: start.y + rightY * offsetMeters,
        endX: end.x + rightX * offsetMeters,
        endY: end.y + rightY * offsetMeters,
        directionX,
        directionY,
        offsetMeters,
        speedLimitMps: edge.speedLimitMps,
      });
    }
  });

  return segments;
}

function joinSegments(segments: IOffsetSegment[]): IDenseVertex[] {
  const first = segments[0];
  const last = segments[segments.length - 1];

  if (!first || !last) {
    return [];
  }

  const vertices: IDenseVertex[] = [{ x: first.startX, y: first.startY, speedLimitMps: first.speedLimitMps }];

  for (let i = 0; i < segments.length - 1; i++) {
    const incoming = segments[i];
    const outgoing = segments[i + 1];

    if (!incoming || !outgoing) {
      continue;
    }

    const turnSine = incoming.directionX * outgoing.directionY - incoming.directionY * outgoing.directionX;
    const turnCosine = incoming.directionX * outgoing.directionX + incoming.directionY * outgoing.directionY;
    const sameLane = Math.abs(incoming.offsetMeters - outgoing.offsetMeters) < 1e-6;

    if (Math.abs(turnSine) < straightJoinSine) {
      if (turnCosine > 0 && sameLane) {
        vertices.push({
          x: (incoming.endX + outgoing.startX) / 2,
          y: (incoming.endY + outgoing.startY) / 2,
          speedLimitMps: outgoing.speedLimitMps,
        });
        continue;
      }

      vertices.push({ x: incoming.endX, y: incoming.endY, speedLimitMps: Math.min(incoming.speedLimitMps, outgoing.speedLimitMps) });
      vertices.push({ x: outgoing.startX, y: outgoing.startY, speedLimitMps: outgoing.speedLimitMps });
      continue;
    }

    const alongIncoming =
      ((outgoing.startX - incoming.startX) * outgoing.directionY - (outgoing.startY - incoming.startY) * outgoing.directionX) /
      turnSine;
    vertices.push({
      x: incoming.startX + incoming.directionX * alongIncoming,
      y: incoming.startY + incoming.directionY * alongIncoming,
      speedLimitMps: outgoing.speedLimitMps,
    });
  }

  vertices.push({ x: last.endX, y: last.endY, speedLimitMps: last.speedLimitMps });

  return vertices;
}

function dropNearDuplicates(vertices: IDenseVertex[]): IDenseVertex[] {
  const kept: IDenseVertex[] = [];

  for (const vertex of vertices) {
    const previous = kept[kept.length - 1];

    if (previous && Math.hypot(vertex.x - previous.x, vertex.y - previous.y) < duplicateVertexMeters) {
      previous.speedLimitMps = Math.min(previous.speedLimitMps, vertex.speedLimitMps);
      continue;
    }

    kept.push({ ...vertex });
  }

  const finalVertex = vertices[vertices.length - 1];
  const lastKept = kept[kept.length - 1];

  if (finalVertex && lastKept && kept.length > 1) {
    lastKept.x = finalVertex.x;
    lastKept.y = finalVertex.y;
  }

  return kept;
}

function filletCorners(corners: IDenseVertex[], cornerRadiusMeters: number): IDenseVertex[] {
  const first = corners[0];
  const last = corners[corners.length - 1];

  if (!first || !last || corners.length < 3) {
    return corners;
  }

  const dense: IDenseVertex[] = [first];

  for (let i = 1; i < corners.length - 1; i++) {
    const previous = corners[i - 1];
    const corner = corners[i];
    const next = corners[i + 1];

    if (!previous || !corner || !next) {
      continue;
    }

    const incomingLength = Math.hypot(corner.x - previous.x, corner.y - previous.y);
    const outgoingLength = Math.hypot(next.x - corner.x, next.y - corner.y);
    const incomingX = (corner.x - previous.x) / incomingLength;
    const incomingY = (corner.y - previous.y) / incomingLength;
    const outgoingX = (next.x - corner.x) / outgoingLength;
    const outgoingY = (next.y - corner.y) / outgoingLength;
    const turnAngle = Math.atan2(
      incomingX * outgoingY - incomingY * outgoingX,
      incomingX * outgoingX + incomingY * outgoingY,
    );

    if (Math.abs(turnAngle) < 0.01 || Math.abs(turnAngle) > Math.PI - 0.05) {
      dense.push(corner);
      continue;
    }

    const halfTurnTangent = Math.tan(Math.abs(turnAngle) / 2);
    const incomingAllowance = i === 1 ? incomingLength : incomingLength / 2;
    const outgoingAllowance = i === corners.length - 2 ? outgoingLength : outgoingLength / 2;
    const tangentLength = Math.min(cornerRadiusMeters * halfTurnTangent, incomingAllowance, outgoingAllowance);
    const arcRadius = tangentLength / halfTurnTangent;
    const turnSide = Math.sign(turnAngle);
    const arcStartX = corner.x - incomingX * tangentLength;
    const arcStartY = corner.y - incomingY * tangentLength;
    const centerX = arcStartX - incomingY * arcRadius * turnSide;
    const centerY = arcStartY + incomingX * arcRadius * turnSide;
    const startAngle = Math.atan2(arcStartY - centerY, arcStartX - centerX);
    const stepCount = Math.max(2, Math.ceil((arcRadius * Math.abs(turnAngle)) / arcSampleMeters));
    const arcSpeedLimit = Math.min(previous.speedLimitMps, corner.speedLimitMps);

    for (let step = 0; step <= stepCount; step++) {
      const angle = startAngle + (turnAngle * step) / stepCount;
      dense.push({
        x: centerX + arcRadius * Math.cos(angle),
        y: centerY + arcRadius * Math.sin(angle),
        speedLimitMps: step === stepCount ? corner.speedLimitMps : arcSpeedLimit,
      });
    }
  }

  dense.push(last);

  return dense;
}

function resamplePath(dense: IDenseVertex[], spacingMeters: number, fallbackHeading: number): IDrivablePath {
  const cumulative: number[] = [0];

  for (let i = 1; i < dense.length; i++) {
    const previous = dense[i - 1];
    const current = dense[i];
    const travelled = cumulative[i - 1] ?? 0;
    cumulative.push(previous && current ? travelled + Math.hypot(current.x - previous.x, current.y - previous.y) : travelled);
  }

  const totalLengthMeters = cumulative[cumulative.length - 1] ?? 0;
  const sampleCount = Math.max(1, Math.round(totalLengthMeters / spacingMeters));
  const positions: IDenseVertex[] = [];
  let segmentIndex = 0;

  for (let sample = 0; sample <= sampleCount; sample++) {
    const distance = (totalLengthMeters * sample) / sampleCount;

    while (segmentIndex < dense.length - 2 && (cumulative[segmentIndex + 1] ?? 0) < distance) {
      segmentIndex++;
    }

    const start = dense[segmentIndex];
    const end = dense[Math.min(segmentIndex + 1, dense.length - 1)];

    if (!start || !end) {
      continue;
    }

    const segmentStartDistance = cumulative[segmentIndex] ?? 0;
    const segmentLength = (cumulative[segmentIndex + 1] ?? segmentStartDistance) - segmentStartDistance;
    const fraction = segmentLength > 1e-9 ? clamp((distance - segmentStartDistance) / segmentLength, 0, 1) : 0;
    positions.push({
      x: start.x + (end.x - start.x) * fraction,
      y: start.y + (end.y - start.y) * fraction,
      speedLimitMps: start.speedLimitMps,
    });
  }

  const points: IPathPoint[] = positions.map((position, i) => ({
    x: position.x,
    y: position.y,
    heading: estimateHeading(positions, i, fallbackHeading),
    curvature: estimateCurvature(positions, i),
    distanceAlongPath: (totalLengthMeters * i) / sampleCount,
    speedLimitMps: position.speedLimitMps,
  }));

  return { points, totalLengthMeters };
}

function estimateHeading(positions: IDenseVertex[], i: number, fallbackHeading: number): number {
  const before = positions[Math.max(0, i - 1)];
  const after = positions[Math.min(positions.length - 1, i + 1)];

  if (!before || !after || Math.hypot(after.x - before.x, after.y - before.y) < 1e-9) {
    return fallbackHeading;
  }

  return wrapAngle(Math.atan2(after.y - before.y, after.x - before.x));
}

function estimateCurvature(positions: IDenseVertex[], i: number): number {
  const centerIndex = clamp(i, 1, positions.length - 2);
  const before = positions[centerIndex - 1];
  const center = positions[centerIndex];
  const after = positions[centerIndex + 1];

  if (!before || !center || !after) {
    return 0;
  }

  const firstLeg = Math.hypot(center.x - before.x, center.y - before.y);
  const secondLeg = Math.hypot(after.x - center.x, after.y - center.y);
  const chord = Math.hypot(after.x - before.x, after.y - before.y);
  const denominator = firstLeg * secondLeg * chord;

  if (denominator < 1e-9) {
    return 0;
  }

  const crossProduct = (center.x - before.x) * (after.y - center.y) - (center.y - before.y) * (after.x - center.x);

  return (2 * crossProduct) / denominator;
}
