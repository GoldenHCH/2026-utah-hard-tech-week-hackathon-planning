import { clamp, pointAlongPolyline, polylineLength, projectOntoPolyline, slicePolyline, wrapAngle } from './geometry';
import { indexGraph } from './planner';
import { defaultVehicleParameters } from './types';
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

interface ICornerPlan {
  turnAngle: number;
  halfTurnTangent: number;
  incomingLength: number;
  outgoingLength: number;
  desiredTangentMeters: number;
  tangentMeters: number;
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
  minTurnRadiusMeters: defaultVehicleParameters.wheelbaseMeters / Math.tan(defaultVehicleParameters.maxSteeringAngle),
  maxFilletDeviationMeters: 0.25,
  sampleSpacingMeters: 1,
};

const minimumSegmentMeters = 0.05;
const duplicateVertexMeters = 0.5;
const straightJoinSine = 0.02;
const arcSampleMeters = 0.25;
const collinearTurnRadians = (2 * Math.PI) / 180;
const backtrackTurnRadians = (150 * Math.PI) / 180;
const backtrackMaxLengthMeters = 3;
const miterLimitLaneOffsets = 2;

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

  const corners = collapseCollinear(dropNearDuplicates(joinSegments(segments)), options.maxFilletDeviationMeters);
  const dense = filletCorners(corners, options);

  return resamplePath(dense, options, Math.atan2(firstSegment.directionY, firstSegment.directionX));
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
    const points = cleanCenterline(
      isFirstEdge || isLastEdge ? slicePolyline(edge.points, fromDistance, toDistance) : edge.points,
    );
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

function turnAngleBetween(first: IPoint, corner: IPoint, next: IPoint): number {
  const incomingX = corner.x - first.x;
  const incomingY = corner.y - first.y;
  const outgoingX = next.x - corner.x;
  const outgoingY = next.y - corner.y;

  return Math.atan2(incomingX * outgoingY - incomingY * outgoingX, incomingX * outgoingX + incomingY * outgoingY);
}

export function cleanCenterline(points: IPoint[]): IPoint[] {
  const kept: IPoint[] = [];

  for (const point of points) {
    const last = kept[kept.length - 1];
    const beforeLast = kept[kept.length - 2];

    if (last && Math.hypot(point.x - last.x, point.y - last.y) < duplicateVertexMeters) {
      continue;
    }

    const isShortBacktrack =
      last !== undefined &&
      beforeLast !== undefined &&
      Math.abs(turnAngleBetween(beforeLast, last, point)) > backtrackTurnRadians &&
      Math.hypot(point.x - last.x, point.y - last.y) < backtrackMaxLengthMeters;

    if (isShortBacktrack) {
      continue;
    }

    kept.push({ x: point.x, y: point.y });
  }

  const finalPoint = points[points.length - 1];
  const lastKept = kept[kept.length - 1];

  if (finalPoint && lastKept && kept.length > 1 && (lastKept.x !== finalPoint.x || lastKept.y !== finalPoint.y)) {
    lastKept.x = finalPoint.x;
    lastKept.y = finalPoint.y;
  }

  return kept;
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
    const miterX = incoming.startX + incoming.directionX * alongIncoming;
    const miterY = incoming.startY + incoming.directionY * alongIncoming;
    const joinMidX = (incoming.endX + outgoing.startX) / 2;
    const joinMidY = (incoming.endY + outgoing.startY) / 2;
    const miterLimit = miterLimitLaneOffsets * Math.max(incoming.offsetMeters, outgoing.offsetMeters) + 0.01;

    if (Math.hypot(miterX - joinMidX, miterY - joinMidY) > miterLimit) {
      vertices.push({ x: incoming.endX, y: incoming.endY, speedLimitMps: Math.min(incoming.speedLimitMps, outgoing.speedLimitMps) });
      vertices.push({ x: outgoing.startX, y: outgoing.startY, speedLimitMps: outgoing.speedLimitMps });
      continue;
    }

    vertices.push({ x: miterX, y: miterY, speedLimitMps: outgoing.speedLimitMps });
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

function distanceToChord(point: IPoint, chordStart: IPoint, chordEnd: IPoint): number {
  const chordX = chordEnd.x - chordStart.x;
  const chordY = chordEnd.y - chordStart.y;
  const lengthSquared = chordX * chordX + chordY * chordY;
  const fraction =
    lengthSquared > 1e-12
      ? clamp(((point.x - chordStart.x) * chordX + (point.y - chordStart.y) * chordY) / lengthSquared, 0, 1)
      : 0;

  return Math.hypot(point.x - chordStart.x - chordX * fraction, point.y - chordStart.y - chordY * fraction);
}

function collapseCollinear(vertices: IDenseVertex[], maxDeviationMeters: number): IDenseVertex[] {
  const first = vertices[0];
  const last = vertices[vertices.length - 1];

  if (!first || !last || vertices.length < 3) {
    return vertices;
  }

  const kept: IDenseVertex[] = [{ ...first }];
  let collapsedSinceKept: IDenseVertex[] = [];

  for (let i = 1; i < vertices.length - 1; i++) {
    const previous = kept[kept.length - 1];
    const corner = vertices[i];
    const next = vertices[i + 1];

    if (!previous || !corner || !next) {
      continue;
    }

    const isNearlyStraight = Math.abs(turnAngleBetween(previous, corner, next)) < collinearTurnRadians;
    const chordStaysClose =
      isNearlyStraight &&
      [...collapsedSinceKept, corner].every((removed) => distanceToChord(removed, previous, next) <= maxDeviationMeters);

    if (chordStaysClose) {
      previous.speedLimitMps = Math.min(previous.speedLimitMps, corner.speedLimitMps);
      collapsedSinceKept.push(corner);
      continue;
    }

    kept.push({ ...corner });
    collapsedSinceKept = [];
  }

  kept.push({ ...last });

  return kept;
}

function shareOfSegment(segmentLength: number, ownDemand: number, neighbourDemand: number): number {
  if (ownDemand + neighbourDemand <= segmentLength) {
    return ownDemand;
  }

  return (segmentLength * ownDemand) / (ownDemand + neighbourDemand);
}

function planCorners(corners: IDenseVertex[], options: IPathBuildOptions): (ICornerPlan | null)[] {
  const plans: (ICornerPlan | null)[] = corners.map((corner, cornerIndex) => {
    const previous = corners[cornerIndex - 1];
    const next = corners[cornerIndex + 1];

    if (!previous || !next) {
      return null;
    }

    const incomingLength = Math.hypot(corner.x - previous.x, corner.y - previous.y);
    const outgoingLength = Math.hypot(next.x - corner.x, next.y - corner.y);
    const turnAngle = turnAngleBetween(previous, corner, next);

    if (Math.abs(turnAngle) < 0.01 || Math.abs(turnAngle) > Math.PI - 0.05) {
      return null;
    }

    const halfTurnTangent = Math.tan(Math.abs(turnAngle) / 2);
    const deviationPerMeterOfRadius = 1 / Math.cos(Math.abs(turnAngle) / 2) - 1;
    const deviationLimitedRadius = options.maxFilletDeviationMeters / Math.max(deviationPerMeterOfRadius, 1e-9);
    const desiredTangentMeters = Math.max(options.cornerRadiusMeters, deviationLimitedRadius) * halfTurnTangent;

    return { turnAngle, halfTurnTangent, incomingLength, outgoingLength, desiredTangentMeters, tangentMeters: 0 };
  });

  plans.forEach((plan, cornerIndex) => {
    if (!plan) {
      return;
    }

    const incomingBudget = shareOfSegment(
      plan.incomingLength,
      plan.desiredTangentMeters,
      plans[cornerIndex - 1]?.desiredTangentMeters ?? 0,
    );
    const outgoingBudget = shareOfSegment(
      plan.outgoingLength,
      plan.desiredTangentMeters,
      plans[cornerIndex + 1]?.desiredTangentMeters ?? 0,
    );
    plan.tangentMeters = Math.min(plan.desiredTangentMeters, incomingBudget, outgoingBudget);
  });

  return plans;
}

function filletCorners(corners: IDenseVertex[], options: IPathBuildOptions): IDenseVertex[] {
  const first = corners[0];
  const last = corners[corners.length - 1];

  if (!first || !last || corners.length < 3) {
    return corners;
  }

  const plans = planCorners(corners, options);
  const dense: IDenseVertex[] = [first];

  for (let i = 1; i < corners.length - 1; i++) {
    const previous = corners[i - 1];
    const corner = corners[i];
    const plan = plans[i];

    if (!previous || !corner) {
      continue;
    }

    if (!plan || plan.tangentMeters < 1e-3) {
      dense.push(corner);
      continue;
    }

    const incomingX = (corner.x - previous.x) / plan.incomingLength;
    const incomingY = (corner.y - previous.y) / plan.incomingLength;
    const arcRadius = plan.tangentMeters / plan.halfTurnTangent;
    const turnSide = Math.sign(plan.turnAngle);
    const arcStartX = corner.x - incomingX * plan.tangentMeters;
    const arcStartY = corner.y - incomingY * plan.tangentMeters;
    const centerX = arcStartX - incomingY * arcRadius * turnSide;
    const centerY = arcStartY + incomingX * arcRadius * turnSide;
    const startAngle = Math.atan2(arcStartY - centerY, arcStartX - centerX);
    const stepCount = Math.max(2, Math.ceil((arcRadius * Math.abs(plan.turnAngle)) / arcSampleMeters));
    const arcSpeedLimit = Math.min(previous.speedLimitMps, corner.speedLimitMps);

    for (let step = 0; step <= stepCount; step++) {
      const angle = startAngle + (plan.turnAngle * step) / stepCount;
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

function dropReversingSamples(positions: IDenseVertex[]): IDenseVertex[] {
  const forwardOnly: IDenseVertex[] = [];

  for (const position of positions) {
    const last = forwardOnly[forwardOnly.length - 1];
    const beforeLast = forwardOnly[forwardOnly.length - 2];

    if (last && Math.hypot(position.x - last.x, position.y - last.y) < 1e-6) {
      continue;
    }

    if (last && beforeLast && Math.abs(turnAngleBetween(beforeLast, last, position)) >= Math.PI / 2) {
      continue;
    }

    forwardOnly.push(position);
  }

  return forwardOnly;
}

function resamplePath(dense: IDenseVertex[], options: IPathBuildOptions, fallbackHeading: number): IDrivablePath {
  const cumulative: number[] = [0];

  for (let i = 1; i < dense.length; i++) {
    const previous = dense[i - 1];
    const current = dense[i];
    const travelled = cumulative[i - 1] ?? 0;
    cumulative.push(previous && current ? travelled + Math.hypot(current.x - previous.x, current.y - previous.y) : travelled);
  }

  const denseLengthMeters = cumulative[cumulative.length - 1] ?? 0;
  const sampleCount = Math.max(1, Math.round(denseLengthMeters / options.sampleSpacingMeters));
  const uniformPositions: IDenseVertex[] = [];
  let segmentIndex = 0;

  for (let sample = 0; sample <= sampleCount; sample++) {
    const distance = (denseLengthMeters * sample) / sampleCount;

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
    uniformPositions.push({
      x: start.x + (end.x - start.x) * fraction,
      y: start.y + (end.y - start.y) * fraction,
      speedLimitMps: start.speedLimitMps,
    });
  }

  const positions = uniformPositions.length > 1 ? dropReversingSamples(uniformPositions) : uniformPositions;
  const tightCurvature = 1 / options.minTurnRadiusMeters + 1e-3;
  let distanceAlongPath = 0;
  const points: IPathPoint[] = positions.map((position, pointIndex) => {
    const previous = positions[pointIndex - 1];
    distanceAlongPath += previous ? Math.hypot(position.x - previous.x, position.y - previous.y) : 0;
    const curvature = estimateCurvature(positions, pointIndex);

    return {
      x: position.x,
      y: position.y,
      heading: estimateHeading(positions, pointIndex, fallbackHeading),
      curvature,
      distanceAlongPath,
      speedLimitMps: position.speedLimitMps,
      isTighterThanVehicle: Math.abs(curvature) > tightCurvature,
    };
  });

  return { points, totalLengthMeters: distanceAlongPath };
}

function estimateHeading(positions: IDenseVertex[], pointIndex: number, fallbackHeading: number): number {
  const before = positions[Math.max(0, pointIndex - 1)];
  const after = positions[Math.min(positions.length - 1, pointIndex + 1)];

  if (!before || !after || Math.hypot(after.x - before.x, after.y - before.y) < 1e-9) {
    return fallbackHeading;
  }

  return wrapAngle(Math.atan2(after.y - before.y, after.x - before.x));
}

function estimateCurvature(positions: IDenseVertex[], pointIndex: number): number {
  const centerIndex = clamp(pointIndex, 1, positions.length - 2);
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
