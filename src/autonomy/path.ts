import { clamp, pointAlongPolyline, polylineLength, projectOntoPolyline, slicePolyline, wrapAngle } from './geometry';
import { curbsideLaneOffset, laneChangeWindows, laneOffsetAt, planEdgeLanes } from './lanes';
import { indexGraph } from './planner';
import { defaultVehicleParameters } from './types';
import type {
  IDrivablePath,
  IEdgeLanePlan,
  ILanePath,
  IPathBuildOptions,
  IPathPoint,
  IPoint,
  IPose,
  IRoadEdge,
  IRoadGraph,
  IRoadLocation,
  ITripFound,
  LaneStrategy,
} from './types';

interface IOffsetSegment {
  startX: number;
  startY: number;
  endX: number;
  endY: number;
  directionX: number;
  directionY: number;
  startOffsetMeters: number;
  endOffsetMeters: number;
  edgeIndex: number;
  endsAtCut: boolean;
  speedLimitMps: number;
}

interface ILaneStrategyAttempt {
  strategy: LaneStrategy;
  extraWindowTurnRadians: number;
}

interface ISegmentJoin {
  vertices: IDenseVertex[];
  swallowsOutgoing: boolean;
  reversesIncoming: boolean;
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
  isLaneChange?: boolean;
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
const laneChangeSampleMeters = 1;
const junctionFilletRoomMeters = 5;
const bentVertexRadians = (2 * Math.PI) / 180;
const swallowToleranceMeters = 0.01;
const laneChangeJoinSine = Math.sin((4 * Math.PI) / 180);
const preferredLaneStrategies: ILaneStrategyAttempt[] = [
  { strategy: 'turn-lanes', extraWindowTurnRadians: (10 * Math.PI) / 180 },
  { strategy: 'centerline-u-turns', extraWindowTurnRadians: (10 * Math.PI) / 180 },
  { strategy: 'curbside', extraWindowTurnRadians: (25 * Math.PI) / 180 },
  { strategy: 'inner-lanes', extraWindowTurnRadians: (25 * Math.PI) / 180 },
];
const soundSampleGapSpacings = 2.5;
const soundLengthShare = 0.9;
const soundHeadingWindowSamples = 3;
const soundMaxWindowTurnRadians = (100 * Math.PI) / 180;

export function buildDrivablePath(
  graph: IRoadGraph,
  edgeIds: string[],
  overrides: Partial<IPathBuildOptions> = {},
): IDrivablePath {
  return buildLanePath(graph, edgeIds, overrides).path;
}

export function buildTripPath(
  graph: IRoadGraph,
  trip: ITripFound,
  overrides: Partial<IPathBuildOptions> = {},
): IDrivablePath {
  return buildTripLanePath(graph, trip, overrides).path;
}

export function buildTripLanePath(
  graph: IRoadGraph,
  trip: ITripFound,
  overrides: Partial<IPathBuildOptions> = {},
  forcedStrategy?: LaneStrategy,
): ILanePath {
  return buildLanePath(
    graph,
    trip.edgeIds,
    {
      ...overrides,
      startDistanceMeters: trip.startDistanceMeters,
      endDistanceMeters: trip.endDistanceMeters,
    },
    forcedStrategy,
  );
}

export function buildLanePath(
  graph: IRoadGraph,
  edgeIds: string[],
  overrides: Partial<IPathBuildOptions> = {},
  forcedStrategy?: LaneStrategy,
): ILanePath {
  const options: IPathBuildOptions = { ...defaultPathBuildOptions, ...overrides };
  const index = indexGraph(graph);
  const edges = edgeIds
    .map((edgeId) => index.edgesById.get(edgeId))
    .filter((edge): edge is IRoadEdge => edge !== undefined);

  if (forcedStrategy) {
    const lanePlans = planEdgeLanes(edges, options, forcedStrategy);

    return { path: buildPathFromLanes(edges, lanePlans, options), lanePlans, strategy: forcedStrategy };
  }

  const legacyPlans = planEdgeLanes(edges, options, 'legacy');
  const legacy: ILanePath = { path: buildPathFromLanes(edges, legacyPlans, options), lanePlans: legacyPlans, strategy: 'legacy' };

  for (const { strategy, extraWindowTurnRadians } of preferredLaneStrategies) {
    const lanePlans = planEdgeLanes(edges, options, strategy);
    const attempt: ILanePath = { path: buildPathFromLanes(edges, lanePlans, options), lanePlans, strategy };

    if (isSoundPath(attempt.path, legacy.path, options, extraWindowTurnRadians)) {
      return attempt;
    }
  }

  return legacy;
}

function buildPathFromLanes(edges: IRoadEdge[], lanePlans: IEdgeLanePlan[], options: IPathBuildOptions): IDrivablePath {
  const segments = collectOffsetSegments(edges, lanePlans);
  const firstSegment = segments[0];

  if (!firstSegment) {
    return { points: [], totalLengthMeters: 0 };
  }

  const corners = collapseCollinear(dropNearDuplicates(joinSegments(segments)), options.maxFilletDeviationMeters);
  const dense = filletCorners(corners, options);

  return resamplePath(dense, options, Math.atan2(firstSegment.directionY, firstSegment.directionX));
}

function isSoundPath(
  path: IDrivablePath,
  reference: IDrivablePath,
  options: IPathBuildOptions,
  extraWindowTurnRadians: number,
): boolean {
  const allowedWindowTurn = Math.max(soundMaxWindowTurnRadians, sharpestWindowTurn(reference) + extraWindowTurnRadians);
  const hasGap = path.points.some((point, pointIndex) => {
    const previous = path.points[pointIndex - 1];

    return (
      previous !== undefined &&
      Math.hypot(point.x - previous.x, point.y - previous.y) > soundSampleGapSpacings * options.sampleSpacingMeters
    );
  });

  return (
    !hasGap &&
    path.totalLengthMeters >= soundLengthShare * reference.totalLengthMeters - options.cornerRadiusMeters &&
    sharpestWindowTurn(path) <= allowedWindowTurn
  );
}

function sharpestWindowTurn(path: IDrivablePath): number {
  let sharpest = 0;

  for (let i = soundHeadingWindowSamples; i < path.points.length; i++) {
    const point = path.points[i];
    const windowStart = path.points[i - soundHeadingWindowSamples];

    if (point && windowStart) {
      sharpest = Math.max(sharpest, Math.abs(wrapAngle(point.heading - windowStart.heading)));
    }
  }

  return sharpest;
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
  const offsetMeters = curbsideLaneOffset(edge, laneOffsetMeters);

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

function collectOffsetSegments(edges: IRoadEdge[], lanePlans: IEdgeLanePlan[]): IOffsetSegment[] {
  const segments: IOffsetSegment[] = [];

  edges.forEach((edge, edgeIndex) => {
    const lanePlan = lanePlans[edgeIndex];

    if (!lanePlan) {
      return;
    }

    const isFirstEdge = edgeIndex === 0;
    const isLastEdge = edgeIndex === edges.length - 1;
    const points = cleanCenterline(
      isFirstEdge || isLastEdge ? slicePolyline(edge.points, lanePlan.fromDistanceMeters, lanePlan.toDistanceMeters) : edge.points,
    );
    const cleanedLength = polylineLength(points);
    const edgeMetersPerCleanedMeter =
      cleanedLength > 1e-9 ? (lanePlan.toDistanceMeters - lanePlan.fromDistanceMeters) / cleanedLength : 0;
    const protectedDistances = [
      ...(junctionBends(edges[edgeIndex - 1], edge) ? [lanePlan.fromDistanceMeters] : []),
      ...bentVertexDistances(points, lanePlan.fromDistanceMeters, edgeMetersPerCleanedMeter),
      ...(junctionBends(edge, edges[edgeIndex + 1]) ? [lanePlan.toDistanceMeters] : []),
    ];
    const cutDistances = laneCutDistances(lanePlan, protectedDistances);
    let cleanedTravelled = 0;

    for (let i = 1; i < points.length; i++) {
      const start = points[i - 1];
      const end = points[i];

      if (!start || !end) {
        continue;
      }

      const segmentLength = Math.hypot(end.x - start.x, end.y - start.y);
      const segmentFromDistance = lanePlan.fromDistanceMeters + cleanedTravelled * edgeMetersPerCleanedMeter;
      cleanedTravelled += segmentLength;
      const segmentToDistance = lanePlan.fromDistanceMeters + cleanedTravelled * edgeMetersPerCleanedMeter;

      if (segmentLength < minimumSegmentMeters) {
        continue;
      }

      const rightX = (end.y - start.y) / segmentLength;
      const rightY = -(end.x - start.x) / segmentLength;
      const pieceDistances = [
        segmentFromDistance,
        ...cutDistances.filter((distance) => distance > segmentFromDistance + minimumSegmentMeters && distance < segmentToDistance - minimumSegmentMeters),
        segmentToDistance,
      ];

      for (let piece = 1; piece < pieceDistances.length; piece++) {
        const pieceFrom = pieceDistances[piece - 1] ?? segmentFromDistance;
        const pieceTo = pieceDistances[piece] ?? segmentToDistance;
        const span = segmentToDistance - segmentFromDistance;
        const fromFraction = span > 1e-9 ? (pieceFrom - segmentFromDistance) / span : 0;
        const toFraction = span > 1e-9 ? (pieceTo - segmentFromDistance) / span : 1;
        const startOffsetMeters = laneOffsetAt(lanePlan, pieceFrom);
        const endOffsetMeters = laneOffsetAt(lanePlan, pieceTo);
        const startX = start.x + (end.x - start.x) * fromFraction + rightX * startOffsetMeters;
        const startY = start.y + (end.y - start.y) * fromFraction + rightY * startOffsetMeters;
        const endX = start.x + (end.x - start.x) * toFraction + rightX * endOffsetMeters;
        const endY = start.y + (end.y - start.y) * toFraction + rightY * endOffsetMeters;
        const pieceLength = Math.hypot(endX - startX, endY - startY);

        if (pieceLength < minimumSegmentMeters) {
          continue;
        }

        segments.push({
          startX,
          startY,
          endX,
          endY,
          directionX: (endX - startX) / pieceLength,
          directionY: (endY - startY) / pieceLength,
          startOffsetMeters,
          endOffsetMeters,
          edgeIndex,
          endsAtCut: piece < pieceDistances.length - 1,
          speedLimitMps: edge.speedLimitMps,
        });
      }
    }
  });

  return segments;
}

function bentVertexDistances(points: IPoint[], fromDistance: number, edgeMetersPerCleanedMeter: number): number[] {
  const distances: number[] = [];
  let travelled = 0;

  for (let i = 1; i < points.length - 1; i++) {
    const before = points[i - 1];
    const vertex = points[i];
    const after = points[i + 1];

    if (!before || !vertex || !after) {
      continue;
    }

    travelled += Math.hypot(vertex.x - before.x, vertex.y - before.y);

    if (Math.abs(turnAngleBetween(before, vertex, after)) > bentVertexRadians) {
      distances.push(fromDistance + travelled * edgeMetersPerCleanedMeter);
    }
  }

  return distances;
}

function junctionBends(incoming: IRoadEdge | undefined, outgoing: IRoadEdge | undefined): boolean {
  const before = incoming?.points[incoming.points.length - 2];
  const node = incoming?.points[incoming.points.length - 1];
  const after = outgoing?.points[1];

  return before !== undefined && node !== undefined && after !== undefined && Math.abs(turnAngleBetween(before, node, after)) > bentVertexRadians;
}

function laneCutDistances(lanePlan: IEdgeLanePlan, protectedDistances: number[]): number[] {
  const cuts: number[] = lanePlan.keyframes.map((keyframe) => keyframe.distanceAlongEdgeMeters);

  for (const window of laneChangeWindows(lanePlan)) {
    const span = window.toDistanceMeters - window.fromDistanceMeters;
    const stepCount = Math.ceil(span / laneChangeSampleMeters);

    for (let step = 1; step < stepCount; step++) {
      cuts.push(window.fromDistanceMeters + (span * step) / stepCount);
    }
  }

  return cuts
    .filter(
      (cut) =>
        lanePlan.keyframes.some((keyframe) => keyframe.distanceAlongEdgeMeters === cut) ||
        protectedDistances.every((distance) => Math.abs(cut - distance) >= junctionFilletRoomMeters),
    )
    .sort((first, second) => first - second);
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
  const joinedChain: IOffsetSegment[] = [first];
  const verticesPerJoin: number[] = [0];
  let outgoingIndex = 1;

  while (outgoingIndex < segments.length) {
    const incoming = joinedChain[joinedChain.length - 1];
    const outgoing = segments[outgoingIndex];
    const lastVertex = vertices[vertices.length - 1];

    if (!incoming || !outgoing || !lastVertex) {
      outgoingIndex++;
      continue;
    }

    const join = joinPair(incoming, outgoing, lastVertex);

    if (join.swallowsOutgoing && outgoingIndex < segments.length - 1) {
      outgoingIndex++;
      continue;
    }

    if (join.reversesIncoming && joinedChain.length > 1) {
      const removedCount = verticesPerJoin.pop() ?? 0;
      joinedChain.pop();
      vertices.splice(vertices.length - removedCount, removedCount);
      continue;
    }

    vertices.push(...join.vertices);
    joinedChain.push(outgoing);
    verticesPerJoin.push(join.vertices.length);
    outgoingIndex++;
  }

  vertices.push({ x: last.endX, y: last.endY, speedLimitMps: last.speedLimitMps });

  return vertices;
}

function joinPair(incoming: IOffsetSegment, outgoing: IOffsetSegment, lastVertex: IPoint): ISegmentJoin {
  const turnSine = incoming.directionX * outgoing.directionY - incoming.directionY * outgoing.directionX;
  const turnCosine = incoming.directionX * outgoing.directionX + incoming.directionY * outgoing.directionY;
  const sameLane = Math.abs(incoming.endOffsetMeters - outgoing.startOffsetMeters) < 1e-6;
  const isLaneChange =
    incoming.endsAtCut &&
    incoming.edgeIndex === outgoing.edgeIndex &&
    Math.abs(turnSine) < laneChangeJoinSine &&
    turnCosine > 0 &&
    (incoming.startOffsetMeters !== incoming.endOffsetMeters || outgoing.startOffsetMeters !== outgoing.endOffsetMeters);
  const midpoint = {
    x: (incoming.endX + outgoing.startX) / 2,
    y: (incoming.endY + outgoing.startY) / 2,
    speedLimitMps: outgoing.speedLimitMps,
  };
  const twoPointJoin: ISegmentJoin = {
    vertices: [
      { x: incoming.endX, y: incoming.endY, speedLimitMps: Math.min(incoming.speedLimitMps, outgoing.speedLimitMps) },
      { x: outgoing.startX, y: outgoing.startY, speedLimitMps: outgoing.speedLimitMps },
    ],
    swallowsOutgoing: false,
    reversesIncoming: false,
  };

  if (isLaneChange) {
    return { vertices: [{ ...midpoint, isLaneChange }], swallowsOutgoing: false, reversesIncoming: false };
  }

  if (Math.abs(turnSine) < straightJoinSine) {
    return turnCosine > 0 && sameLane ? { vertices: [midpoint], swallowsOutgoing: false, reversesIncoming: false } : twoPointJoin;
  }

  const alongIncoming =
    ((outgoing.startX - incoming.startX) * outgoing.directionY - (outgoing.startY - incoming.startY) * outgoing.directionX) /
    turnSine;
  const miterX = incoming.startX + incoming.directionX * alongIncoming;
  const miterY = incoming.startY + incoming.directionY * alongIncoming;
  const outgoingLength = Math.hypot(outgoing.endX - outgoing.startX, outgoing.endY - outgoing.startY);
  const alongOutgoing = (miterX - outgoing.startX) * outgoing.directionX + (miterY - outgoing.startY) * outgoing.directionY;
  const pastLastVertex = (miterX - lastVertex.x) * incoming.directionX + (miterY - lastVertex.y) * incoming.directionY;
  const miterLimit =
    miterLimitLaneOffsets * Math.max(Math.abs(incoming.endOffsetMeters), Math.abs(outgoing.startOffsetMeters)) + 0.01;

  if (Math.hypot(miterX - midpoint.x, miterY - midpoint.y) > miterLimit) {
    return twoPointJoin;
  }

  return {
    vertices: [{ x: miterX, y: miterY, speedLimitMps: outgoing.speedLimitMps }],
    swallowsOutgoing: alongOutgoing > outgoingLength + swallowToleranceMeters,
    reversesIncoming: pastLastVertex < -swallowToleranceMeters,
  };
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

    if (chordStaysClose && !corner.isLaneChange) {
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

    if (!previous || !next || corner.isLaneChange) {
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
