import { clamp, pointAlongPolyline, polylineLength, wrapAngle } from './geometry';
import type { IEdgeLanePlan, ILaneChangeWindow, ILaneKeyframe, IRoadEdge, LaneStrategy, LaneTurn } from './types';

export interface ILanePlanOptions {
  startDistanceMeters: number;
  endDistanceMeters: number;
  laneOffsetMeters: number;
}

const defaultLaneOffsetMeters = 1.75;

const turnThresholdRadians = (30 * Math.PI) / 180;
const uTurnThresholdRadians = (120 * Math.PI) / 180;
const headingSampleMeters = 10;
const minimumLaneChangeMeters = 40;
const laneChangeMetersPerOffsetMeter = 10;
const maxLaneChangeShare = 0.6;
const minimumJunctionHoldMeters = 8;
const maximumJunctionHoldMeters = 18;
const junctionHoldShare = 0.2;
const entryBlendMeters = 20;
const entryBlendShare = 0.3;
const sameOffsetMeters = 1e-3;
const shortEdgeMeters = 2 * minimumLaneChangeMeters;
const laneMergeMeters = 2.5;
const uTurnConnectorMeters = 25;

export function travelLaneOffsets(edge: IRoadEdge, fallbackOffsetMeters: number = defaultLaneOffsetMeters): number[] {
  const lanes = edge.lanes ?? 0;
  const width = edge.width ?? 0;

  if (lanes < 1 || width <= 0) {
    return [edge.isOneWay ? 0 : fallbackOffsetMeters];
  }

  const laneWidth = width / lanes;
  const firstTravelLane = edge.isOneWay ? 0 : Math.ceil(lanes / 2);
  const offsets: number[] = [];

  for (let lane = firstTravelLane; lane < lanes; lane++) {
    offsets.push(-width / 2 + laneWidth * (lane + 0.5));
  }

  return offsets.length > 0 ? offsets : [width / 4];
}

export function laneDividerOffsets(edge: IRoadEdge): number[] {
  const lanes = edge.lanes ?? 0;
  const width = edge.width ?? 0;
  const dividers: number[] = [];

  for (let divider = 1; divider < lanes; divider++) {
    dividers.push(-width / 2 + (divider * width) / lanes);
  }

  return dividers;
}

export function curbsideLaneOffset(edge: IRoadEdge, fallbackOffsetMeters: number = defaultLaneOffsetMeters): number {
  const offsets = travelLaneOffsets(edge, fallbackOffsetMeters);

  return offsets[offsets.length - 1] ?? 0;
}

export function planEdgeLanes(
  edges: IRoadEdge[],
  options: ILanePlanOptions,
  strategy: LaneStrategy = 'turn-lanes',
): IEdgeLanePlan[] {
  const spans = edges.map((edge, edgeIndex) => {
    const edgeLength = polylineLength(edge.points);
    const fromDistance = edgeIndex === 0 ? clamp(options.startDistanceMeters, 0, edgeLength) : 0;
    const toDistance =
      edgeIndex === edges.length - 1 ? clamp(options.endDistanceMeters, fromDistance, edgeLength) : edgeLength;

    return { fromDistance, toDistance };
  });
  const turns = edges.map((edge, edgeIndex): LaneTurn => {
    const nextEdge = edges[edgeIndex + 1];

    return nextEdge ? classifyTurn(edge, nextEdge) : 'end';
  });
  const laneSets = edges.map((edge, edgeIndex) => {
    const touchesUTurn = turns[edgeIndex] === 'u-turn' || turns[edgeIndex - 1] === 'u-turn';

    return strategyLaneOffsets(edge, touchesUTurn ? 'legacy' : strategy, options.laneOffsetMeters);
  });
  const exitTargets = planExitTargets(
    laneSets,
    turns,
    spans.map((span) => span.toDistance - span.fromDistance),
  );
  const plans: IEdgeLanePlan[] = [];
  let previousExitOffset = 0;

  edges.forEach((edge, edgeIndex) => {
    const laneOffsets = laneSets[edgeIndex] ?? [0];
    const span = spans[edgeIndex] ?? { fromDistance: 0, toDistance: 0 };
    const turn = turns[edgeIndex] ?? 'end';
    const arrivalTurn = turns[edgeIndex - 1];
    const connectorSpan = spans[edgeIndex - 1];
    const swingsWide =
      (arrivalTurn === 'left' || arrivalTurn === 'right') &&
      turns[edgeIndex - 2] === arrivalTurn &&
      connectorSpan !== undefined &&
      connectorSpan.toDistance - connectorSpan.fromDistance < uTurnConnectorMeters;
    const entryOffset = entryLaneOffset(swingsWide ? outerTurn(arrivalTurn) : arrivalTurn, laneOffsets, previousExitOffset);
    const cruiseOffset = nearestOffset(laneOffsets, entryOffset);
    const exitOffset = exitTargets[edgeIndex] ?? straightExitOffset(laneOffsets, cruiseOffset, laneSets[edgeIndex + 1]);
    plans.push({
      edgeId: edge.id,
      fromDistanceMeters: span.fromDistance,
      toDistanceMeters: span.toDistance,
      laneOffsetsMeters: laneOffsets,
      turn,
      keyframes: buildKeyframes(span.fromDistance, span.toDistance, entryOffset, cruiseOffset, exitOffset),
    });
    previousExitOffset = exitOffset;
  });

  return plans;
}

export function laneOffsetAt(plan: IEdgeLanePlan, distanceAlongEdgeMeters: number): number {
  const keyframes = plan.keyframes;
  const first = keyframes[0];

  if (!first) {
    return 0;
  }

  for (let i = 1; i < keyframes.length; i++) {
    const before = keyframes[i - 1];
    const after = keyframes[i];

    if (!before || !after || distanceAlongEdgeMeters > after.distanceAlongEdgeMeters) {
      continue;
    }

    const span = after.distanceAlongEdgeMeters - before.distanceAlongEdgeMeters;

    if (span < 1e-9) {
      return after.offsetMeters;
    }

    const progress = clamp((distanceAlongEdgeMeters - before.distanceAlongEdgeMeters) / span, 0, 1);

    return before.offsetMeters + (after.offsetMeters - before.offsetMeters) * progress * progress * (3 - 2 * progress);
  }

  return keyframes[keyframes.length - 1]?.offsetMeters ?? first.offsetMeters;
}

export function laneChangeWindows(plan: IEdgeLanePlan): ILaneChangeWindow[] {
  const windows: ILaneChangeWindow[] = [];

  for (let i = 1; i < plan.keyframes.length; i++) {
    const before = plan.keyframes[i - 1];
    const after = plan.keyframes[i];

    if (before && after && Math.abs(after.offsetMeters - before.offsetMeters) > sameOffsetMeters) {
      windows.push({ fromDistanceMeters: before.distanceAlongEdgeMeters, toDistanceMeters: after.distanceAlongEdgeMeters });
    }
  }

  return windows;
}

function classifyTurn(incoming: IRoadEdge, outgoing: IRoadEdge): LaneTurn {
  const incomingLength = polylineLength(incoming.points);
  const outgoingLength = polylineLength(outgoing.points);
  const incomingFrom = pointAlongPolyline(incoming.points, Math.max(0, incomingLength - headingSampleMeters));
  const incomingTo = pointAlongPolyline(incoming.points, incomingLength);
  const outgoingFrom = pointAlongPolyline(outgoing.points, 0);
  const outgoingTo = pointAlongPolyline(outgoing.points, Math.min(outgoingLength, headingSampleMeters));
  const headingChange = wrapAngle(
    Math.atan2(outgoingTo.y - outgoingFrom.y, outgoingTo.x - outgoingFrom.x) -
      Math.atan2(incomingTo.y - incomingFrom.y, incomingTo.x - incomingFrom.x),
  );

  if (Math.abs(headingChange) > uTurnThresholdRadians) {
    return 'u-turn';
  }

  if (headingChange > turnThresholdRadians) {
    return 'left';
  }

  if (headingChange < -turnThresholdRadians) {
    return 'right';
  }

  return 'straight';
}

function strategyLaneOffsets(edge: IRoadEdge, strategy: LaneStrategy, fallbackOffsetMeters: number): number[] {
  const legacyOffset = edge.isOneWay ? 0 : fallbackOffsetMeters;

  if (strategy === 'legacy') {
    return [legacyOffset];
  }

  const offsets = travelLaneOffsets(edge, fallbackOffsetMeters);

  if (strategy === 'inner-lanes') {
    return [nearestOffset(offsets, legacyOffset)];
  }

  return strategy === 'curbside' ? offsets.slice(-1) : offsets;
}

function planExitTargets(laneSets: number[][], turns: LaneTurn[], spanLengths: number[]): (number | null)[] {
  const targets: (number | null)[] = laneSets.map(() => null);

  for (let edgeIndex = laneSets.length - 1; edgeIndex >= 0; edgeIndex--) {
    const laneOffsets = laneSets[edgeIndex] ?? [0];
    const turn = turns[edgeIndex];
    const nextTarget = targets[edgeIndex + 1] ?? null;
    const nextSpanLength = spanLengths[edgeIndex + 1] ?? Number.POSITIVE_INFINITY;

    if (turn === 'left') {
      targets[edgeIndex] = laneOffsets[0] ?? null;
    } else if (turn === 'right' || turn === 'u-turn' || turn === 'end') {
      targets[edgeIndex] = laneOffsets[laneOffsets.length - 1] ?? null;
    } else if (nextTarget !== null && nextSpanLength < shortEdgeMeters) {
      targets[edgeIndex] = nearestOffset(laneOffsets, nextTarget);
    }
  }

  return targets;
}

function outerTurn(turn: LaneTurn): LaneTurn {
  return turn === 'left' ? 'right' : 'left';
}

function entryLaneOffset(arrivalTurn: LaneTurn | undefined, laneOffsets: number[], previousExitOffset: number): number {
  if (arrivalTurn === 'straight') {
    return previousExitOffset;
  }

  return arrivalTurn === 'left' ? (laneOffsets[0] ?? 0) : (laneOffsets[laneOffsets.length - 1] ?? 0);
}

function straightExitOffset(laneOffsets: number[], cruiseOffset: number, nextLaneOffsets: number[] | undefined): number {
  if (!nextLaneOffsets) {
    return cruiseOffset;
  }

  const continuingOffset = nearestOffset(nextLaneOffsets, cruiseOffset);

  return Math.abs(continuingOffset - cruiseOffset) > laneMergeMeters ? nearestOffset(laneOffsets, continuingOffset) : cruiseOffset;
}

function laneShiftMeters(fromOffset: number, toOffset: number, minimumMeters: number): number {
  return Math.max(minimumMeters, laneChangeMetersPerOffsetMeter * Math.abs(toOffset - fromOffset));
}

function nearestOffset(offsets: number[], target: number): number {
  return offsets.reduce(
    (best, offset) => (Math.abs(offset - target) <= Math.abs(best - target) + 1e-6 ? offset : best),
    offsets[0] ?? target,
  );
}

function buildKeyframes(
  fromDistance: number,
  toDistance: number,
  entryOffset: number,
  cruiseOffset: number,
  exitOffset: number,
): ILaneKeyframe[] {
  const length = toDistance - fromDistance;
  const keyframes: ILaneKeyframe[] = [{ distanceAlongEdgeMeters: fromDistance, offsetMeters: entryOffset }];
  let settledFrom = fromDistance;

  if (Math.abs(entryOffset - cruiseOffset) > sameOffsetMeters) {
    settledFrom = fromDistance + Math.min(laneShiftMeters(entryOffset, cruiseOffset, entryBlendMeters), entryBlendShare * length);
    keyframes.push({ distanceAlongEdgeMeters: settledFrom, offsetMeters: cruiseOffset });
  }

  if (Math.abs(cruiseOffset - exitOffset) > sameOffsetMeters) {
    const holdMeters = Math.min(clamp(junctionHoldShare * length, minimumJunctionHoldMeters, maximumJunctionHoldMeters), length / 4);
    const changeEnd = Math.max(settledFrom, toDistance - holdMeters);
    const changeLength = Math.min(
      laneShiftMeters(cruiseOffset, exitOffset, minimumLaneChangeMeters),
      maxLaneChangeShare * length,
      changeEnd - settledFrom,
    );
    keyframes.push({ distanceAlongEdgeMeters: changeEnd - changeLength, offsetMeters: cruiseOffset });
    keyframes.push({ distanceAlongEdgeMeters: changeEnd, offsetMeters: exitOffset });
  }

  keyframes.push({ distanceAlongEdgeMeters: toDistance, offsetMeters: exitOffset });

  return keyframes;
}
