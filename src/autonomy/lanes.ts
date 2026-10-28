import { clamp, pointAlongPolyline, polylineLength, wrapAngle } from './geometry';
import type { IEdgeLanePlan, ILaneChangeWindow, ILaneKeyframe, IRoadEdge, LaneStrategy, LaneTurn } from './types';

interface IRouteStep {
  atMeters: number;
  fromOffset: number;
  toOffset: number;
}

interface IStepGroup {
  steps: IRouteStep[];
  holdOffset: number | null;
}

interface IRouteTransition {
  fromMeters: number;
  toMeters: number;
  fromOffset: number;
  toOffset: number;
}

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
const tieBreakMeters = 1e-3;
const shortEdgeMeters = 2 * minimumLaneChangeMeters;
const laneMergeMeters = 2.5;
const uTurnConnectorMeters = 25;
const uTurnMinimumRadiusMeters = 4.5;
const junctionClearanceMeters = 7;
const minimumCorridorMeters = 12;
const straightTransitionMeters = 50;
const stepMergeMeters = 60;
const turnClearanceMeters = 15;
const routeEndClearanceMeters = 5;
const holdSearchStepMeters = 0.125;
const stepPaddingMeters = 10;
const minimumStepEaseMeters = 8;
const holdDividerClearanceMeters = 0.5;
const terminalReachMeters = 10;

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
    const requestedEnd = clamp(options.endDistanceMeters, fromDistance, edgeLength);
    const reachableEnd = edges.length > 1 ? Math.min(edgeLength, Math.max(requestedEnd, terminalReachMeters)) : requestedEnd;
    const toDistance = edgeIndex === edges.length - 1 ? reachableEnd : edgeLength;

    return { fromDistance, toDistance };
  });
  const turns = edges.map((edge, edgeIndex): LaneTurn => {
    const nextEdge = edges[edgeIndex + 1];

    return nextEdge ? classifyTurn(edge, nextEdge) : 'end';
  });
  const laneSets = edges.map((edge, edgeIndex) => {
    const touchesUTurn = turns[edgeIndex] === 'u-turn' || turns[edgeIndex - 1] === 'u-turn';

    return strategyLaneOffsets(edge, edgeStrategy(strategy, touchesUTurn), options.laneOffsetMeters);
  });
  const spanLengths = spans.map((span) => span.toDistance - span.fromDistance);
  const exitTargets = planExitTargets(laneSets, turns, spanLengths);
  const firstPass = planLanePass(edges, laneSets, spans, turns, exitTargets);
  const mergeTargets = moveMergesOffShortEdges(firstPass, laneSets, turns, spanLengths, exitTargets);
  const plans = mergeTargets === exitTargets ? firstPass : planLanePass(edges, laneSets, spans, turns, mergeTargets);

  return smoothStraightSteps(edges, plans, turns);
}

function planLanePass(
  edges: IRoadEdge[],
  laneSets: number[][],
  spans: { fromDistance: number; toDistance: number }[],
  turns: LaneTurn[],
  exitTargets: (number | null)[],
): IEdgeLanePlan[] {
  const plans: IEdgeLanePlan[] = [];
  let previousExitOffset = 0;

  edges.forEach((edge, edgeIndex) => {
    const laneOffsets = laneSets[edgeIndex] ?? [0];
    const span = spans[edgeIndex] ?? { fromDistance: 0, toDistance: 0 };
    const turn = turns[edgeIndex] ?? 'end';
    const arrivalTurn = turns[edgeIndex - 1];
    const connectorSpan = spans[edgeIndex - 1];
    const connectorLength = connectorSpan ? connectorSpan.toDistance - connectorSpan.fromDistance : Number.POSITIVE_INFINITY;
    const firstTurnExit = plans[edgeIndex - 2]?.keyframes.at(-1)?.offsetMeters;
    const turnEntryOffset =
      (arrivalTurn === 'left' || arrivalTurn === 'right') &&
      turns[edgeIndex - 2] === arrivalTurn &&
      connectorLength < uTurnConnectorMeters &&
      firstTurnExit !== undefined
        ? doubleTurnEntryOffset(arrivalTurn, laneOffsets, connectorLength, firstTurnExit)
        : entryLaneOffset(arrivalTurn, laneOffsets, previousExitOffset);
    const exitTarget = exitTargets[edgeIndex] ?? null;
    const arrivesByTurn = isJunctionTurn(arrivalTurn);
    const entryClearance = arrivesByTurn ? junctionClearanceMeters : 0;
    const exitClearance = isJunctionTurn(turn) ? junctionClearanceMeters : 0;
    const corridorMeters = span.toDistance - span.fromDistance - entryClearance - exitClearance;
    const entersInExitLane =
      arrivesByTurn && exitTarget !== null && Math.abs(exitTarget - turnEntryOffset) > sameOffsetMeters && corridorMeters < minimumCorridorMeters;
    const entryOffset = entersInExitLane && exitTarget !== null ? exitTarget : turnEntryOffset;
    const cruiseOffset = nearestOffset(
      laneOffsets,
      exitTarget === null ? entryOffset : entryOffset + Math.sign(exitTarget - entryOffset) * tieBreakMeters,
    );
    const exitOffset = exitTarget ?? straightExitOffset(laneOffsets, cruiseOffset, laneSets[edgeIndex + 1]);
    plans.push({
      edgeId: edge.id,
      fromDistanceMeters: span.fromDistance,
      toDistanceMeters: span.toDistance,
      laneOffsetsMeters: laneOffsets,
      turn,
      keyframes: buildKeyframes(
        span.fromDistance,
        span.toDistance,
        arrivalTurn === 'straight' ? cruiseOffset : entryOffset,
        cruiseOffset,
        exitOffset,
        entryClearance,
        exitClearance,
      ),
    });
    previousExitOffset = exitOffset;
  });

  return plans;
}

function moveMergesOffShortEdges(
  plans: IEdgeLanePlan[],
  laneSets: number[][],
  turns: LaneTurn[],
  spanLengths: number[],
  exitTargets: (number | null)[],
): (number | null)[] {
  const targets = [...exitTargets];
  let moved = false;

  plans.forEach((plan, planIndex) => {
    const cruiseOffset = plan.keyframes[0]?.offsetMeters ?? 0;
    const exitOffset = plan.keyframes[plan.keyframes.length - 1]?.offsetMeters ?? cruiseOffset;
    const mergesHere =
      planIndex > 0 &&
      turns[planIndex] === 'straight' &&
      turns[planIndex - 1] === 'straight' &&
      exitTargets[planIndex] === null &&
      exitTargets[planIndex - 1] === null &&
      (spanLengths[planIndex] ?? 0) < shortEdgeMeters &&
      Math.abs(exitOffset - cruiseOffset) > sameOffsetMeters;

    if (mergesHere) {
      targets[planIndex] = exitOffset;
      targets[planIndex - 1] = nearestOffset(laneSets[planIndex - 1] ?? [exitOffset], exitOffset);
      moved = true;
    }
  });

  return moved ? targets : exitTargets;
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
    const easeFrom = before.easeFromShare ?? 0;
    const easeTo = before.easeToShare ?? 1;
    const easedSpan = smoothstep(easeTo) - smoothstep(easeFrom);

    if (Math.abs(easedSpan) < 1e-9) {
      return before.offsetMeters;
    }

    const eased = (smoothstep(easeFrom + (easeTo - easeFrom) * progress) - smoothstep(easeFrom)) / easedSpan;

    return before.offsetMeters + (after.offsetMeters - before.offsetMeters) * eased;
  }

  return keyframes[keyframes.length - 1]?.offsetMeters ?? first.offsetMeters;
}

export function laneBlendWindows(plan: IEdgeLanePlan): ILaneChangeWindow[] {
  return plan.keyframes.flatMap((keyframe, index) => {
    const next = plan.keyframes[index + 1];

    return keyframe.easeFromShare !== undefined && next
      ? [{ fromDistanceMeters: keyframe.distanceAlongEdgeMeters, toDistanceMeters: next.distanceAlongEdgeMeters }]
      : [];
  });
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

function smoothstep(share: number): number {
  const clamped = clamp(share, 0, 1);

  return clamped * clamped * (3 - 2 * clamped);
}

function smoothStraightSteps(edges: IRoadEdge[], plans: IEdgeLanePlan[], turns: LaneTurn[]): IEdgeLanePlan[] {
  const routeStarts: number[] = [];
  let routeLength = 0;

  for (const plan of plans) {
    routeStarts.push(routeLength);
    routeLength += plan.toDistanceMeters - plan.fromDistanceMeters;
  }

  const toRoute = (planIndex: number, distance: number): number =>
    (routeStarts[planIndex] ?? 0) + distance - (plans[planIndex]?.fromDistanceMeters ?? 0);
  const blocked: [number, number][] = [
    [Number.NEGATIVE_INFINITY, routeEndClearanceMeters],
    [routeLength - routeEndClearanceMeters, Number.POSITIVE_INFINITY],
  ];
  const turnBlocked: [number, number][] = [];
  const steps: IRouteStep[] = [];

  plans.forEach((plan, planIndex) => {
    laneChangeWindows(plan).forEach((window) =>
      blocked.push([toRoute(planIndex, window.fromDistanceMeters), toRoute(planIndex, window.toDistanceMeters)]),
    );
    const nextPlan = plans[planIndex + 1];
    const junctionAt = routeStarts[planIndex + 1];

    if (!nextPlan || junctionAt === undefined) {
      return;
    }

    if (turns[planIndex] !== 'straight') {
      turnBlocked.push([junctionAt - turnClearanceMeters, junctionAt + turnClearanceMeters]);

      return;
    }

    const fromOffset = plan.keyframes[plan.keyframes.length - 1]?.offsetMeters ?? 0;
    const toOffset = nextPlan.keyframes[0]?.offsetMeters ?? fromOffset;

    if (Math.abs(toOffset - fromOffset) > sameOffsetMeters) {
      steps.push({ atMeters: junctionAt, fromOffset, toOffset });
    }
  });

  const coveredEdges = (fromMeters: number, toMeters: number): IRoadEdge[] =>
    edges.filter((_, edgeIndex) => {
      const start = routeStarts[edgeIndex] ?? 0;
      const plan = plans[edgeIndex];
      const end = start + (plan ? plan.toDistanceMeters - plan.fromDistanceMeters : 0);

      return start >= fromMeters - 1e-6 && end <= toMeters + 1e-6;
    });
  const allBlocked = [...blocked, ...turnBlocked];
  const groups = groupSteps(steps, allBlocked).flatMap((group): IStepGroup[] => {
    const first = group[0];
    const last = group[group.length - 1];

    if (!first || !last || isMonotone(group)) {
      return [{ steps: group, holdOffset: null }];
    }

    const holdOffset = chooseHoldOffset(coveredEdges(first.atMeters, last.atMeters), first.fromOffset, last.toOffset);

    return holdOffset === null ? group.map((step) => ({ steps: [step], holdOffset: null })) : [{ steps: group, holdOffset }];
  });
  const transitions = planStepTransitions(groups, allBlocked, blocked);

  return plans.map((plan, planIndex) =>
    transitions.reduce((current, transition) => applyTransition(current, transition, toRoute(planIndex, plan.fromDistanceMeters)), plan),
  );
}

function isBlockedBetween(blocked: [number, number][], fromMeters: number, toMeters: number): boolean {
  return blocked.some(([start, end]) => start < toMeters && end > fromMeters);
}

function groupSteps(steps: IRouteStep[], blocked: [number, number][]): IRouteStep[][] {
  const groups: IRouteStep[][] = [];

  for (const step of steps) {
    const group = groups[groups.length - 1];
    const previous = group?.[group.length - 1];

    if (
      group &&
      previous &&
      step.atMeters - previous.atMeters < stepMergeMeters &&
      !isBlockedBetween(blocked, previous.atMeters, step.atMeters)
    ) {
      group.push(step);
    } else {
      groups.push([step]);
    }
  }

  return groups;
}

function isMonotone(group: IRouteStep[]): boolean {
  const direction = Math.sign((group[0]?.toOffset ?? 0) - (group[0]?.fromOffset ?? 0));

  return group.every((step) => Math.sign(step.toOffset - step.fromOffset) === direction);
}

function chooseHoldOffset(heldEdges: IRoadEdge[], fromOffset: number, toOffset: number): number | null {
  const centers = heldEdges.flatMap((edge) => travelLaneOffsets(edge));
  const dividers = heldEdges.flatMap((edge) => laneDividerOffsets(edge));
  const lowest = Math.min(fromOffset, toOffset, ...centers);
  const highest = Math.max(fromOffset, toOffset, ...centers);
  let best: { offset: number; score: number } | null = null;

  for (let offset = lowest; offset <= highest + 1e-9; offset += holdSearchStepMeters) {
    if (dividers.some((divider) => Math.abs(divider - offset) < holdDividerClearanceMeters)) {
      continue;
    }

    const score =
      Math.max(0, ...heldEdges.map((edge) => Math.min(...travelLaneOffsets(edge).map((center) => Math.abs(center - offset))))) +
      1e-3 * Math.abs(offset - (fromOffset + toOffset) / 2);

    if (!best || score < best.score) {
      best = { offset, score };
    }
  }

  return best?.offset ?? null;
}

function planStepTransitions(
  groups: IStepGroup[],
  blocked: [number, number][],
  hardBlocked: [number, number][],
): IRouteTransition[] {
  return groups.flatMap((group, groupIndex) => {
    const first = group.steps[0];
    const last = group.steps[group.steps.length - 1];

    if (!first || !last) {
      return [];
    }

    const previousEnd = groups[groupIndex - 1]?.steps.at(-1)?.atMeters ?? Number.NEGATIVE_INFINITY;
    const nextStart = groups[groupIndex + 1]?.steps[0]?.atMeters ?? Number.POSITIVE_INFINITY;
    const roomWithin = (limits: [number, number][]): [number, number] => [
      Math.max(
        0,
        Math.min(
          (first.atMeters - previousEnd) / 2,
          ...limits.map(([start, end]) => (start <= first.atMeters ? Math.max(0, first.atMeters - end) : Number.POSITIVE_INFINITY)),
        ),
      ),
      Math.max(
        0,
        Math.min(
          (nextStart - last.atMeters) / 2,
          ...limits.map(([start, end]) => (end >= last.atMeters ? Math.max(0, start - last.atMeters) : Number.POSITIVE_INFINITY)),
        ),
      ),
    ];
    const clearRoom = roomWithin(blocked);
    const [roomBefore, roomAfter] =
      clearRoom[0] + clearRoom[1] + last.atMeters - first.atMeters < minimumStepEaseMeters ? roomWithin(hardBlocked) : clearRoom;
    if (group.holdOffset !== null) {
      return holdTransitions(first, last, group.holdOffset, roomBefore, roomAfter);
    }

    const shift = last.toOffset - first.fromOffset;
    const extraMeters = Math.max(
      0,
      laneShiftMeters(first.fromOffset, last.toOffset, straightTransitionMeters) - (last.atMeters - first.atMeters),
    );
    const afterMeters = Math.max(
      Math.min(roomAfter, extraMeters - Math.min(roomBefore, extraMeters / 2)),
      Math.min(roomAfter, stepPaddingMeters),
    );
    const beforeMeters = Math.max(Math.min(roomBefore, extraMeters - afterMeters), Math.min(roomBefore, stepPaddingMeters));

    return [
      {
        fromMeters: first.atMeters - beforeMeters,
        toMeters: last.atMeters + afterMeters,
        fromOffset: first.fromOffset,
        toOffset: Math.abs(shift) > sameOffsetMeters ? last.toOffset : first.fromOffset,
      },
    ];
  });
}

function holdTransitions(
  first: IRouteStep,
  last: IRouteStep,
  holdOffset: number,
  roomBefore: number,
  roomAfter: number,
): IRouteTransition[] {
  const halfGap = (last.atMeters - first.atMeters) / 2;
  const rampIn = laneShiftMeters(first.fromOffset, holdOffset, straightTransitionMeters);
  const rampOut = laneShiftMeters(holdOffset, last.toOffset, straightTransitionMeters);
  const inAfter = Math.min(halfGap, rampIn / 2);
  const inBefore = Math.min(roomBefore, rampIn - inAfter);
  const outBefore = Math.min(halfGap, rampOut / 2);
  const outAfter = Math.min(roomAfter, rampOut - outBefore);

  return [
    { fromMeters: first.atMeters - inBefore, toMeters: first.atMeters + inAfter, fromOffset: first.fromOffset, toOffset: holdOffset },
    { fromMeters: first.atMeters + inAfter, toMeters: last.atMeters - outBefore, fromOffset: holdOffset, toOffset: holdOffset },
    { fromMeters: last.atMeters - outBefore, toMeters: last.atMeters + outAfter, fromOffset: holdOffset, toOffset: last.toOffset },
  ];
}

function applyTransition(plan: IEdgeLanePlan, transition: IRouteTransition, planRouteStart: number): IEdgeLanePlan {
  const planRouteEnd = planRouteStart + plan.toDistanceMeters - plan.fromDistanceMeters;
  const clipStart = Math.max(transition.fromMeters, planRouteStart);
  const clipEnd = Math.min(transition.toMeters, planRouteEnd);
  const transitionLength = transition.toMeters - transition.fromMeters;

  if (clipEnd - clipStart < 1e-6 || transitionLength < 1e-6) {
    return plan;
  }

  const offsetAtShare = (share: number): number =>
    transition.fromOffset + (transition.toOffset - transition.fromOffset) * smoothstep(share);
  const startDistance = plan.fromDistanceMeters + clipStart - planRouteStart;
  const endDistance = plan.fromDistanceMeters + clipEnd - planRouteStart;
  const easeFromShare = (clipStart - transition.fromMeters) / transitionLength;
  const easeToShare = (clipEnd - transition.fromMeters) / transitionLength;
  const keptKeyframes = plan.keyframes.filter(
    (keyframe) => keyframe.distanceAlongEdgeMeters < startDistance - 1e-6 || keyframe.distanceAlongEdgeMeters > endDistance + 1e-6,
  );
  const keyframes: ILaneKeyframe[] = [
    ...keptKeyframes,
    { distanceAlongEdgeMeters: startDistance, offsetMeters: offsetAtShare(easeFromShare), easeFromShare, easeToShare },
    { distanceAlongEdgeMeters: endDistance, offsetMeters: offsetAtShare(easeToShare) },
  ];

  return {
    ...plan,
    keyframes: keyframes.sort((first, second) => first.distanceAlongEdgeMeters - second.distanceAlongEdgeMeters),
  };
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

function edgeStrategy(strategy: LaneStrategy, touchesUTurn: boolean): LaneStrategy {
  if (!touchesUTurn) {
    return strategy === 'centerline-u-turns' ? 'turn-lanes' : strategy;
  }

  return strategy === 'centerline-u-turns' || strategy === 'legacy' ? 'legacy' : 'inner-lanes';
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

function isJunctionTurn(turn: LaneTurn | undefined): boolean {
  return turn === 'left' || turn === 'right' || turn === 'u-turn';
}

function doubleTurnEntryOffset(turn: 'left' | 'right', laneOffsets: number[], connectorLength: number, firstTurnExit: number): number {
  const fromMatchingLane = turn === 'left' ? laneOffsets : [...laneOffsets].reverse();
  const inward = (offset: number): number => (turn === 'left' ? -offset : offset);
  const roomyLane = fromMatchingLane.find(
    (offset) => (connectorLength - inward(firstTurnExit) - inward(offset)) / 2 >= uTurnMinimumRadiusMeters,
  );

  return roomyLane ?? fromMatchingLane[fromMatchingLane.length - 1] ?? 0;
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
  entryClearance: number,
  exitClearance: number,
): ILaneKeyframe[] {
  const length = toDistance - fromDistance;
  const keyframes: ILaneKeyframe[] = [{ distanceAlongEdgeMeters: fromDistance, offsetMeters: entryOffset }];
  let settledFrom = fromDistance + Math.min(entryClearance, length / 2);

  if (Math.abs(entryOffset - cruiseOffset) > sameOffsetMeters) {
    settledFrom = fromDistance + Math.min(laneShiftMeters(entryOffset, cruiseOffset, entryBlendMeters), entryBlendShare * length);
    keyframes.push({ distanceAlongEdgeMeters: settledFrom, offsetMeters: cruiseOffset });
  }

  if (Math.abs(cruiseOffset - exitOffset) > sameOffsetMeters) {
    const holdMeters = Math.max(
      Math.min(clamp(junctionHoldShare * length, minimumJunctionHoldMeters, maximumJunctionHoldMeters), length / 4),
      Math.min(exitClearance, length / 2),
    );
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
