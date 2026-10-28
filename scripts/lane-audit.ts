import { pointAlongPolyline, polylineLength, projectOntoPolyline } from '../src/autonomy/geometry';
import { laneBlendWindows, laneChangeWindows, laneDividerOffsets, travelLaneOffsets } from '../src/autonomy/lanes';
import { defaultPathBuildOptions } from '../src/autonomy/path';
import { buildSpeedProfile } from '../src/autonomy/speed';
import type { IDrivablePath, IEdgeLanePlan, ILanePath, IPathPoint, IPoint, IRoadEdge, IRoadGraph } from '../src/autonomy/types';

export interface ITurnLaneTally {
  correct: number;
  total: number;
  misses: string[];
}

export interface ILaneAudit {
  evaluatedMeters: number;
  maxCenterDeviationMeters: number;
  offCenterMeters: number;
  worstDividerMetersOnEdge: number;
  dividerMetersTotal: number;
  rightTurns: ITurnLaneTally;
  leftTurns: ITurnLaneTally;
  unassignedMeters: number;
  unsampledTurns: string[];
  clearanceViolations: string[];
  blendsInJunctions: string[];
}

interface IEdgeMeasure {
  distanceAlongEdgeMeters: number;
  lateralMeters: number;
}

interface ITurnSample {
  lateralMeters: number;
}

export const laneCenterToleranceMeters = 0.6;
export const dividerProximityMeters = 0.3;
export const dividerAllowanceMeters = 6;

const turnApproachMeters = 8;
const junctionClearanceMeters = 7;
const straightJunctionMeters = 3;
const junctionMarginMeters = 2;
const windowMarginMeters = 1;
const lookAheadEdges = 4;
const corridorMarginMeters = 3;

function measureOnEdge(edge: IRoadEdge, position: IPoint): IEdgeMeasure {
  const distanceAlongEdgeMeters = projectOntoPolyline(edge.points, position);
  const edgeLength = polylineLength(edge.points);
  const center = pointAlongPolyline(edge.points, distanceAlongEdgeMeters);
  const ahead = pointAlongPolyline(edge.points, Math.min(edgeLength, distanceAlongEdgeMeters + 0.5));
  const behind = pointAlongPolyline(edge.points, Math.max(0, distanceAlongEdgeMeters - 0.5));
  const headingLength = Math.hypot(ahead.x - behind.x, ahead.y - behind.y) || 1;
  const rightX = (ahead.y - behind.y) / headingLength;
  const rightY = -(ahead.x - behind.x) / headingLength;

  return { distanceAlongEdgeMeters, lateralMeters: (position.x - center.x) * rightX + (position.y - center.y) * rightY };
}

function largestAbsoluteOffset(...offsets: (number | undefined)[]): number {
  return Math.max(0, ...offsets.map((offset) => Math.abs(offset ?? 0)));
}

function junctionZoneMeters(plan: IEdgeLanePlan, neighbour: IEdgeLanePlan | undefined, isTurn: boolean): number {
  if (!neighbour) {
    return 0;
  }

  if (!isTurn) {
    return straightJunctionMeters;
  }

  return (
    defaultPathBuildOptions.cornerRadiusMeters +
    largestAbsoluteOffset(...plan.laneOffsetsMeters, ...neighbour.laneOffsetsMeters) +
    junctionMarginMeters
  );
}

function isJunctionTurn(turn: string | undefined): boolean {
  return turn === 'left' || turn === 'right' || turn === 'u-turn';
}

function nearestIndex(offsets: number[], target: number): number {
  let best = 0;

  offsets.forEach((offset, index) => {
    if (Math.abs(offset - target) < Math.abs((offsets[best] ?? offset) - target)) {
      best = index;
    }
  });

  return best;
}

export function auditLaneDiscipline(graph: IRoadGraph, plans: IEdgeLanePlan[], positions: IPoint[]): ILaneAudit {
  const edgesById = new Map(graph.edges.map((edge) => [edge.id, edge]));
  const dividerMetersByPlan = plans.map(() => 0);
  const turnSamplesByPlan: ITurnSample[][] = plans.map(() => []);
  const audit: ILaneAudit = {
    evaluatedMeters: 0,
    maxCenterDeviationMeters: 0,
    offCenterMeters: 0,
    worstDividerMetersOnEdge: 0,
    dividerMetersTotal: 0,
    rightTurns: { correct: 0, total: 0, misses: [] },
    leftTurns: { correct: 0, total: 0, misses: [] },
    unassignedMeters: 0,
    unsampledTurns: [],
    clearanceViolations: [],
    blendsInJunctions: [],
  };
  let planIndex = 0;

  positions.forEach((position, positionIndex) => {
    const previous = positions[positionIndex - 1];
    const stepMeters = previous ? Math.hypot(position.x - previous.x, position.y - previous.y) : 0;
    let assigned: { index: number; measure: IEdgeMeasure } | null = null;

    for (let candidate = planIndex; candidate < Math.min(plans.length, planIndex + lookAheadEdges + 1); candidate++) {
      const plan = plans[candidate];
      const edge = plan ? edgesById.get(plan.edgeId) : undefined;

      if (!plan || !edge) {
        continue;
      }

      const measure = measureOnEdge(edge, position);
      const isInside =
        measure.distanceAlongEdgeMeters > plan.fromDistanceMeters + 0.25 &&
        measure.distanceAlongEdgeMeters < plan.toDistanceMeters - 0.25 &&
        Math.abs(measure.lateralMeters) <= (edge.width ?? 7) / 2 + corridorMarginMeters;

      if (isInside) {
        assigned = { index: candidate, measure };
        break;
      }
    }

    if (!assigned) {
      audit.unassignedMeters += stepMeters;

      return;
    }

    planIndex = assigned.index;
    const plan = plans[planIndex];
    const edge = plan ? edgesById.get(plan.edgeId) : undefined;

    if (!plan || !edge) {
      return;
    }

    const distance = assigned.measure.distanceAlongEdgeMeters;
    const lateral = assigned.measure.lateralMeters;
    const arrivalTurn = plans[planIndex - 1]?.turn;
    const startZone = junctionZoneMeters(plan, plans[planIndex - 1], arrivalTurn === 'left' || arrivalTurn === 'right');
    const endZone = junctionZoneMeters(plan, plans[planIndex + 1], plan.turn === 'left' || plan.turn === 'right');
    const isInJunction = distance < plan.fromDistanceMeters + startZone || distance > plan.toDistanceMeters - endZone;
    const isInside = (window: { fromDistanceMeters: number; toDistanceMeters: number }): boolean =>
      distance > window.fromDistanceMeters - windowMarginMeters && distance < window.toDistanceMeters + windowMarginMeters;
    const isBlending = laneBlendWindows(plan).some(isInside);
    const isChangingLanes = laneChangeWindows(plan).some(isInside);
    const isTurnApproach =
      distance > plan.toDistanceMeters - endZone - turnApproachMeters &&
      distance <= plan.toDistanceMeters - endZone &&
      distance >= plan.fromDistanceMeters + startZone;

    if (isTurnApproach && !isChangingLanes && (plan.turn === 'left' || plan.turn === 'right')) {
      turnSamplesByPlan[planIndex]?.push({ lateralMeters: lateral });
    }

    if (isInJunction || (isChangingLanes && !isBlending)) {
      return;
    }

    const nearDivider = laneDividerOffsets(edge).some((divider) => Math.abs(lateral - divider) < dividerProximityMeters);

    if (!isBlending) {
      const centerDeviation = Math.min(...travelLaneOffsets(edge).map((offset) => Math.abs(lateral - offset)));
      audit.evaluatedMeters += stepMeters;
      audit.maxCenterDeviationMeters = Math.max(audit.maxCenterDeviationMeters, centerDeviation);

      if (centerDeviation > laneCenterToleranceMeters) {
        audit.offCenterMeters += stepMeters;
      }
    }

    if (nearDivider) {
      dividerMetersByPlan[planIndex] = (dividerMetersByPlan[planIndex] ?? 0) + stepMeters;
      audit.dividerMetersTotal += stepMeters;
    }
  });

  audit.worstDividerMetersOnEdge = Math.max(0, ...dividerMetersByPlan);

  plans.forEach((plan, index) => {
    const samples = turnSamplesByPlan[index] ?? [];
    const edge = edgesById.get(plan.edgeId);
    const arrivesByTurn = isJunctionTurn(plans[index - 1]?.turn);
    const leavesByTurn = isJunctionTurn(plan.turn);

    const blendWindows = laneBlendWindows(plan);

    laneChangeWindows(plan).forEach((window) => {
      const isBlend = blendWindows.some(
        (blend) => blend.fromDistanceMeters <= window.fromDistanceMeters + 1e-6 && blend.toDistanceMeters >= window.toDistanceMeters - 1e-6,
      );
      const tooEarly = arrivesByTurn && window.fromDistanceMeters < plan.fromDistanceMeters + junctionClearanceMeters - 1e-6;
      const tooLate = leavesByTurn && window.toDistanceMeters > plan.toDistanceMeters - junctionClearanceMeters + 1e-6;

      if ((tooEarly || tooLate) && isBlend) {
        audit.blendsInJunctions.push(`edge ${plan.edgeId}`);
      } else if (tooEarly || tooLate) {
        audit.clearanceViolations.push(
          `edge ${plan.edgeId} changes lanes ${window.fromDistanceMeters.toFixed(1)}-${window.toDistanceMeters.toFixed(1)} m of ${plan.fromDistanceMeters.toFixed(1)}-${plan.toDistanceMeters.toFixed(1)} m`,
        );
      }
    });

    if ((plan.turn !== 'left' && plan.turn !== 'right') || !edge) {
      return;
    }

    const tally = plan.turn === 'right' ? audit.rightTurns : audit.leftTurns;

    const renderedLanes = travelLaneOffsets(edge);
    const expectedIndex = plan.turn === 'right' ? renderedLanes.length - 1 : 0;
    const expectedCenter = renderedLanes[expectedIndex] ?? Number.NaN;
    tally.total += 1;

    if (samples.length === 0) {
      const plannedOffset = plan.keyframes[plan.keyframes.length - 1]?.offsetMeters ?? Number.NaN;
      audit.unsampledTurns.push(`edge ${plan.edgeId} ${plan.turn}, ${(plan.toDistanceMeters - plan.fromDistanceMeters).toFixed(0)} m`);

      if (Math.abs(plannedOffset - expectedCenter) <= laneCenterToleranceMeters) {
        tally.correct += 1;
      } else {
        tally.misses.push(`edge ${plan.edgeId} ${plan.turn} planned at ${plannedOffset.toFixed(2)} m inside the junction, expected ${expectedCenter.toFixed(2)} m`);
      }

      return;
    }

    const meanLateral = samples.reduce((sum, sample) => sum + sample.lateralMeters, 0) / samples.length;
    const laneIndex = nearestIndex(renderedLanes, meanLateral);

    if (laneIndex === expectedIndex && Math.abs(meanLateral - expectedCenter) <= laneCenterToleranceMeters) {
      tally.correct += 1;

      return;
    }

    tally.misses.push(`edge ${plan.edgeId} ${plan.turn} from lane ${laneIndex + 1}/${renderedLanes.length} at ${meanLateral.toFixed(2)} m`);
  });

  return audit;
}

export function describeLaneAudit(audit: ILaneAudit): string {
  return (
    `${audit.evaluatedMeters.toFixed(0)} m in lane, worst ${audit.maxCenterDeviationMeters.toFixed(2)} m from a lane center, ` +
    `${audit.offCenterMeters.toFixed(1)} m beyond ${laneCenterToleranceMeters} m | ` +
    `divider < ${dividerProximityMeters} m: ${audit.dividerMetersTotal.toFixed(1)} m total, worst edge ${audit.worstDividerMetersOnEdge.toFixed(1)} m | ` +
    `right turns ${audit.rightTurns.correct}/${audit.rightTurns.total} from rightmost, left turns ${audit.leftTurns.correct}/${audit.leftTurns.total} from leftmost`
  );
}

export function laneAuditPassed(audit: ILaneAudit): boolean {
  return (
    audit.evaluatedMeters > 0 &&
    audit.offCenterMeters === 0 &&
    audit.worstDividerMetersOnEdge <= dividerAllowanceMeters &&
    audit.rightTurns.misses.length === 0 &&
    audit.leftTurns.misses.length === 0 &&
    audit.clearanceViolations.length === 0
  );
}

export interface IDrivenSample {
  x: number;
  y: number;
  heading: number;
  speedMps: number;
}

export interface IStraightJunction {
  edgeId: string;
  nextEdgeId: string;
  node: IPoint;
  headingChangeDegrees: number;
  centerlineKinkDegrees: number;
  minSpeedShare: number;
  maxCurvature: number;
  referenceSpeedShare: number;
  referenceCurvature: number;
}

export interface IJunctionLeg {
  lanePath: ILanePath;
  referencePath: IDrivablePath;
}

export const straightJunctionHeadingDegrees = 15;
export const straightJunctionRadiusMeters = 30;
export const straightJunctionClearanceMeters = 80;

function headingOver(points: IPoint[], fromDistance: number, toDistance: number): number {
  const from = pointAlongPolyline(points, fromDistance);
  const to = pointAlongPolyline(points, toDistance);

  return Math.atan2(to.y - from.y, to.x - from.x);
}

function sharpestVertexNear(polylines: IPoint[][], node: IPoint): number {
  const joined = polylines.flatMap((points, index) => (index === 0 ? points : points.slice(1)));
  let sharpest = 0;

  for (let i = 1; i < joined.length - 1; i++) {
    const before = joined[i - 1];
    const vertex = joined[i];
    const after = joined[i + 1];

    if (!before || !vertex || !after || Math.hypot(vertex.x - node.x, vertex.y - node.y) > straightJunctionRadiusMeters) {
      continue;
    }

    const turn = Math.atan2(after.y - vertex.y, after.x - vertex.x) - Math.atan2(vertex.y - before.y, vertex.x - before.x);
    sharpest = Math.max(sharpest, Math.abs(Math.atan2(Math.sin(turn), Math.cos(turn))));
  }

  return (sharpest * 180) / Math.PI;
}

function plannedMinSpeed(path: IDrivablePath, nearPoints: IPathPoint[]): number {
  const profile = buildSpeedProfile(path, 0);
  const fromMeters = Math.min(...nearPoints.map((point) => point.distanceAlongPath));
  const toMeters = Math.max(...nearPoints.map((point) => point.distanceAlongPath));
  const speeds = profile.targetSpeedsMps.filter((_, index) => {
    const distance = profile.distancesMeters[index] ?? Number.NaN;

    return distance >= fromMeters && distance <= toMeters;
  });

  return speeds.length > 0 ? Math.min(...speeds) : 0;
}

function isAlignedWith(heading: number, reference: number): boolean {
  return Math.cos(heading - reference) > 0.9;
}

export function auditStraightJunctions(graph: IRoadGraph, legs: IJunctionLeg[], samples: IDrivenSample[]): IStraightJunction[] {
  const edgesById = new Map(graph.edges.map((edge) => [edge.id, edge]));
  const junctions: IStraightJunction[] = [];

  for (const { lanePath: leg, referencePath } of legs) {
    const spanLengths = leg.lanePlans.map((plan) => plan.toDistanceMeters - plan.fromDistanceMeters);

    leg.lanePlans.forEach((plan, planIndex) => {
      const nextPlan = leg.lanePlans[planIndex + 1];
      const edge = edgesById.get(plan.edgeId);
      const nextEdge = nextPlan ? edgesById.get(nextPlan.edgeId) : undefined;

      if (!nextPlan || !edge || !nextEdge || plan.turn !== 'straight') {
        return;
      }

      const edgeLength = polylineLength(edge.points);
      const incomingHeading = headingOver(edge.points, Math.max(0, edgeLength - 10), edgeLength);
      const outgoingHeading = headingOver(nextEdge.points, 0, Math.min(polylineLength(nextEdge.points), 10));
      const headingChangeDegrees = (Math.abs(Math.atan2(Math.sin(outgoingHeading - incomingHeading), Math.cos(outgoingHeading - incomingHeading))) * 180) / Math.PI;
      const travelledBefore = spanLengths.slice(0, planIndex + 1).reduce((sum, length) => sum + length, 0);
      let clearAhead = 0;

      for (let ahead = planIndex + 1; ahead < leg.lanePlans.length; ahead++) {
        clearAhead += spanLengths[ahead] ?? 0;

        if (leg.lanePlans[ahead]?.turn !== 'straight') {
          break;
        }
      }

      if (
        headingChangeDegrees >= straightJunctionHeadingDegrees ||
        travelledBefore < straightJunctionClearanceMeters ||
        clearAhead < straightJunctionClearanceMeters
      ) {
        return;
      }

      const node = edge.points[edge.points.length - 1] ?? { x: 0, y: 0 };
      const isNear = (point: IPoint): boolean => Math.hypot(point.x - node.x, point.y - node.y) <= straightJunctionRadiusMeters;
      const speedLimitMps = Math.min(edge.speedLimitMps, nextEdge.speedLimitMps);
      const nearSamples = samples.filter((sample) => isNear(sample) && isAlignedWith(sample.heading, incomingHeading));
      const nearPoints = leg.path.points.filter((point) => isNear(point) && isAlignedWith(point.heading, incomingHeading));
      const nearReferencePoints = referencePath.points.filter(
        (point) => isNear(point) && isAlignedWith(point.heading, incomingHeading),
      );

      if (nearSamples.length === 0 || nearPoints.length === 0 || nearReferencePoints.length === 0) {
        return;
      }

      junctions.push({
        edgeId: plan.edgeId,
        nextEdgeId: nextPlan.edgeId,
        node,
        headingChangeDegrees,
        centerlineKinkDegrees: sharpestVertexNear([edge.points, nextEdge.points], node),
        minSpeedShare: Math.min(...nearSamples.map((sample) => sample.speedMps)) / speedLimitMps,
        maxCurvature: Math.max(...nearPoints.map((point) => Math.abs(point.curvature))),
        referenceSpeedShare: plannedMinSpeed(referencePath, nearReferencePoints) / speedLimitMps,
        referenceCurvature: Math.max(...nearReferencePoints.map((point) => Math.abs(point.curvature))),
      });
    });
  }

  return junctions;
}
