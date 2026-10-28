import { pointAlongPolyline, polylineLength, projectOntoPolyline } from '../src/autonomy/geometry';
import { laneChangeWindows, laneDividerOffsets } from '../src/autonomy/lanes';
import { defaultPathBuildOptions } from '../src/autonomy/path';
import type { IEdgeLanePlan, IPoint, IRoadEdge, IRoadGraph } from '../src/autonomy/types';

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
    const isChangingLanes = laneChangeWindows(plan).some(
      (window) =>
        distance > window.fromDistanceMeters - windowMarginMeters && distance < window.toDistanceMeters + windowMarginMeters,
    );
    const isTurnApproach =
      distance > plan.toDistanceMeters - endZone - turnApproachMeters && distance <= plan.toDistanceMeters - endZone;

    if (isTurnApproach && !isChangingLanes && (plan.turn === 'left' || plan.turn === 'right')) {
      turnSamplesByPlan[planIndex]?.push({ lateralMeters: lateral });
    }

    if (isInJunction || isChangingLanes) {
      return;
    }

    const centerDeviation = Math.min(...plan.laneOffsetsMeters.map((offset) => Math.abs(lateral - offset)));
    const nearDivider = laneDividerOffsets(edge).some((divider) => Math.abs(lateral - divider) < dividerProximityMeters);
    audit.evaluatedMeters += stepMeters;
    audit.maxCenterDeviationMeters = Math.max(audit.maxCenterDeviationMeters, centerDeviation);

    if (centerDeviation > laneCenterToleranceMeters) {
      audit.offCenterMeters += stepMeters;
    }

    if (nearDivider) {
      dividerMetersByPlan[planIndex] = (dividerMetersByPlan[planIndex] ?? 0) + stepMeters;
      audit.dividerMetersTotal += stepMeters;
    }
  });

  audit.worstDividerMetersOnEdge = Math.max(0, ...dividerMetersByPlan);

  plans.forEach((plan, index) => {
    const samples = turnSamplesByPlan[index] ?? [];

    if ((plan.turn !== 'left' && plan.turn !== 'right') || samples.length === 0) {
      return;
    }

    const meanLateral = samples.reduce((sum, sample) => sum + sample.lateralMeters, 0) / samples.length;
    const laneIndex = nearestIndex(plan.laneOffsetsMeters, meanLateral);
    const expectedIndex = plan.turn === 'right' ? plan.laneOffsetsMeters.length - 1 : 0;
    const tally = plan.turn === 'right' ? audit.rightTurns : audit.leftTurns;
    tally.total += 1;

    if (laneIndex === expectedIndex) {
      tally.correct += 1;

      return;
    }

    tally.misses.push(`edge ${plan.edgeId} ${plan.turn} from lane ${laneIndex + 1}/${plan.laneOffsetsMeters.length} at ${meanLateral.toFixed(2)} m`);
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
    audit.leftTurns.misses.length === 0
  );
}
