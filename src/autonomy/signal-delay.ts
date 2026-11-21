import { cumulativeTravelSeconds } from './speed';
import type { IDrivablePath, IRoadGraph, ISpeedProfile, ITripFound } from './types';

export type ApproachControlKind = 'signals' | 'stop' | 'yield' | 'none';

export type ApproachControlLookup = (edgeId: string) => ApproachControlKind;

export interface ISignalTimingOracle {
  controlAt: ApproachControlLookup;
  secondsUntilGreen: (edgeId: string, atSeconds: number) => number;
  isPermissiveTurn: (edgeId: string, nextEdgeId: string) => boolean;
}

export interface ISignalDelayParameters {
  stopLossSeconds: number;
  stopSignDelaySeconds: number;
  queueAllowanceSeconds: number;
  slowdownShare: number;
  unforeseenStopSeconds: number;
  permissiveTurnSeconds: number;
  yieldAllowanceSeconds: number;
}

export interface IControlledApproach {
  edgeId: string;
  kind: ApproachControlKind;
  tripDistanceMeters: number;
  nextEdgeId: string | null;
}

export const defaultSignalDelayParameters: Readonly<ISignalDelayParameters> = {
  stopLossSeconds: 6,
  stopSignDelaySeconds: 6,
  queueAllowanceSeconds: 4,
  slowdownShare: 0.03,
  unforeseenStopSeconds: 2,
  permissiveTurnSeconds: 20,
  yieldAllowanceSeconds: 2,
};

export function controlledApproaches(graph: IRoadGraph, trip: ITripFound, controlAt: ApproachControlLookup): IControlledApproach[] {
  const edgesById = new Map(graph.edges.map((edge) => [edge.id, edge]));
  const approaches: IControlledApproach[] = [];
  let travelled = 0;

  for (const [index, edgeId] of trip.edgeIds.entries()) {
    const edge = edgesById.get(edgeId);

    if (!edge) {
      throw new Error(`Unknown trip edge ${edgeId}`);
    }

    const isLastEdge = index === trip.edgeIds.length - 1;
    const startDistance = index === 0 ? trip.startDistanceMeters : 0;
    const endDistance = isLastEdge ? trip.endDistanceMeters : edge.lengthMeters;
    const crossesEnd = isLastEdge ? endDistance > edge.lengthMeters : endDistance >= edge.lengthMeters;
    travelled += Math.max(0, Math.min(endDistance, edge.lengthMeters) - startDistance);

    if (startDistance >= edge.lengthMeters || !crossesEnd) {
      continue;
    }

    const kind = controlAt(edgeId);

    if (kind === 'signals' || kind === 'stop' || kind === 'yield') {
      approaches.push({ edgeId, kind, tripDistanceMeters: travelled, nextEdgeId: trip.edgeIds[index + 1] ?? null });
    }
  }

  return approaches;
}

export function predictSignalDelaySeconds(
  graph: IRoadGraph,
  trip: ITripFound,
  path: IDrivablePath,
  profile: ISpeedProfile,
  oracle: ISignalTimingOracle,
  departAtSeconds: number,
  parameters: Readonly<ISignalDelayParameters> = defaultSignalDelayParameters,
): number {
  const approaches = controlledApproaches(graph, trip, oracle.controlAt);
  const tripLength = approaches.length > 0 ? tripLengthMeters(graph, trip) : 0;
  const scale = tripLength > 0 ? path.totalLengthMeters / tripLength : 1;
  const times = cumulativeTravelSeconds(profile);
  const totalFreeSeconds = times[times.length - 1] ?? 0;
  let delay = 0;

  for (const approach of approaches) {
    if (approach.kind === 'yield') {
      delay += parameters.yieldAllowanceSeconds;
      continue;
    }

    delay += parameters.unforeseenStopSeconds;

    if (approach.kind === 'stop') {
      delay += parameters.stopSignDelaySeconds;
      continue;
    }

    const freeSeconds = freeFlowSecondsAt(profile, times, approach.tripDistanceMeters * scale);
    const arrival = departAtSeconds + freeSeconds * (1 + parameters.slowdownShare) + delay;
    const wait = oracle.secondsUntilGreen(approach.edgeId, arrival);

    if (wait > 0) {
      delay += wait + parameters.stopLossSeconds + parameters.queueAllowanceSeconds;
    } else {
      delay += oracle.secondsUntilGreen(approach.edgeId, arrival - parameters.stopLossSeconds - parameters.queueAllowanceSeconds);
    }

    if (approach.nextEdgeId !== null && oracle.isPermissiveTurn(approach.edgeId, approach.nextEdgeId)) {
      delay += parameters.permissiveTurnSeconds;
    }
  }

  return delay + parameters.slowdownShare * totalFreeSeconds;
}

function tripLengthMeters(graph: IRoadGraph, trip: ITripFound): number {
  const edgesById = new Map(graph.edges.map((edge) => [edge.id, edge]));
  let length = 0;

  for (const [index, edgeId] of trip.edgeIds.entries()) {
    const edge = edgesById.get(edgeId);

    if (!edge) {
      continue;
    }

    const startDistance = index === 0 ? trip.startDistanceMeters : 0;
    const endDistance = index === trip.edgeIds.length - 1 ? trip.endDistanceMeters : edge.lengthMeters;
    length += Math.max(0, Math.min(endDistance, edge.lengthMeters) - startDistance);
  }

  return length;
}

function freeFlowSecondsAt(profile: ISpeedProfile, times: readonly number[], distanceMeters: number): number {
  const distances = profile.distancesMeters;
  const last = distances.length - 1;

  if (last < 1) {
    return 0;
  }

  if (distanceMeters >= (distances[last] ?? 0)) {
    return times[last] ?? 0;
  }

  let low = 0;
  let high = last;

  while (high - low > 1) {
    const middle = Math.floor((low + high) / 2);

    if ((distances[middle] ?? 0) <= distanceMeters) {
      low = middle;
    } else {
      high = middle;
    }
  }

  const start = distances[low] ?? 0;
  const span = (distances[high] ?? start) - start;
  const fraction = span > 0 ? Math.min(1, Math.max(0, (distanceMeters - start) / span)) : 0;

  return (times[low] ?? 0) + fraction * ((times[high] ?? 0) - (times[low] ?? 0));
}
