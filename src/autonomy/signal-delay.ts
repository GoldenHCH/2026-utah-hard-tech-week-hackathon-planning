import type { IRoadGraph, ITripFound } from './types';

export type ApproachControlKind = 'signals' | 'stop' | 'yield' | 'none';

export type ApproachControlLookup = (edgeId: string) => ApproachControlKind;

export interface ISignalDelayParameters {
  cycleSeconds: number;
  yellowSeconds: number;
  allRedSeconds: number;
  phases: number;
  stopLossSeconds: number;
  stopSignDelaySeconds: number;
  confidenceZ: number;
}

export interface ISignalDelayStatistics {
  meanSeconds: number;
  deviationSeconds: number;
}

export const defaultSignalDelayParameters: Readonly<ISignalDelayParameters> = {
  cycleSeconds: 75,
  yellowSeconds: 3,
  allRedSeconds: 1,
  phases: 2,
  stopLossSeconds: 6,
  stopSignDelaySeconds: 6,
  confidenceZ: 1.28,
};

export function signalDelayStatistics(parameters: Readonly<ISignalDelayParameters> = defaultSignalDelayParameters): ISignalDelayStatistics {
  const greenSeconds = parameters.cycleSeconds / parameters.phases - parameters.yellowSeconds - parameters.allRedSeconds;
  const redSeconds = parameters.cycleSeconds - greenSeconds;
  const stopChance = redSeconds / parameters.cycleSeconds;
  const loss = parameters.stopLossSeconds;
  const meanSeconds = stopChance * (redSeconds / 2 + loss);
  const meanSquare = stopChance * ((redSeconds * redSeconds) / 3 + redSeconds * loss + loss * loss);

  return { meanSeconds, deviationSeconds: Math.sqrt(Math.max(0, meanSquare - meanSeconds * meanSeconds)) };
}

export function predictSignalDelaySeconds(
  graph: IRoadGraph,
  trip: ITripFound,
  controlAt: ApproachControlLookup,
  parameters: Readonly<ISignalDelayParameters> = defaultSignalDelayParameters,
): number {
  const edgesById = new Map(graph.edges.map((edge) => [edge.id, edge]));
  let lights = 0;
  let stopSigns = 0;

  for (const [index, edgeId] of trip.edgeIds.entries()) {
    const edge = edgesById.get(edgeId);

    if (!edge) {
      throw new Error(`Unknown trip edge ${edgeId}`);
    }

    const isLastEdge = index === trip.edgeIds.length - 1;
    const startDistance = index === 0 ? trip.startDistanceMeters : 0;
    const endDistance = isLastEdge ? trip.endDistanceMeters : edge.lengthMeters;
    const crossesEnd = isLastEdge ? endDistance > edge.lengthMeters : endDistance >= edge.lengthMeters;

    if (startDistance >= edge.lengthMeters || !crossesEnd) {
      continue;
    }

    const control = controlAt(edgeId);

    if (control === 'signals') {
      lights += 1;
    } else if (control === 'stop') {
      stopSigns += 1;
    }
  }

  const statistics = signalDelayStatistics(parameters);

  return lights * statistics.meanSeconds + parameters.confidenceZ * statistics.deviationSeconds * Math.sqrt(lights) + stopSigns * parameters.stopSignDelaySeconds;
}
