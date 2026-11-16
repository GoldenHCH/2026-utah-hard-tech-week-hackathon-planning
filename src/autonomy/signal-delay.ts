import type { IRoadGraph, ITripFound } from './types';

export interface ISignalDelayParameters {
  cycleSeconds: number;
  yellowSeconds: number;
  allRedSeconds: number;
  phases: number;
  stopDelaySeconds: number;
}

export const defaultSignalDelayParameters: Readonly<ISignalDelayParameters> = {
  cycleSeconds: 75,
  yellowSeconds: 3,
  allRedSeconds: 1,
  phases: 2,
  stopDelaySeconds: 2,
};

export function predictSignalDelaySeconds(
  graph: IRoadGraph,
  trip: ITripFound,
  parameters: Readonly<ISignalDelayParameters> = defaultSignalDelayParameters,
): number {
  const edgesById = new Map(graph.edges.map((edge) => [edge.id, edge]));
  const passedNodeIds = new Set<string>();

  for (const [index, edgeId] of trip.edgeIds.entries()) {
    const edge = edgesById.get(edgeId);

    if (!edge) {
      throw new Error(`Unknown trip edge ${edgeId}`);
    }

    const startDistance = index === 0 ? trip.startDistanceMeters : 0;
    const endDistance = index === trip.edgeIds.length - 1 ? trip.endDistanceMeters : edge.lengthMeters;

    if (startDistance < edge.lengthMeters && endDistance >= edge.lengthMeters) {
      passedNodeIds.add(edge.to);
    }
  }

  // Each phase gets cycle / phases; yellow and all-red reduce its green. Red share = 1 - green / cycle.
  const greenSeconds = parameters.cycleSeconds / parameters.phases - parameters.yellowSeconds - parameters.allRedSeconds;
  const redShare = 1 - greenSeconds / parameters.cycleSeconds;
  const signalDelaySeconds = 0.5 * redShare * parameters.cycleSeconds;
  let delaySeconds = 0;

  for (const node of graph.nodes) {
    if (!passedNodeIds.has(node.id)) {
      continue;
    }

    if (node.control?.kind === 'signals') {
      delaySeconds += signalDelaySeconds;
    } else if (node.control?.kind === 'stop') {
      delaySeconds += parameters.stopDelaySeconds;
    }
  }

  return delaySeconds;
}
