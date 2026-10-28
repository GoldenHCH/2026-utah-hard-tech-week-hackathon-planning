import { pointAlongPolyline, polylineLength } from './geometry';
import type {
  IRoadEdge,
  IRoadGraph,
  IRoadLocation,
  IRoadNode,
  IRouteOptions,
  RouteResult,
  TripResult,
} from './types';

interface ISearchEntry {
  key: string;
  nodeId: string;
  arrivalEdgeId: string | null;
  costSeconds: number;
  estimatedTotalSeconds: number;
}

export interface IGraphIndex {
  nodesById: Map<string, IRoadNode>;
  edgesById: Map<string, IRoadEdge>;
  outgoingByNodeId: Map<string, IRoadEdge[]>;
  reverseTwinsByEdgeId: Map<string, Set<string>>;
  maxSpeedLimitMps: number;
}

const sameEdgeOvershootMeters = 1;
const retraceToleranceMeters = 1;
const retraceSampleCount = 8;
const graphIndexCache = new WeakMap<IRoadGraph, IGraphIndex>();

export function edgeTravelTimeSeconds(edge: IRoadEdge): number {
  return edge.lengthMeters / Math.max(edge.speedLimitMps, 0.1);
}

export function indexGraph(graph: IRoadGraph): IGraphIndex {
  const cached = graphIndexCache.get(graph);

  if (cached) {
    return cached;
  }

  const nodesById = new Map(graph.nodes.map((node) => [node.id, node]));
  const edgesById = new Map(graph.edges.map((edge) => [edge.id, edge]));
  const outgoingByNodeId = new Map<string, IRoadEdge[]>();
  let maxSpeedLimitMps = 0.1;

  for (const edge of graph.edges) {
    const outgoing = outgoingByNodeId.get(edge.from) ?? [];
    outgoing.push(edge);
    outgoingByNodeId.set(edge.from, outgoing);
    maxSpeedLimitMps = Math.max(maxSpeedLimitMps, edge.speedLimitMps);
  }

  const reverseTwinsByEdgeId = new Map<string, Set<string>>();

  for (const edge of graph.edges) {
    const twins = (outgoingByNodeId.get(edge.to) ?? []).filter(
      (candidate) => candidate.to === edge.from && retracesEdge(edge, candidate),
    );

    if (twins.length > 0) {
      reverseTwinsByEdgeId.set(edge.id, new Set(twins.map((twin) => twin.id)));
    }
  }

  const index = { nodesById, edgesById, outgoingByNodeId, reverseTwinsByEdgeId, maxSpeedLimitMps };
  graphIndexCache.set(graph, index);

  return index;
}

function retracesEdge(arrivalEdge: IRoadEdge, departureEdge: IRoadEdge): boolean {
  const arrivalLength = polylineLength(arrivalEdge.points);
  const departureLength = polylineLength(departureEdge.points);

  if (Math.abs(arrivalLength - departureLength) > 2 * retraceToleranceMeters) {
    return false;
  }

  for (let sample = 0; sample <= retraceSampleCount; sample++) {
    const fraction = sample / retraceSampleCount;
    const alongArrival = pointAlongPolyline(arrivalEdge.points, arrivalLength * fraction);
    const alongDeparture = pointAlongPolyline(departureEdge.points, departureLength * (1 - fraction));

    if (Math.hypot(alongArrival.x - alongDeparture.x, alongArrival.y - alongDeparture.y) > retraceToleranceMeters) {
      return false;
    }
  }

  return true;
}

function isUTurn(index: IGraphIndex, arrivalEdge: IRoadEdge | undefined, departureEdge: IRoadEdge | undefined): boolean {
  if (!arrivalEdge || !departureEdge) {
    return false;
  }

  return index.reverseTwinsByEdgeId.get(arrivalEdge.id)?.has(departureEdge.id) ?? false;
}

function popCheapest(openEntries: ISearchEntry[]): ISearchEntry | undefined {
  let cheapestIndex = 0;

  for (let i = 1; i < openEntries.length; i++) {
    const candidate = openEntries[i];
    const cheapest = openEntries[cheapestIndex];

    if (candidate && cheapest && candidate.estimatedTotalSeconds < cheapest.estimatedTotalSeconds) {
      cheapestIndex = i;
    }
  }

  return openEntries.splice(cheapestIndex, 1)[0];
}

export function planRoute(
  graph: IRoadGraph,
  startNodeId: string,
  goalNodeId: string,
  options: Partial<IRouteOptions> = {},
): RouteResult {
  const index = indexGraph(graph);
  const goalNode = index.nodesById.get(goalNodeId);

  if (!index.nodesById.has(startNodeId)) {
    return { kind: 'unreachable', reason: `start node ${startNodeId} is not in the road graph` };
  }

  if (!goalNode) {
    return { kind: 'unreachable', reason: `goal node ${goalNodeId} is not in the road graph` };
  }

  const departureEdge = options.departureEdgeId ? index.edgesById.get(options.departureEdgeId) : undefined;
  const heuristicSeconds = (nodeId: string): number => {
    const node = index.nodesById.get(nodeId);

    if (!node) {
      return 0;
    }

    return Math.hypot(goalNode.x - node.x, goalNode.y - node.y) / index.maxSpeedLimitMps;
  };
  const startKey = options.arrivalEdgeId ?? `start:${startNodeId}`;
  const openEntries: ISearchEntry[] = [
    {
      key: startKey,
      nodeId: startNodeId,
      arrivalEdgeId: options.arrivalEdgeId ?? null,
      costSeconds: 0,
      estimatedTotalSeconds: heuristicSeconds(startNodeId),
    },
  ];
  const bestCostByKey = new Map<string, number>([[startKey, 0]]);
  const parentByKey = new Map<string, ISearchEntry | null>([[startKey, null]]);
  const closedKeys = new Set<string>();

  while (openEntries.length > 0) {
    const current = popCheapest(openEntries);

    if (!current || closedKeys.has(current.key)) {
      continue;
    }

    closedKeys.add(current.key);
    const arrivalEdge = current.arrivalEdgeId ? index.edgesById.get(current.arrivalEdgeId) : undefined;

    if (current.nodeId === goalNodeId && !isUTurn(index, arrivalEdge, departureEdge)) {
      return reconstructRoute(current, parentByKey, startKey);
    }

    for (const edge of index.outgoingByNodeId.get(current.nodeId) ?? []) {
      if (closedKeys.has(edge.id) || isUTurn(index, arrivalEdge, edge)) {
        continue;
      }

      const costSeconds = current.costSeconds + edgeTravelTimeSeconds(edge);

      if (costSeconds >= (bestCostByKey.get(edge.id) ?? Number.POSITIVE_INFINITY)) {
        continue;
      }

      bestCostByKey.set(edge.id, costSeconds);
      const entry: ISearchEntry = {
        key: edge.id,
        nodeId: edge.to,
        arrivalEdgeId: edge.id,
        costSeconds,
        estimatedTotalSeconds: costSeconds + heuristicSeconds(edge.to),
      };
      parentByKey.set(edge.id, current);
      openEntries.push(entry);
    }
  }

  return { kind: 'unreachable', reason: `no drivable route from ${startNodeId} to ${goalNodeId}` };
}

function reconstructRoute(
  goalEntry: ISearchEntry,
  parentByKey: Map<string, ISearchEntry | null>,
  startKey: string,
): RouteResult {
  const nodeIds: string[] = [];
  const edgeIds: string[] = [];
  let cursor: ISearchEntry | null | undefined = goalEntry;

  while (cursor) {
    nodeIds.unshift(cursor.nodeId);

    if (cursor.key === startKey) {
      break;
    }

    if (cursor.arrivalEdgeId) {
      edgeIds.unshift(cursor.arrivalEdgeId);
    }

    cursor = parentByKey.get(cursor.key);
  }

  return { kind: 'found', nodeIds, edgeIds, travelTimeSeconds: goalEntry.costSeconds };
}

export function planTrip(graph: IRoadGraph, from: IRoadLocation, to: IRoadLocation): TripResult {
  const index = indexGraph(graph);
  const fromEdge = index.edgesById.get(from.edgeId);
  const toEdge = index.edgesById.get(to.edgeId);

  if (!fromEdge || !toEdge) {
    return { kind: 'unreachable', reason: 'trip endpoint is not on a known road' };
  }

  if (fromEdge.id === toEdge.id && to.distanceAlongEdgeMeters >= from.distanceAlongEdgeMeters - sameEdgeOvershootMeters) {
    const endDistanceMeters = Math.max(to.distanceAlongEdgeMeters, from.distanceAlongEdgeMeters);

    return {
      kind: 'found',
      edgeIds: [fromEdge.id],
      startDistanceMeters: from.distanceAlongEdgeMeters,
      endDistanceMeters,
      travelTimeSeconds: (endDistanceMeters - from.distanceAlongEdgeMeters) / fromEdge.speedLimitMps,
    };
  }

  const route = planRoute(graph, fromEdge.to, toEdge.from, { arrivalEdgeId: fromEdge.id, departureEdgeId: toEdge.id });

  if (route.kind === 'unreachable') {
    return route;
  }

  const remainingOnFirstEdgeSeconds =
    Math.max(0, fromEdge.lengthMeters - from.distanceAlongEdgeMeters) / fromEdge.speedLimitMps;
  const portionOfLastEdgeSeconds = to.distanceAlongEdgeMeters / toEdge.speedLimitMps;

  return {
    kind: 'found',
    edgeIds: [fromEdge.id, ...route.edgeIds, toEdge.id],
    startDistanceMeters: from.distanceAlongEdgeMeters,
    endDistanceMeters: to.distanceAlongEdgeMeters,
    travelTimeSeconds: remainingOnFirstEdgeSeconds + route.travelTimeSeconds + portionOfLastEdgeSeconds,
  };
}
