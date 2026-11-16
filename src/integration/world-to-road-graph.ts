import { locateOnEdge, poseAtLocation } from '../autonomy/path';
import type { IRoadEdge, IRoadGraph, IRoadLocation, IVehicleState } from '../autonomy/types';
import type { CarState, HighwayType, Point, WorldEdge } from '../simulation/types';
import type { World } from '../simulation/world';

export interface IPickedRoadLocation {
  location: IRoadLocation;
  edge: WorldEdge;
  snappedPoint: Point;
  description: string;
}

const speedLimitMpsByHighway: Record<HighwayType, number> = {
  primary: 13.4,
  secondary: 13.4,
  tertiary: 11.2,
  residential: 8.9,
  unclassified: 8.9,
};

const unnamedRoadLabel = 'unnamed road';
const crossStreetSearchHops = 4;

const graphByWorld = new WeakMap<World, IRoadGraph>();

export function buildRoadGraph(world: World): IRoadGraph {
  const cached = graphByWorld.get(world);

  if (cached) {
    return cached;
  }

  const edges: IRoadEdge[] = world.data.edges.map((edge) => ({
    id: String(edge.id),
    from: String(edge.from),
    to: String(edge.to),
    points: edge.points.map(([x, y]) => ({ x, y })),
    lengthMeters: edge.length,
    speedLimitMps: speedLimitMpsByHighway[edge.highway],
    name: edge.name,
    isOneWay: edge.oppositeEdgeId === undefined,
    lanes: edge.lanes,
    width: edge.width,
  }));
  const controlsByNode = new Map(world.data.intersections?.map((intersection) => [intersection.nodeId, intersection.control]));
  const graph: IRoadGraph = {
    nodes: world.data.nodes.map((node) => {
      const kind = controlsByNode.get(node.id);

      return { id: String(node.id), x: node.x, y: node.y, ...(kind === undefined ? {} : { control: { kind } }) };
    }),
    edges,
  };
  graphByWorld.set(world, graph);

  return graph;
}

export function carStateFromVehicle(vehicle: IVehicleState): CarState {
  return {
    x: vehicle.x,
    y: vehicle.y,
    heading: vehicle.heading,
    speed: vehicle.speed,
    steering: vehicle.steeringAngle,
  };
}

export function describeRoadLocation(world: World, location: IRoadLocation): string {
  const edge = world.edgeById(Number(location.edgeId));
  const roadName = edge.name === '' ? unnamedRoadLabel : edge.name;
  const isNearerToStart = location.distanceAlongEdgeMeters <= edge.length / 2;
  const crossStreetName = findCrossStreetName(world, edge, isNearerToStart ? [edge.from, edge.to] : [edge.to, edge.from]);

  return crossStreetName ? `${roadName} near ${crossStreetName}` : roadName;
}

function findCrossStreetName(world: World, edge: WorldEdge, startNodeIds: readonly number[]): string | undefined {
  const visitedNodeIds = new Set<number>(startNodeIds);
  let frontier = [...startNodeIds];

  for (let hop = 0; hop < crossStreetSearchHops && frontier.length > 0; hop++) {
    const nextFrontier: number[] = [];

    for (const nodeId of frontier) {
      for (const touching of [...world.outgoingEdges(nodeId), ...world.incomingEdges(nodeId)]) {
        if (touching.name !== '' && touching.name !== edge.name) {
          return touching.name;
        }

        for (const neighbourId of [touching.from, touching.to]) {
          if (touching.name === edge.name && !visitedNodeIds.has(neighbourId)) {
            visitedNodeIds.add(neighbourId);
            nextFrontier.push(neighbourId);
          }
        }
      }
    }

    frontier = nextFrontier;
  }

  return undefined;
}

export function pickRoadLocation(world: World, point: Point): IPickedRoadLocation {
  const graph = buildRoadGraph(world);
  const nearest = world.nearestEdge(point);
  const snappedPosition = { x: nearest.point[0], y: nearest.point[1] };
  const candidateEdges =
    nearest.edge.oppositeEdgeId === undefined ? [nearest.edge] : [nearest.edge, world.edgeById(nearest.edge.oppositeEdgeId)];
  const candidates = candidateEdges.map((edge) => {
    const location = locateOnEdge(graph, String(edge.id), snappedPosition);
    const lanePose = poseAtLocation(graph, location);

    return { edge, location, laneDistanceMeters: Math.hypot(lanePose.x - point[0], lanePose.y - point[1]) };
  });
  const chosen = candidates.reduce((best, candidate) =>
    candidate.laneDistanceMeters < best.laneDistanceMeters ? candidate : best,
  );

  return {
    location: chosen.location,
    edge: chosen.edge,
    snappedPoint: nearest.point,
    description: describeRoadLocation(world, chosen.location),
  };
}

export function roadLocationAtNode(world: World, nodeId: number, distanceIntoEdgeMeters = 0): IRoadLocation {
  const firstOutgoingEdge = world.outgoingEdges(nodeId)[0];

  if (!firstOutgoingEdge) {
    throw new Error(`Node ${nodeId} has no outgoing road`);
  }

  return {
    edgeId: String(firstOutgoingEdge.id),
    distanceAlongEdgeMeters: Math.min(distanceIntoEdgeMeters, firstOutgoingEdge.length / 2),
  };
}
