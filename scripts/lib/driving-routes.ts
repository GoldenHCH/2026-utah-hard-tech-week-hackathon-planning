import { readFileSync } from 'node:fs';
import { buildTripPath } from '../../src/autonomy/path';
import { planTrip } from '../../src/autonomy/planner';
import { buildSpeedProfile, predictTravelTimeSeconds } from '../../src/autonomy/speed';
import type {
  IDrivablePath,
  IPoint,
  IRoadEdge,
  IRoadGraph,
  IRoadLocation,
  IRoadNode,
  ISpeedProfile,
  IVehicleParameters,
} from '../../src/autonomy/types';
import { buildRoadGraph, describeRoadLocation, roadLocationAtNode } from '../../src/integration/world-to-road-graph';
import type { WorldData } from '../../src/simulation/types';
import { World } from '../../src/simulation/world';

export type RandomSource = () => number;

export interface IPlannedLeg {
  path: IDrivablePath;
  profile: ISpeedProfile;
  predictedSeconds: number;
  edgeIds: string[];
}

export interface IDrivingRoute {
  name: string;
  home: IRoadLocation;
  pickup: IRoadLocation;
  destination: IRoadLocation;
  description: string;
  totalLengthMeters: number;
}

export interface ISlcMap {
  world: World;
  graph: IRoadGraph;
}

const worldPath = new URL('../../public/data/slc-world.json', import.meta.url);
const landmarkStandoffMeters = 8;
const heldOutSeed = 20261028;
const heldOutRouteCount = 6;
const maxSharedDemoEdges = 2;
const minHeldOutRideMeters = 800;
const maxHeldOutRideMeters = 3000;
const minHeldOutTripMeters = 400;
const minPickableEdgeMeters = 40;
const pickMarginMeters = 10;
const gridSize = 6;
const gridBlockMeters = 200;
const gridSpeedLimitMps = 11;
const gridAvenueNames = ['West Temple', 'Main Street', 'State Street', '200 East', '300 East', '400 East'];
const gridStreetNames = ['400 South', '300 South', '200 South', '100 South', 'South Temple', 'North Temple'];

export function createSeededRandom(seed: number): RandomSource {
  let state = seed >>> 0;

  return (): number => {
    state = (state + 0x6d2b79f5) >>> 0;
    let mixed = state;
    mixed = Math.imul(mixed ^ (mixed >>> 15), mixed | 1);
    mixed ^= mixed + Math.imul(mixed ^ (mixed >>> 7), mixed | 61);

    return ((mixed ^ (mixed >>> 14)) >>> 0) / 4294967296;
  };
}

export function randomBetween(random: RandomSource, minimum: number, maximum: number): number {
  return minimum + (maximum - minimum) * random();
}

export function loadSlcMap(): ISlcMap {
  const world = new World(JSON.parse(readFileSync(worldPath, 'utf8')) as WorldData);

  return { world, graph: buildRoadGraph(world) };
}

export function planLeg(
  graph: IRoadGraph,
  from: IRoadLocation,
  to: IRoadLocation,
  startSpeedMps: number,
  vehicleParameters: IVehicleParameters,
): IPlannedLeg | null {
  const trip = planTrip(graph, from, to);

  if (trip.kind === 'unreachable') {
    return null;
  }

  const path = buildTripPath(graph, trip);

  if (path.points.length < 2) {
    return null;
  }

  const profile = buildSpeedProfile(path, startSpeedMps, { maxSpeedMps: vehicleParameters.maxSpeed });

  return { path, profile, predictedSeconds: predictTravelTimeSeconds(path, profile), edgeIds: trip.edgeIds };
}

export function planRideLegs(
  graph: IRoadGraph,
  route: Pick<IDrivingRoute, 'home' | 'pickup' | 'destination'>,
  vehicleParameters: IVehicleParameters,
): IPlannedLeg[] | null {
  const stops = [route.home, route.pickup, route.destination, route.home];
  const legs: IPlannedLeg[] = [];

  for (let stopIndex = 0; stopIndex < stops.length - 1; stopIndex++) {
    const from = stops[stopIndex];
    const to = stops[stopIndex + 1];

    if (!from || !to) {
      return null;
    }

    const leg = planLeg(graph, from, to, 0, vehicleParameters);

    if (!leg) {
      return null;
    }

    legs.push(leg);
  }

  return legs;
}

export function pickableEdges(graph: IRoadGraph): IRoadEdge[] {
  return graph.edges.filter((edge) => edge.lengthMeters >= minPickableEdgeMeters && edge.name !== '' && edge.from !== edge.to);
}

export function randomRoadLocation(random: RandomSource, edges: IRoadEdge[]): IRoadLocation {
  const edge = edges[Math.floor(random() * edges.length)] ?? edges[0];

  if (!edge) {
    throw new Error('No pickable edges');
  }

  return {
    edgeId: edge.id,
    distanceAlongEdgeMeters: randomBetween(random, pickMarginMeters, edge.lengthMeters - pickMarginMeters),
  };
}

export function homeLocation(world: World): IRoadLocation {
  return roadLocationAtNode(world, world.landmark('home').nodeId, landmarkStandoffMeters);
}

export function buildDemoRide(world: World): IDrivingRoute {
  const home = homeLocation(world);
  const pickup = roadLocationAtNode(world, world.landmark('airport').nodeId, landmarkStandoffMeters);
  const destination = roadLocationAtNode(world, world.landmark('venue').nodeId, landmarkStandoffMeters);

  return {
    name: 'demo',
    home,
    pickup,
    destination,
    description: `demo: ${describeRoadLocation(world, pickup)} -> ${describeRoadLocation(world, destination)}`,
    totalLengthMeters: 0,
  };
}

function demoEdgeIds(map: ISlcMap, vehicleParameters: IVehicleParameters): Set<string> {
  const demo = buildDemoRide(map.world);
  const legs = planRideLegs(map.graph, demo, vehicleParameters) ?? [];
  const edgeIds = new Set<string>();

  for (const leg of legs) {
    for (const edgeId of leg.edgeIds) {
      edgeIds.add(edgeId);
      const opposite = map.world.edgeById(Number(edgeId)).oppositeEdgeId;

      if (opposite !== undefined) {
        edgeIds.add(String(opposite));
      }
    }
  }

  return edgeIds;
}

export function buildHeldOutRoutes(map: ISlcMap, vehicleParameters: IVehicleParameters): IDrivingRoute[] {
  const random = createSeededRandom(heldOutSeed);
  const edges = pickableEdges(map.graph);
  const home = homeLocation(map.world);
  const demoEdges = demoEdgeIds(map, vehicleParameters);
  const routes: IDrivingRoute[] = [];
  let attempts = 0;

  while (routes.length < heldOutRouteCount && attempts < 5000) {
    attempts++;
    const pickup = randomRoadLocation(random, edges);
    const destination = randomRoadLocation(random, edges);

    if (pickup.edgeId === destination.edgeId) {
      continue;
    }

    const legs = planRideLegs(map.graph, { home, pickup, destination }, vehicleParameters);

    if (!legs) {
      continue;
    }

    const totalLengthMeters = legs.reduce((sum, leg) => sum + leg.path.totalLengthMeters, 0);

    const tripLengthMeters = legs[1]?.path.totalLengthMeters ?? 0;
    const sharesDemoStreets = (legs[1]?.edgeIds ?? []).filter((edgeId) => demoEdges.has(edgeId)).length > maxSharedDemoEdges;
    const reusesStop = routes.some((route) =>
      [route.pickup.edgeId, route.destination.edgeId].some(
        (edgeId) => edgeId === pickup.edgeId || edgeId === destination.edgeId,
      ),
    );

    if (
      totalLengthMeters < minHeldOutRideMeters ||
      totalLengthMeters > maxHeldOutRideMeters ||
      tripLengthMeters < minHeldOutTripMeters ||
      sharesDemoStreets ||
      reusesStop
    ) {
      continue;
    }

    const index = routes.length + 1;
    routes.push({
      name: `held-out-${index}`,
      home,
      pickup,
      destination,
      description: `held-out-${index}: ${describeRoadLocation(map.world, pickup)} -> ${describeRoadLocation(map.world, destination)}`,
      totalLengthMeters,
    });
  }

  if (routes.length < heldOutRouteCount) {
    throw new Error(`Only found ${routes.length} held-out routes`);
  }

  return routes;
}

export function heldOutEdgeIds(map: ISlcMap, routes: IDrivingRoute[], vehicleParameters: IVehicleParameters): Set<string> {
  const edgeIds = new Set<string>();

  for (const route of routes) {
    const leg = planLeg(map.graph, route.pickup, route.destination, 0, vehicleParameters);

    for (const edgeId of [route.pickup.edgeId, route.destination.edgeId, ...(leg?.edgeIds ?? [])]) {
      edgeIds.add(edgeId);
      const opposite = map.world.edgeById(Number(edgeId)).oppositeEdgeId;

      if (opposite !== undefined) {
        edgeIds.add(String(opposite));
      }
    }
  }

  return edgeIds;
}

function gridNodeId(column: number, row: number): string {
  return `n_${column}_${row}`;
}

function gridAvenueDirection(column: number): 'both' | 'north' | 'south' {
  if (column === 0 || column === gridSize - 1) {
    return 'both';
  }

  return column % 2 === 1 ? 'north' : 'south';
}

export function buildSyntheticGridGraph(): IRoadGraph {
  const nodes: IRoadNode[] = [];
  const edges: IRoadEdge[] = [];
  const nodesById = new Map<string, IRoadNode>();

  for (let column = 0; column < gridSize; column++) {
    for (let row = 0; row < gridSize; row++) {
      const node: IRoadNode = { id: gridNodeId(column, row), x: column * gridBlockMeters, y: row * gridBlockMeters };
      nodes.push(node);
      nodesById.set(node.id, node);
    }
  }

  const nodeAt = (column: number, row: number): IRoadNode => {
    const node = nodesById.get(gridNodeId(column, row));

    if (!node) {
      throw new Error(`missing grid node ${column},${row}`);
    }

    return node;
  };
  const addEdge = (from: IRoadNode, to: IRoadNode, name: string, isOneWay: boolean): void => {
    const middle: IPoint = { x: (from.x + to.x) / 2, y: (from.y + to.y) / 2 };
    edges.push({
      id: `${from.id}->${to.id}`,
      from: from.id,
      to: to.id,
      points: [
        { x: from.x, y: from.y },
        middle,
        { x: middle.x + 0.01 * Math.sign(to.x - from.x), y: middle.y + 0.01 * Math.sign(to.y - from.y) },
        { x: to.x, y: to.y },
      ],
      lengthMeters: Math.hypot(to.x - from.x, to.y - from.y),
      speedLimitMps: gridSpeedLimitMps,
      name,
      isOneWay,
    });
  };

  for (let row = 0; row < gridSize; row++) {
    for (let column = 0; column < gridSize - 1; column++) {
      addEdge(nodeAt(column, row), nodeAt(column + 1, row), gridStreetNames[row] ?? 'Street', false);
      addEdge(nodeAt(column + 1, row), nodeAt(column, row), gridStreetNames[row] ?? 'Street', false);
    }
  }

  for (let column = 0; column < gridSize; column++) {
    const direction = gridAvenueDirection(column);

    for (let row = 0; row < gridSize - 1; row++) {
      if (direction !== 'south') {
        addEdge(nodeAt(column, row), nodeAt(column, row + 1), gridAvenueNames[column] ?? 'Avenue', direction === 'north');
      }

      if (direction !== 'north') {
        addEdge(nodeAt(column, row + 1), nodeAt(column, row), gridAvenueNames[column] ?? 'Avenue', direction === 'south');
      }
    }
  }

  return { nodes, edges };
}

export function streetNameLocator(map: ISlcMap): (point: IPoint) => string {
  return (point: IPoint): string => {
    const name = map.world.nearestEdge([point.x, point.y]).edge.name;

    return name === '' ? 'unnamed road' : name;
  };
}
