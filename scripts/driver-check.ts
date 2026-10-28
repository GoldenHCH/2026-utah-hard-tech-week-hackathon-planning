import { computeControl } from '../src/autonomy/controller';
import { laneChangeWindows, laneDividerOffsets, laneOffsetAt, travelLaneOffsets } from '../src/autonomy/lanes';
import { buildDrivablePath, buildLanePath, defaultPathBuildOptions } from '../src/autonomy/path';
import { planRoute, planTrip } from '../src/autonomy/planner';
import { RideDriver } from '../src/autonomy/ride';
import type { IRideRequest, RideState } from '../src/autonomy/ride';
import { buildSpeedProfile, predictTravelTimeSeconds } from '../src/autonomy/speed';
import { defaultVehicleParameters } from '../src/autonomy/types';
import type { IDrivablePath, IPoint, IRoadEdge, IRoadGraph, IRoadNode, IVehicleState } from '../src/autonomy/types';
import { stepVehicle } from '../src/autonomy/vehicle';
import { auditLaneDiscipline, describeLaneAudit, laneAuditPassed } from './lane-audit';

interface ICheckRow {
  name: string;
  passed: boolean;
  details: string;
}

interface IRouteCase {
  name: string;
  nodeChain: [number, number][];
  startFraction: number;
  endFraction: number;
}

interface IRouteDriveResult {
  meanCrossTrackMeters: number;
  maxCrossTrackMeters: number;
  completionSeconds: number;
  predictedSeconds: number;
  finalDistanceMeters: number;
  finalSpeedMps: number;
  pathLengthMeters: number;
  positions: IPoint[];
}

interface ITurnSummary {
  turnCount: number;
  leftTurnCount: number;
  oneWayEdgeCount: number;
}

const gridSize = 6;
const blockMeters = 200;
const speedLimitMps = 11;
const checkDt = 0.05;
const avenueNames = ['West Temple', 'Main Street', 'State Street', '200 East', '300 East', '400 East'];
const streetNames = ['400 South', '300 South', '200 South', '100 South', 'South Temple', 'North Temple'];
const expectedRideOrder: RideState[] = [
  'OWNER_WINDOW_OPEN',
  'RIDE_REQUESTED',
  'DRIVING_TO_PICKUP',
  'ARRIVED_AT_PICKUP',
  'PASSENGER_ONBOARD',
  'DRIVING_TO_DESTINATION',
  'TRIP_COMPLETED',
  'RETURNING_TO_OWNER',
  'PARKED_AT_OWNER',
];
const rows: ICheckRow[] = [];

function nodeId(column: number, row: number): string {
  return `n_${column}_${row}`;
}

function edgeId(fromId: string, toId: string): string {
  return `${fromId}->${toId}`;
}

function avenueDirection(column: number): 'both' | 'north' | 'south' {
  if (column === 0 || column === gridSize - 1) {
    return 'both';
  }

  return column % 2 === 1 ? 'north' : 'south';
}

function buildGridGraph(): IRoadGraph {
  const nodes: IRoadNode[] = [];
  const edges: IRoadEdge[] = [];

  for (let column = 0; column < gridSize; column++) {
    for (let row = 0; row < gridSize; row++) {
      nodes.push({ id: nodeId(column, row), x: column * blockMeters, y: row * blockMeters });
    }
  }

  nodes.push({ id: 'n_island', x: 1500, y: 1500 });

  const addEdge = (from: IRoadNode, to: IRoadNode, name: string, isOneWay: boolean): void => {
    const middle: IPoint = { x: (from.x + to.x) / 2, y: (from.y + to.y) / 2 };
    const points: IPoint[] = [{ x: from.x, y: from.y }, middle, { x: middle.x + 0.01 * Math.sign(to.x - from.x), y: middle.y + 0.01 * Math.sign(to.y - from.y) }, { x: to.x, y: to.y }];
    edges.push({
      id: edgeId(from.id, to.id),
      from: from.id,
      to: to.id,
      points,
      lengthMeters: Math.hypot(to.x - from.x, to.y - from.y),
      speedLimitMps,
      name,
      isOneWay,
    });
  };
  const nodeAt = (column: number, row: number): IRoadNode => {
    const node = nodes.find((candidate) => candidate.id === nodeId(column, row));

    if (!node) {
      throw new Error(`missing grid node ${column},${row}`);
    }

    return node;
  };

  for (let row = 0; row < gridSize; row++) {
    for (let column = 0; column < gridSize - 1; column++) {
      addEdge(nodeAt(column, row), nodeAt(column + 1, row), streetNames[row] ?? 'Street', false);
      addEdge(nodeAt(column + 1, row), nodeAt(column, row), streetNames[row] ?? 'Street', false);
    }
  }

  for (let column = 0; column < gridSize; column++) {
    const direction = avenueDirection(column);

    for (let row = 0; row < gridSize - 1; row++) {
      if (direction !== 'south') {
        addEdge(nodeAt(column, row), nodeAt(column, row + 1), avenueNames[column] ?? 'Avenue', direction === 'north');
      }

      if (direction !== 'north') {
        addEdge(nodeAt(column, row + 1), nodeAt(column, row), avenueNames[column] ?? 'Avenue', direction === 'south');
      }
    }
  }

  return { nodes, edges };
}

function record(name: string, passed: boolean, details: string): void {
  rows.push({ name, passed, details });
}

function safely(name: string, check: () => void): void {
  try {
    check();
  } catch (error) {
    record(name, false, `threw: ${error instanceof Error ? error.message : String(error)}`);
  }
}

function chainToEdgeIds(chain: [number, number][]): string[] {
  const edgeIds: string[] = [];

  for (let i = 1; i < chain.length; i++) {
    const from = chain[i - 1];
    const to = chain[i];

    if (from && to) {
      edgeIds.push(edgeId(nodeId(from[0], from[1]), nodeId(to[0], to[1])));
    }
  }

  return edgeIds;
}

function summarizeTurns(graph: IRoadGraph, edgeIds: string[]): ITurnSummary {
  const edges = edgeIds.map((id) => graph.edges.find((edge) => edge.id === id)).filter((edge): edge is IRoadEdge => !!edge);
  const directionOf = (edge: IRoadEdge): IPoint => {
    const first = edge.points[0] ?? { x: 0, y: 0 };
    const last = edge.points[edge.points.length - 1] ?? first;

    return { x: last.x - first.x, y: last.y - first.y };
  };
  let turnCount = 0;
  let leftTurnCount = 0;

  for (let i = 1; i < edges.length; i++) {
    const previous = edges[i - 1];
    const current = edges[i];

    if (!previous || !current) {
      continue;
    }

    const incoming = directionOf(previous);
    const outgoing = directionOf(current);
    const turnCross = incoming.x * outgoing.y - incoming.y * outgoing.x;

    if (Math.abs(turnCross) > 1e-6) {
      turnCount++;
      leftTurnCount += turnCross > 0 ? 1 : 0;
    }
  }

  return { turnCount, leftTurnCount, oneWayEdgeCount: edges.filter((edge) => edge.isOneWay).length };
}

function distanceToPolyline(points: IPoint[], position: IPoint): number {
  let best = Number.POSITIVE_INFINITY;

  for (let i = 1; i < points.length; i++) {
    const start = points[i - 1];
    const end = points[i];

    if (!start || !end) {
      continue;
    }

    const segmentX = end.x - start.x;
    const segmentY = end.y - start.y;
    const lengthSquared = segmentX * segmentX + segmentY * segmentY;
    const fraction =
      lengthSquared > 1e-12
        ? Math.min(1, Math.max(0, ((position.x - start.x) * segmentX + (position.y - start.y) * segmentY) / lengthSquared))
        : 0;
    best = Math.min(best, Math.hypot(position.x - start.x - segmentX * fraction, position.y - start.y - segmentY * fraction));
  }

  return best;
}

function makeEdge(id: string, from: string, to: string, points: IPoint[], isOneWay: boolean): IRoadEdge {
  let lengthMeters = 0;

  for (let i = 1; i < points.length; i++) {
    const start = points[i - 1];
    const end = points[i];

    if (start && end) {
      lengthMeters += Math.hypot(end.x - start.x, end.y - start.y);
    }
  }

  return { id, from, to, points, lengthMeters, speedLimitMps, name: id, isOneWay };
}

function graphFromEdges(edges: IRoadEdge[]): IRoadGraph {
  const nodes = new Map<string, IRoadNode>();

  for (const edge of edges) {
    const first = edge.points[0] ?? { x: 0, y: 0 };
    const last = edge.points[edge.points.length - 1] ?? first;
    nodes.set(edge.from, { id: edge.from, x: first.x, y: first.y });
    nodes.set(edge.to, { id: edge.to, x: last.x, y: last.y });
  }

  return { nodes: [...nodes.values()], edges };
}

function maxSampleHeadingChange(path: IDrivablePath): number {
  let worst = 0;

  for (let i = 2; i < path.points.length; i++) {
    const before = path.points[i - 2];
    const middle = path.points[i - 1];
    const after = path.points[i];

    if (!before || !middle || !after) {
      continue;
    }

    const incomingHeading = Math.atan2(middle.y - before.y, middle.x - before.x);
    const outgoingHeading = Math.atan2(after.y - middle.y, after.x - middle.x);
    worst = Math.max(worst, Math.abs(Math.atan2(Math.sin(outgoingHeading - incomingHeading), Math.cos(outgoingHeading - incomingHeading))));
  }

  return worst;
}

function minimumPathRadius(path: IDrivablePath): number {
  const maxCurvature = Math.max(...path.points.map((point) => Math.abs(point.curvature)));

  return maxCurvature > 1e-9 ? 1 / maxCurvature : Number.POSITIVE_INFINITY;
}

function driveRoute(graph: IRoadGraph, edgeIds: string[], startDistance: number, endDistance: number, dt: number): IRouteDriveResult {
  return drivePath(buildDrivablePath(graph, edgeIds, { startDistanceMeters: startDistance, endDistanceMeters: endDistance }), dt);
}

function drivePath(path: IDrivablePath, dt: number): IRouteDriveResult {
  const profile = buildSpeedProfile(path, 0);
  const startPoint = path.points[0];
  const finalPoint = path.points[path.points.length - 1];

  if (!startPoint || !finalPoint) {
    throw new Error('empty path');
  }

  let vehicle: IVehicleState = { x: startPoint.x, y: startPoint.y, heading: startPoint.heading, speed: 0, steeringAngle: 0 };
  let tracking = { nearestIndex: 0 };
  let elapsedSeconds = 0;
  let stationarySeconds = 0;
  let hasMoved = false;
  let crossTrackSum = 0;
  let crossTrackMax = 0;
  let sampleCount = 0;
  let completionSeconds = Number.NaN;
  const positions: IPoint[] = [];

  while (elapsedSeconds < 1200) {
    const output = computeControl(vehicle, path, profile, tracking);
    const crossTrackMeters = distanceToPolyline(path.points, vehicle);
    tracking = output.tracking;
    crossTrackSum += crossTrackMeters;
    crossTrackMax = Math.max(crossTrackMax, crossTrackMeters);
    sampleCount++;
    vehicle = stepVehicle(vehicle, output.command, defaultVehicleParameters, dt);
    positions.push({ x: vehicle.x, y: vehicle.y });
    elapsedSeconds += dt;
    hasMoved = hasMoved || vehicle.speed > 1;

    if (hasMoved && vehicle.speed < 0.01) {
      if (Number.isNaN(completionSeconds)) {
        completionSeconds = elapsedSeconds;
      }

      stationarySeconds += dt;

      if (stationarySeconds >= 1) {
        break;
      }
    } else {
      stationarySeconds = 0;
      completionSeconds = Number.NaN;
    }
  }

  return {
    meanCrossTrackMeters: crossTrackSum / Math.max(1, sampleCount),
    maxCrossTrackMeters: crossTrackMax,
    completionSeconds,
    predictedSeconds: predictTravelTimeSeconds(path, profile),
    finalDistanceMeters: Math.hypot(finalPoint.x - vehicle.x, finalPoint.y - vehicle.y),
    finalSpeedMps: vehicle.speed,
    pathLengthMeters: path.totalLengthMeters,
    positions,
  };
}

function checkRouteCase(graph: IRoadGraph, routeCase: IRouteCase, dt: number, label: string): void {
  safely(label, () => {
    const edgeIds = chainToEdgeIds(routeCase.nodeChain);
    const missing = edgeIds.filter((id) => !graph.edges.some((edge) => edge.id === id));

    if (missing.length > 0) {
      record(label, false, `route uses missing or wrong-way edges: ${missing.join(', ')}`);

      return;
    }

    const turns = summarizeTurns(graph, edgeIds);
    const firstEdge = graph.edges.find((edge) => edge.id === edgeIds[0]);
    const lastEdge = graph.edges.find((edge) => edge.id === edgeIds[edgeIds.length - 1]);
    const result = driveRoute(
      graph,
      edgeIds,
      (firstEdge?.lengthMeters ?? 0) * routeCase.startFraction,
      (lastEdge?.lengthMeters ?? 0) * routeCase.endFraction,
      dt,
    );
    const passed =
      turns.turnCount >= 3 &&
      turns.leftTurnCount >= 1 &&
      turns.oneWayEdgeCount >= 1 &&
      result.meanCrossTrackMeters < 0.5 &&
      result.maxCrossTrackMeters < 1.5 &&
      result.finalDistanceMeters <= 2 &&
      result.finalSpeedMps < 0.2 &&
      !Number.isNaN(result.completionSeconds);
    record(
      label,
      passed,
      `${result.pathLengthMeters.toFixed(0)} m, ${turns.turnCount} turns (${turns.leftTurnCount} left), ${turns.oneWayEdgeCount} one-way edges | ` +
        `CTE mean ${result.meanCrossTrackMeters.toFixed(3)} m max ${result.maxCrossTrackMeters.toFixed(3)} m | ` +
        `done ${result.completionSeconds.toFixed(1)} s (pred ${result.predictedSeconds.toFixed(1)} s) | ` +
        `stop ${result.finalDistanceMeters.toFixed(2)} m from end at ${result.finalSpeedMps.toFixed(2)} m/s`,
    );
  });
}

function runToState(driver: RideDriver, target: RideState, maxSeconds: number): void {
  const deadline = driver.getTimeSeconds() + maxSeconds;

  while (driver.getState() !== target && driver.getTimeSeconds() < deadline) {
    driver.tick(checkDt);
  }
}

function formatClock(seconds: number): string {
  const minutes = Math.floor(seconds / 60);
  const remainder = seconds - minutes * 60;

  return `${String(minutes).padStart(2, '0')}:${remainder.toFixed(1).padStart(4, '0')}`;
}

function statesMatch(actual: RideState[], expected: RideState[]): boolean {
  return actual.length === expected.length && actual.every((state, stateIndex) => state === expected[stateIndex]);
}

function main(): void {
  const graph = buildGridGraph();

  safely('A* far corners', () => {
    const route = planRoute(graph, nodeId(0, 0), nodeId(5, 5));
    const passed = route.kind === 'found' && route.nodeIds.length === 11;
    record(
      'A* far corners',
      passed,
      route.kind === 'found'
        ? `${nodeId(0, 0)} -> ${nodeId(5, 5)}: ${route.nodeIds.length} nodes, ${route.edgeIds.length} edges, predicted ${route.travelTimeSeconds.toFixed(1)} s`
        : route.reason,
    );
  });

  safely('A* unreachable target', () => {
    const route = planRoute(graph, nodeId(0, 0), 'n_island');
    const unknown = planRoute(graph, nodeId(0, 0), 'n_does_not_exist');
    record(
      'A* unreachable target',
      route.kind === 'unreachable' && unknown.kind === 'unreachable',
      `${route.kind === 'unreachable' ? route.reason : 'found?!'}; ${unknown.kind === 'unreachable' ? unknown.reason : 'found?!'}`,
    );
  });

  safely('Zero steering drives straight', () => {
    let vehicle: IVehicleState = { x: 0, y: 0, heading: 0, speed: 0, steeringAngle: 0 };

    while (vehicle.x < 100) {
      vehicle = stepVehicle(vehicle, { steeringAngle: 0, acceleration: vehicle.speed < 10 ? 2 : 0 }, defaultVehicleParameters, checkDt);
    }

    record('Zero steering drives straight', Math.abs(vehicle.y) < 0.01, `x ${vehicle.x.toFixed(2)} m, lateral drift ${vehicle.y.toExponential(2)} m`);
  });

  safely('Constant steering circle radius', () => {
    const steeringAngle = 0.3;
    const expectedRadius = defaultVehicleParameters.wheelbaseMeters / Math.tan(steeringAngle);
    let vehicle: IVehicleState = { x: 0, y: 0, heading: 0, speed: 5, steeringAngle };
    const trace: IPoint[] = [{ x: 0, y: 0 }];
    let turned = 0;

    while (turned < 2 * Math.PI) {
      const next = stepVehicle(vehicle, { steeringAngle, acceleration: 0 }, defaultVehicleParameters, checkDt);
      turned += Math.abs(Math.atan2(Math.sin(next.heading - vehicle.heading), Math.cos(next.heading - vehicle.heading)));
      vehicle = next;
      trace.push({ x: vehicle.x, y: vehicle.y });
    }

    const first = trace[0];
    const second = trace[Math.floor(trace.length / 3)];
    const third = trace[Math.floor((2 * trace.length) / 3)];

    if (!first || !second || !third) {
      throw new Error('trace too short');
    }

    const sideA = Math.hypot(second.x - first.x, second.y - first.y);
    const sideB = Math.hypot(third.x - second.x, third.y - second.y);
    const sideC = Math.hypot(first.x - third.x, first.y - third.y);
    const doubleArea = Math.abs((second.x - first.x) * (third.y - first.y) - (second.y - first.y) * (third.x - first.x));
    const measuredRadius = (sideA * sideB * sideC) / (2 * doubleArea);
    const relativeError = Math.abs(measuredRadius - expectedRadius) / expectedRadius;
    record(
      'Constant steering circle radius',
      relativeError < 0.02,
      `steer ${steeringAngle} rad: measured ${measuredRadius.toFixed(3)} m vs L/tan ${expectedRadius.toFixed(3)} m (${(relativeError * 100).toFixed(3)}% off)`,
    );
  });

  const routeCases: IRouteCase[] = [
    {
      name: 'Zigzag north-east',
      nodeChain: [[0, 0], [1, 0], [1, 1], [1, 2], [2, 2], [3, 2], [3, 3], [3, 4], [4, 4], [5, 4]],
      startFraction: 0.4,
      endFraction: 0.6,
    },
    {
      name: 'Southbound one-ways',
      nodeChain: [[5, 5], [4, 5], [4, 4], [4, 3], [3, 3], [2, 3], [2, 2], [2, 1], [3, 1], [4, 1]],
      startFraction: 0.3,
      endFraction: 0.5,
    },
    {
      name: 'Loop with right turns',
      nodeChain: [[2, 0], [3, 0], [3, 1], [3, 2], [2, 2], [1, 2], [1, 3], [1, 4], [2, 4], [3, 4], [4, 4], [4, 3]],
      startFraction: 0.5,
      endFraction: 0.5,
    },
  ];

  for (const routeCase of routeCases) {
    checkRouteCase(graph, routeCase, checkDt, `Route: ${routeCase.name}`);
  }

  const firstRoute = routeCases[0];

  if (firstRoute) {
    checkRouteCase(graph, firstRoute, 1 / 30, `Route: ${firstRoute.name} @ dt 1/30`);
    checkRouteCase(graph, firstRoute, 1 / 120, `Route: ${firstRoute.name} @ dt 1/120`);
  }

  const ownerHome = { edgeId: edgeId(nodeId(0, 1), nodeId(1, 1)), distanceAlongEdgeMeters: 100 };
  const fullRideRequest: IRideRequest = {
    id: 'ride-1',
    pickup: { edgeId: edgeId(nodeId(3, 2), nodeId(3, 3)), distanceAlongEdgeMeters: 120 },
    destination: { edgeId: edgeId(nodeId(5, 4), nodeId(4, 4)), distanceAlongEdgeMeters: 80 },
  };
  const driver = new RideDriver({
    graph,
    ownerHome,
    windowOpensAtSeconds: 0,
    windowClosesAtSeconds: 3600,
    boardingWaitSeconds: 20,
    returnBufferSeconds: 300,
  });
  let fullRideTimelineText = '';

  safely('Full ride end to end', () => {
    const decision = driver.requestRide(fullRideRequest);
    runToState(driver, 'PARKED_AT_OWNER', 3600);
    const timeline = driver.getTimeline();
    const states = timeline.map((entry) => entry.state);
    fullRideTimelineText = timeline
      .map((entry) => `  ${formatClock(entry.atSeconds)}  ${entry.state.padEnd(24)} ${entry.detail}`)
      .join('\n');
    record(
      'Full ride end to end',
      decision.accepted && statesMatch(states, expectedRideOrder),
      `${decision.reason}; ${states.length} states in order, parked at ${formatClock(driver.getTimeSeconds())}`,
    );

    const predicted = decision.predictedReturnAtSeconds ?? Number.NaN;
    const actual = driver.getActualReturnAtSeconds() ?? Number.NaN;
    const delta = actual - predicted;
    const tolerance = Math.max(10, 0.05 * predicted);
    record(
      'Predicted vs actual return',
      Math.abs(delta) <= tolerance,
      `predicted ${predicted.toFixed(1)} s, actual ${actual.toFixed(1)} s, delta ${delta >= 0 ? '+' : ''}${delta.toFixed(1)} s (tolerance ${tolerance.toFixed(1)} s)`,
    );
  });

  safely('New request after parking resets', () => {
    const timelineLengthBefore = driver.getTimeline().length;
    const decision = driver.requestRide({
      id: 'ride-2',
      pickup: { edgeId: edgeId(nodeId(1, 1), nodeId(2, 1)), distanceAlongEdgeMeters: 150 },
      destination: { edgeId: edgeId(nodeId(2, 1), nodeId(2, 0)), distanceAlongEdgeMeters: 100 },
    });
    runToState(driver, 'PARKED_AT_OWNER', 3600);
    const states = driver.getTimeline().slice(timelineLengthBefore).map((entry) => entry.state);
    const predicted = decision.predictedReturnAtSeconds ?? Number.NaN;
    const actual = driver.getActualReturnAtSeconds() ?? Number.NaN;
    record(
      'New request after parking resets',
      decision.accepted && statesMatch(states, expectedRideOrder.slice(1)) && actual > predicted - 60,
      `ride-2 ${decision.reason}; ${states.length} new states in order; return pred ${predicted.toFixed(1)} s actual ${actual.toFixed(1)} s`,
    );
  });

  const runDeclineCase = (
    label: string,
    windowClosesAtSeconds: number,
    returnBufferSeconds: number,
    expectedReasonFor: (predictedReturnAtSeconds: number) => string | null,
  ): void => {
    safely(label, () => {
      const shortWindowDriver = new RideDriver({
        graph,
        ownerHome,
        windowOpensAtSeconds: 0,
        windowClosesAtSeconds,
        boardingWaitSeconds: 20,
        returnBufferSeconds,
      });
      const startPose = shortWindowDriver.getVehicle();
      const decision = shortWindowDriver.requestRide({
        id: 'ride-late',
        pickup: { edgeId: edgeId(nodeId(5, 5), nodeId(4, 5)), distanceAlongEdgeMeters: 100 },
        destination: { edgeId: edgeId(nodeId(0, 4), nodeId(0, 3)), distanceAlongEdgeMeters: 100 },
      });
      runToState(shortWindowDriver, 'PARKED_AT_OWNER', 60);
      const endPose = shortWindowDriver.getVehicle();
      const states = shortWindowDriver.getTimeline().map((entry) => entry.state);
      const stayedHome = Math.hypot(endPose.x - startPose.x, endPose.y - startPose.y) < 0.01;
      record(
        label,
        !decision.accepted &&
          decision.predictedReturnAtSeconds !== null &&
          decision.reason === expectedReasonFor(decision.predictedReturnAtSeconds) &&
          stayedHome &&
          statesMatch(states, ['OWNER_WINDOW_OPEN', 'RIDE_REQUESTED', 'DECLINED', 'RETURNING_TO_OWNER', 'PARKED_AT_OWNER']),
        `"${decision.reason}" (predicted return ${(decision.predictedReturnAtSeconds ?? Number.NaN).toFixed(0)} s, window closes ${windowClosesAtSeconds} s, ` +
          `buffer ${returnBufferSeconds} s); states ${states.join(' > ')}`,
      );
    });
  };

  runDeclineCase('Late request declined', 300, 120, (predicted) =>
    predicted > 300 ? `would return ${Math.ceil((predicted - 300) / 60)} min late` : null,
  );
  runDeclineCase('Buffer-cutting request declined', 600, 300, (predicted) =>
    predicted <= 600 ? `would cut into the 5 min return buffer by ${Math.ceil((predicted - (600 - 300)) / 60)} min` : null,
  );

  safely('Backtracking point stays in lane', () => {
    const polylines: IPoint[][] = [
      [{ x: 0, y: 0 }, { x: 10, y: 0 }, { x: 9.9, y: 0.01 }, { x: 20, y: 0 }],
      [{ x: 0, y: 0 }, { x: 10, y: 0 }, { x: 8, y: 0.1 }, { x: 20, y: 0 }],
    ];
    const allowedMeters = defaultPathBuildOptions.laneOffsetMeters + 0.5;
    const results = polylines.map((points) => {
      const edge = makeEdge('backtrack', 'b0', 'b1', points, false);
      const path = buildDrivablePath(graphFromEdges([edge]), [edge.id]);
      const worst = path.points.length > 1 ? Math.max(...path.points.map((point) => distanceToPolyline(points, point))) : Number.NaN;
      const maxX = Math.max(...path.points.map((point) => point.x));

      return { worst, maxX, pointCount: path.points.length };
    });
    record(
      'Backtracking point stays in lane',
      results.every((result) => result.pointCount > 1 && result.worst <= allowedMeters),
      results
        .map(
          (result, caseIndex) =>
            `case ${caseIndex + 1}: ${result.pointCount} samples, max ${result.worst.toFixed(3)} m from centerline (limit ${allowedMeters.toFixed(2)}), max x ${result.maxX.toFixed(2)}`,
        )
        .join('; '),
    );
  });

  safely('Collinear vertices keep the fillet', () => {
    const points: IPoint[] = [{ x: -100, y: 0 }, { x: -2, y: 0 }, { x: 0, y: 0 }, { x: 0, y: 2 }, { x: 0, y: 100 }];
    const edge = makeEdge('collinear', 'c0', 'c1', points, true);
    const path = buildDrivablePath(graphFromEdges([edge]), [edge.id]);
    const radius = minimumPathRadius(path);
    const result = drivePath(path, checkDt);
    const minTurnRadius = defaultPathBuildOptions.minTurnRadiusMeters;
    record(
      'Collinear vertices keep the fillet',
      radius >= minTurnRadius &&
        Math.abs(radius - defaultPathBuildOptions.cornerRadiusMeters) <= 1 &&
        result.maxCrossTrackMeters < 0.5 &&
        result.finalDistanceMeters <= 2,
      `fillet radius ${radius.toFixed(2)} m (configured ${defaultPathBuildOptions.cornerRadiusMeters}, min turn ${minTurnRadius.toFixed(2)}) | ` +
        `CTE mean ${result.meanCrossTrackMeters.toFixed(3)} m max ${result.maxCrossTrackMeters.toFixed(3)} m | stop ${result.finalDistanceMeters.toFixed(2)} m from end`,
    );
  });

  safely('One-way loop arcs A->B->A', () => {
    const arc = (fromAngle: number, toAngle: number): IPoint[] =>
      Array.from({ length: 13 }, (_, step) => {
        const angle = fromAngle + ((toAngle - fromAngle) * step) / 12;

        return { x: 50 + 50 * Math.cos(angle), y: 50 * Math.sin(angle) };
      });
    const northArc = makeEdge('A->B', 'A', 'B', arc(Math.PI, 0), true);
    const southArc = makeEdge('B->A', 'B', 'A', arc(0, -Math.PI), true);
    const straightOut = makeEdge('C->D', 'C', 'D', [{ x: 0, y: 300 }, { x: 100, y: 300 }], false);
    const straightBack = makeEdge('D->C', 'D', 'C', [{ x: 100, y: 300 }, { x: 0, y: 300 }], false);
    const loopGraph = graphFromEdges([northArc, southArc, straightOut, straightBack]);
    const route = planRoute(loopGraph, 'B', 'A', { arrivalEdgeId: northArc.id });
    const trip = planTrip(
      loopGraph,
      { edgeId: northArc.id, distanceAlongEdgeMeters: 30 },
      { edgeId: southArc.id, distanceAlongEdgeMeters: 30 },
    );
    const uTurn = planRoute(loopGraph, 'D', 'C', { arrivalEdgeId: straightOut.id });
    record(
      'One-way loop arcs A->B->A',
      route.kind === 'found' && trip.kind === 'found' && trip.edgeIds.join(',') === 'A->B,B->A' && uTurn.kind === 'unreachable',
      `A* after A->B to A: ${route.kind === 'found' ? route.edgeIds.join(',') : route.reason}; ` +
        `trip: ${trip.kind === 'found' ? `${trip.edgeIds.join(' > ')} ${trip.travelTimeSeconds.toFixed(1)} s` : trip.reason}; ` +
        `true U-turn on straight two-way still rejected: ${uTurn.kind}`,
    );
  });

  safely('Two-point 20 m path from rest', () => {
    const path: IDrivablePath = {
      points: [
        { x: 0, y: 0, heading: 0, curvature: 0, distanceAlongPath: 0, speedLimitMps, isTighterThanVehicle: false },
        { x: 20, y: 0, heading: 0, curvature: 0, distanceAlongPath: 20, speedLimitMps, isTighterThanVehicle: false },
      ],
      totalLengthMeters: 20,
    };
    const profile = buildSpeedProfile(path, 0);
    const result = drivePath(path, checkDt);
    record(
      'Two-point 20 m path from rest',
      result.finalDistanceMeters <= 2 && result.finalSpeedMps < 0.2 && !Number.isNaN(result.completionSeconds),
      `${profile.distancesMeters.length} profile samples, peak target ${Math.max(...profile.targetSpeedsMps).toFixed(2)} m/s | ` +
        `done ${result.completionSeconds.toFixed(1)} s (pred ${result.predictedSeconds.toFixed(1)} s) | stop ${result.finalDistanceMeters.toFixed(2)} m from end at ${result.finalSpeedMps.toFixed(2)} m/s`,
    );
  });

  safely('10-point 60 m radius curve', () => {
    const curveRadius = 60;
    const points: IPoint[] = Array.from({ length: 10 }, (_, step) => {
      const angle = ((Math.PI / 2) * step) / 9;

      return { x: curveRadius * Math.sin(angle), y: curveRadius - curveRadius * Math.cos(angle) };
    });
    const edge = makeEdge('curve', 'k0', 'k1', points, true);
    const path = buildDrivablePath(graphFromEdges([edge]), [edge.id]);
    const deviation = Math.max(...path.points.map((point) => Math.abs(Math.hypot(point.x, point.y - curveRadius) - curveRadius)));
    const result = drivePath(path, checkDt);
    record(
      '10-point 60 m radius curve',
      result.meanCrossTrackMeters < 0.5 && deviation < 0.5 && result.finalDistanceMeters <= 2,
      `path min radius ${minimumPathRadius(path).toFixed(1)} m, max ${deviation.toFixed(3)} m off the true arc | ` +
        `CTE mean ${result.meanCrossTrackMeters.toFixed(3)} m max ${result.maxCrossTrackMeters.toFixed(3)} m | stop ${result.finalDistanceMeters.toFixed(2)} m from end`,
    );
  });

  safely('Adjacent fillets on a 6 m segment', () => {
    const points: IPoint[] = [{ x: -20, y: 0 }, { x: 0, y: 0 }, { x: 0, y: 6 }, { x: 20, y: 6 }];
    const edge = makeEdge('jog', 'j0', 'j1', points, true);
    const path = buildDrivablePath(graphFromEdges([edge]), [edge.id]);
    const radius = minimumPathRadius(path);
    const worstTurnDegrees = (maxSampleHeadingChange(path) * 180) / Math.PI;
    const tightSamples = path.points.filter((point) => point.isTighterThanVehicle).length;
    const result = drivePath(path, checkDt);
    record(
      'Adjacent fillets on a 6 m segment',
      path.points.length > 1 &&
        radius >= 2 &&
        worstTurnDegrees < 90 &&
        result.finalDistanceMeters <= 2 &&
        result.finalSpeedMps < 0.2 &&
        result.maxCrossTrackMeters < 0.5,
      `min radius ${radius.toFixed(2)} m (${tightSamples} samples marked tighter than vehicle), worst sample turn ${worstTurnDegrees.toFixed(1)} deg | ` +
        `CTE mean ${result.meanCrossTrackMeters.toFixed(3)} m max ${result.maxCrossTrackMeters.toFixed(3)} m | ` +
        `done ${result.completionSeconds.toFixed(1)} s | stop ${result.finalDistanceMeters.toFixed(2)} m from end at ${result.finalSpeedMps.toFixed(2)} m/s`,
    );
  });

  safely('Shallow 1 degree bend over 300 m', () => {
    const bendRadians = Math.PI / 180;
    const points: IPoint[] = [
      { x: 0, y: 0 },
      { x: 300, y: 0 },
      { x: 300 + 300 * Math.cos(bendRadians), y: 300 * Math.sin(bendRadians) },
    ];
    const edge = makeEdge('shallow', 's0', 's1', points, true);
    const path = buildDrivablePath(graphFromEdges([edge]), [edge.id]);
    const deviation = path.points.length > 1 ? Math.max(...path.points.map((point) => distanceToPolyline(points, point))) : Number.NaN;
    record(
      'Shallow 1 degree bend over 300 m',
      path.points.length > 1 && deviation < 0.3,
      `${path.points.length} samples, max ${deviation.toFixed(3)} m from centerline (a straight chord would be ${(300 * Math.sin(bendRadians / 2)).toFixed(3)} m)`,
    );
  });

  safely('Reverse-twin set rejects both twins', () => {
    const outbound = makeEdge('A->B', 'A', 'B', [{ x: 0, y: 0 }, { x: 100, y: 0 }], false);
    const firstTwin = makeEdge('B->A#1', 'B', 'A', [{ x: 100, y: 0 }, { x: 0, y: 0 }], false);
    const secondTwin = makeEdge('B->A#2', 'B', 'A', [{ x: 100, y: 0 }, { x: 50, y: 0.2 }, { x: 0, y: 0 }], false);
    const twinGraph = graphFromEdges([outbound, firstTwin, secondTwin]);
    const route = planRoute(twinGraph, 'B', 'A', { arrivalEdgeId: outbound.id });
    const fromRest = planRoute(twinGraph, 'B', 'A');
    record(
      'Reverse-twin set rejects both twins',
      route.kind === 'unreachable' && fromRest.kind === 'found',
      `after A->B: ${route.kind === 'unreachable' ? route.reason : `found ${route.edgeIds.join(',')}`}; ` +
        `from rest at B: ${fromRest.kind === 'found' ? fromRest.edgeIds.join(',') : fromRest.reason}`,
    );
  });

  safely('Lane centers match the rendered dividers', () => {
    const mismatches: string[] = [];
    let laneCount = 0;

    for (let lanes = 1; lanes <= 7; lanes++) {
      for (const isOneWay of [true, false]) {
        const width = lanes * 3.5;
        const edge: IRoadEdge = { ...makeEdge('lane-sample', 'a', 'b', [{ x: 0, y: 0 }, { x: 100, y: 0 }], isOneWay), lanes, width };
        const boundaries = [-width / 2, ...laneDividerOffsets(edge), width / 2];
        const centers = travelLaneOffsets(edge);
        const expectedCount = isOneWay ? lanes : lanes === 1 ? 1 : Math.floor(lanes / 2);
        laneCount += centers.length;

        centers.forEach((center) => {
          const between = boundaries.some(
            (boundary, index) => index > 0 && Math.abs(center - ((boundaries[index - 1] ?? 0) + boundary) / 2) < 1e-9,
          );
          const isRightOfCenter = isOneWay || center > 0;
          const isSharedLaneRightHalf = !isOneWay && lanes === 1 && Math.abs(center - width / 4) < 1e-9;

          if (!(between || isSharedLaneRightHalf) || !isRightOfCenter) {
            mismatches.push(`${lanes}${isOneWay ? '1w' : '2w'} @ ${center}`);
          }
        });

        if (centers.length !== expectedCount) {
          mismatches.push(`${lanes}${isOneWay ? '1w' : '2w'} has ${centers.length} travel lanes`);
        }
      }
    }

    record(
      'Lane centers match the rendered dividers',
      mismatches.length === 0,
      `${laneCount} travel lanes over 1-7 lane one-way and two-way roads | ${mismatches.length === 0 ? 'all midway between dividers, two-way lanes right of center, one-lane two-way at W/4' : mismatches.join(', ')}`,
    );
  });

  safely('Lane-aware zigzag on multi-lane roads', () => {
    const laneEdges: IRoadEdge[] = [
      { ...makeEdge('L-east', 'z0', 'z1', [{ x: 0, y: 0 }, { x: 200, y: 0 }], true), lanes: 4, width: 14 },
      { ...makeEdge('L-south', 'z1', 'z2', [{ x: 200, y: 0 }, { x: 200, y: -200 }], false), lanes: 5, width: 17.5 },
      { ...makeEdge('L-north', 'z2', 'z1', [{ x: 200, y: -200 }, { x: 200, y: 0 }], false), lanes: 5, width: 17.5 },
      { ...makeEdge('L-east-2', 'z2', 'z3', [{ x: 200, y: -200 }, { x: 400, y: -200 }], true), lanes: 4, width: 14 },
      { ...makeEdge('L-east-3', 'z3', 'z4', [{ x: 400, y: -200 }, { x: 600, y: -200 }], false), lanes: 3, width: 10.5 },
    ];
    const laneGraph = graphFromEdges(laneEdges);
    const edgeIds = ['L-east', 'L-south', 'L-east-2', 'L-east-3'];
    const lanePath = buildLanePath(laneGraph, edgeIds, { startDistanceMeters: 20, endDistanceMeters: 180 });
    const result = drivePath(lanePath.path, checkDt);
    const audit = auditLaneDiscipline(laneGraph, lanePath.lanePlans, result.positions);
    record(
      'Lane-aware zigzag on multi-lane roads',
      lanePath.strategy === 'turn-lanes' &&
        laneAuditPassed(audit) &&
        audit.rightTurns.total === 1 &&
        audit.leftTurns.total === 1 &&
        result.meanCrossTrackMeters < 0.1 &&
        result.maxCrossTrackMeters < 0.5 &&
        result.finalDistanceMeters <= 2,
      `${lanePath.strategy} | ${describeLaneAudit(audit)} | ` +
        `CTE mean ${result.meanCrossTrackMeters.toFixed(3)} m max ${result.maxCrossTrackMeters.toFixed(3)} m | stop ${result.finalDistanceMeters.toFixed(2)} m from end`,
    );
  });

  safely('Double left through a 20 m connector keeps the leftmost lane', () => {
    const connectorEdges: IRoadEdge[] = [
      { ...makeEdge('D-east', 'd0', 'd1', [{ x: 0, y: 0 }, { x: 200, y: 0 }], true), lanes: 4, width: 14 },
      { ...makeEdge('D-north', 'd1', 'd2', [{ x: 200, y: 0 }, { x: 200, y: 20 }], true), lanes: 2, width: 7 },
      { ...makeEdge('D-west', 'd2', 'd3', [{ x: 200, y: 20 }, { x: 0, y: 20 }], true), lanes: 4, width: 14 },
    ];
    const lanePath = buildLanePath(graphFromEdges(connectorEdges), ['D-east', 'D-north', 'D-west'], {
      startDistanceMeters: 20,
      endDistanceMeters: 180,
    });
    const receivingPlan = lanePath.lanePlans[2];
    const entryOffset = receivingPlan?.keyframes[0]?.offsetMeters ?? Number.NaN;
    const leftmostOffset = receivingPlan?.laneOffsetsMeters[0] ?? Number.NaN;
    const result = drivePath(lanePath.path, checkDt);
    record(
      'Double left through a 20 m connector keeps the leftmost lane',
      lanePath.strategy === 'turn-lanes' &&
        Math.abs(entryOffset - leftmostOffset) < 1e-6 &&
        result.maxCrossTrackMeters < 1 &&
        result.finalDistanceMeters <= 2,
      `${lanePath.strategy} | enters the 4-lane road at ${entryOffset.toFixed(2)} m (leftmost ${leftmostOffset.toFixed(2)} m) | ` +
        `CTE mean ${result.meanCrossTrackMeters.toFixed(3)} m max ${result.maxCrossTrackMeters.toFixed(3)} m | stop ${result.finalDistanceMeters.toFixed(2)} m from end`,
    );
  });

  safely('No lane change inside junctions on a 10 m connector', () => {
    const connectorEdges: IRoadEdge[] = [
      { ...makeEdge('J-east', 'j0', 'j1', [{ x: 0, y: 0 }, { x: 200, y: 0 }], true), lanes: 4, width: 14 },
      { ...makeEdge('J-north', 'j1', 'j2', [{ x: 200, y: 0 }, { x: 200, y: 10 }], true), lanes: 4, width: 14 },
      { ...makeEdge('J-east-2', 'j2', 'j3', [{ x: 200, y: 10 }, { x: 400, y: 10 }], true), lanes: 4, width: 14 },
    ];
    const lanePath = buildLanePath(graphFromEdges(connectorEdges), ['J-east', 'J-north', 'J-east-2'], {
      startDistanceMeters: 20,
      endDistanceMeters: 180,
    });
    const connectorPlan = lanePath.lanePlans[1];
    const changesOnConnector = connectorPlan ? laneChangeWindows(connectorPlan).length : Number.NaN;
    const connectorOffset = connectorPlan?.keyframes[0]?.offsetMeters ?? Number.NaN;
    const result = drivePath(lanePath.path, checkDt);
    record(
      'No lane change inside junctions on a 10 m connector',
      changesOnConnector === 0 && result.maxCrossTrackMeters < 1 && result.finalDistanceMeters <= 2,
      `${lanePath.strategy} | connector between a left and a right turn: ${changesOnConnector} lane changes, held at ${connectorOffset.toFixed(2)} m | ` +
        `CTE mean ${result.meanCrossTrackMeters.toFixed(3)} m max ${result.maxCrossTrackMeters.toFixed(3)} m | stop ${result.finalDistanceMeters.toFixed(2)} m from end`,
    );
  });

  safely('Short wider segment between narrow ones stays off its dividers', () => {
    const segmentEdges: IRoadEdge[] = [
      { ...makeEdge('W-1', 'w0', 'w1', [{ x: 0, y: 0 }, { x: 200, y: 0 }], true), lanes: 2, width: 7 },
      { ...makeEdge('W-2', 'w1', 'w2', [{ x: 200, y: 0 }, { x: 240, y: 0 }], true), lanes: 3, width: 10.5 },
      { ...makeEdge('W-3', 'w2', 'w3', [{ x: 240, y: 0 }, { x: 440, y: 0 }], true), lanes: 2, width: 7 },
    ];
    const segmentGraph = graphFromEdges(segmentEdges);
    const lanePath = buildLanePath(segmentGraph, ['W-1', 'W-2', 'W-3'], { startDistanceMeters: 20, endDistanceMeters: 180 });
    const result = drivePath(lanePath.path, checkDt);
    const audit = auditLaneDiscipline(segmentGraph, lanePath.lanePlans, result.positions);
    record(
      'Short wider segment between narrow ones stays off its dividers',
      audit.worstDividerMetersOnEdge <= 3 && audit.offCenterMeters === 0 && result.maxCrossTrackMeters < 0.5,
      `${lanePath.strategy} | divider < 0.3 m: ${audit.dividerMetersTotal.toFixed(1)} m, worst edge ${audit.worstDividerMetersOnEdge.toFixed(1)} m | ` +
        `worst ${audit.maxCenterDeviationMeters.toFixed(2)} m from a lane center | CTE max ${result.maxCrossTrackMeters.toFixed(3)} m`,
    );
  });

  safely('Lane step between two short edges has no jump', () => {
    const stepEdges: IRoadEdge[] = [
      { ...makeEdge('S-east', 's0', 's1', [{ x: 0, y: 0 }, { x: 200, y: 0 }], true), lanes: 2, width: 7 },
      { ...makeEdge('S-north-1', 's1', 's2', [{ x: 200, y: 0 }, { x: 200, y: 6 }], true), lanes: 2, width: 7 },
      { ...makeEdge('S-north-2', 's2', 's3', [{ x: 200, y: 6 }, { x: 200, y: 12 }], true), lanes: 3, width: 10.5 },
      { ...makeEdge('S-west', 's3', 's4', [{ x: 200, y: 12 }, { x: 0, y: 12 }], true), lanes: 2, width: 7 },
    ];
    const lanePath = buildLanePath(graphFromEdges(stepEdges), ['S-east', 'S-north-1', 'S-north-2', 'S-west'], {
      startDistanceMeters: 20,
      endDistanceMeters: 180,
    });
    const firstShort = lanePath.lanePlans[1];
    const secondShort = lanePath.lanePlans[2];
    const jumpMeters =
      firstShort && secondShort
        ? Math.abs(laneOffsetAt(firstShort, firstShort.toDistanceMeters) - laneOffsetAt(secondShort, secondShort.fromDistanceMeters))
        : Number.NaN;
    const result = drivePath(lanePath.path, checkDt);
    record(
      'Lane step between two short edges has no jump',
      jumpMeters < 0.05 && result.maxCrossTrackMeters < 1.5 && result.finalDistanceMeters <= 2,
      `${lanePath.strategy} | offset jump at the node ${jumpMeters.toFixed(3)} m (1.750 m before the fix) | 12 m U-turn connector | ` +
        `CTE mean ${result.meanCrossTrackMeters.toFixed(3)} m max ${result.maxCrossTrackMeters.toFixed(3)} m | stop ${result.finalDistanceMeters.toFixed(2)} m from end`,
    );
  });

  const nameWidth = Math.max(...rows.map((row) => row.name.length), 5);
  console.log(`\n${'Check'.padEnd(nameWidth)}  Result  Details`);
  console.log(`${'-'.repeat(nameWidth)}  ------  ${'-'.repeat(60)}`);

  for (const row of rows) {
    console.log(`${row.name.padEnd(nameWidth)}  ${row.passed ? 'PASS  ' : 'FAIL  '}  ${row.details}`);
  }

  const failedCount = rows.filter((row) => !row.passed).length;
  console.log(`\nFull ride timeline (mm:ss simulated):\n${fullRideTimelineText}`);
  console.log(`\n${rows.length - failedCount}/${rows.length} checks passed`);
  process.exitCode = failedCount > 0 ? 1 : 0;
}

main();
