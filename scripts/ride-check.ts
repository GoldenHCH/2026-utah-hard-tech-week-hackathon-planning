import { readFileSync } from 'node:fs';
import { buildTripLanePath } from '../src/autonomy/path';
import { planTrip } from '../src/autonomy/planner';
import type { IRoadLocation } from '../src/autonomy/types';
import { DemoScenario } from '../src/integration/demo-scenario';
import { RideSimulation } from '../src/integration/ride-simulation';
import type { IRideSnapshot } from '../src/integration/ride-simulation';
import {
  buildRoadGraph,
  describeRoadLocation,
  pickRoadLocation,
  roadLocationAtNode,
} from '../src/integration/world-to-road-graph';
import type { Point, WorldData } from '../src/simulation/types';
import { World } from '../src/simulation/world';
import {
  auditLaneDiscipline,
  auditStraightJunctions,
  describeLaneAudit,
  dividerAllowanceMeters,
  laneCenterToleranceMeters,
  straightJunctionHeadingDegrees,
  straightJunctionRadiusMeters,
} from './lane-audit';
import type { IDrivenSample, IJunctionLeg, ILaneAudit, IStraightJunction } from './lane-audit';

interface ICheckRow {
  name: string;
  passed: boolean;
  details: string;
}

interface ILaneRide {
  label: string;
  audit: ILaneAudit;
  junctions: IStraightJunction[];
  crossTrackMeanMeters: number;
  crossTrackMaxMeters: number;
}

const realStepSeconds = 1 / 60;
const demoLandmarkStandoffMeters = 8;
const laneRideCrossTrackMeanLimitMeters = 0.05;
const straightJunctionMinSpeedShare = 0.8;
const straightJunctionMaxCurvature = 1 / 30;
const kinkedJunctionCurvatureSlack = 1.25;
const demoTimeScale = 20;
const maxSimulatedSeconds = 20 * 60;
const worldPath = new URL('../public/data/slc-world.json', import.meta.url);
const rows: ICheckRow[] = [];

function record(name: string, passed: boolean, details: string): void {
  rows.push({ name, passed, details });
}

function formatClock(secondsOfDay: number): string {
  const hours = Math.floor(secondsOfDay / 3600);
  const minutes = Math.floor((secondsOfDay % 3600) / 60);
  const seconds = Math.floor(secondsOfDay % 60);

  return `${hours}:${String(minutes).padStart(2, '0')}:${String(seconds).padStart(2, '0')}`;
}

function runUntil(simulation: RideSimulation, isDone: (snapshot: IRideSnapshot) => boolean, limitSeconds: number): boolean {
  const startedAt = simulation.getSnapshot().telemetry.simTimeSeconds;

  while (simulation.getSnapshot().telemetry.simTimeSeconds - startedAt < limitSeconds) {
    simulation.advance(realStepSeconds);

    if (isDone(simulation.getSnapshot())) {
      return true;
    }
  }

  return false;
}

function checkGraph(world: World): void {
  const graph = buildRoadGraph(world);
  const twinMismatches = world.data.edges.filter((edge) => {
    if (edge.oppositeEdgeId === undefined) {
      return false;
    }

    const twin = graph.edges.find((candidate) => candidate.id === String(edge.oppositeEdgeId));
    const self = graph.edges.find((candidate) => candidate.id === String(edge.id));

    return self?.isOneWay !== false || twin?.isOneWay !== false;
  });
  record(
    'Graph counts match the world',
    graph.nodes.length === world.data.nodes.length && graph.edges.length === world.data.edges.length,
    `${graph.nodes.length} nodes, ${graph.edges.length} edges`,
  );
  record('Two-way pairs are not one-way', twinMismatches.length === 0, `${twinMismatches.length} mismatching pairs`);
  record('Graph is cached per world', buildRoadGraph(world) === graph, 'same object on second call');
}

function checkPicking(world: World): void {
  const sampleEdges = world.data.edges.filter((edge) => edge.length > 60 && edge.oppositeEdgeId !== undefined).slice(0, 40);
  let snappedCount = 0;
  let describedCount = 0;
  const examples: string[] = [];

  for (const edge of sampleEdges) {
    const middle = edge.points[Math.floor(edge.points.length / 2)] ?? edge.points[0];

    if (!middle) {
      continue;
    }

    const next = edge.points[Math.floor(edge.points.length / 2) + 1] ?? edge.points[edge.points.length - 1] ?? middle;
    const directionX = next[0] - middle[0];
    const directionY = next[1] - middle[1];
    const directionLength = Math.hypot(directionX, directionY) || 1;
    const offPoint: Point = [middle[0] - (directionY / directionLength) * 30, middle[1] + (directionX / directionLength) * 30];
    const picked = pickRoadLocation(world, offPoint);
    const snapDistance = Math.hypot(picked.snappedPoint[0] - offPoint[0], picked.snappedPoint[1] - offPoint[1]);

    if (snapDistance <= 30.5 && picked.edge.name !== '') {
      snappedCount += 1;
    }

    if (/^.+ near .+$/.test(picked.description)) {
      describedCount += 1;
    }

    if (examples.length < 5) {
      examples.push(`  (${offPoint[0].toFixed(0)}, ${offPoint[1].toFixed(0)}) -> ${picked.description}, snapped ${snapDistance.toFixed(1)} m`);
    }
  }

  console.log('Pick examples (30 m off a road):');
  console.log(examples.join('\n'));

  for (const kind of ['home', 'airport', 'venue'] as const) {
    const landmark = world.landmark(kind);
    console.log(`  ${kind}: ${describeRoadLocation(world, roadLocationAtNode(world, landmark.nodeId))}`);
  }

  record('Off-road taps snap within 30 m', snappedCount === sampleEdges.length, `${snappedCount}/${sampleEdges.length} snapped`);
  record('Locations describe as "<street> near <street>"', describedCount >= sampleEdges.length * 0.9, `${describedCount}/${sampleEdges.length} described`);
}

function checkPlainRide(world: World): void {
  const simulation = new RideSimulation(world, { timeScale: 20 });
  const homeLocation = simulation.getSnapshot().home;
  const venueLocation = roadLocationAtNode(world, world.landmark('venue').nodeId);
  const decision = simulation.requestRide(homeLocation, venueLocation);
  record('Plain ride accepted', decision.accepted, decision.reason);

  const parked = runUntil(simulation, (snapshot) => snapshot.state === 'PARKED_AT_OWNER', maxSimulatedSeconds);
  const snapshot = simulation.getSnapshot();
  const predicted = snapshot.window.predictedReturnAtSeconds;
  const actual = snapshot.window.actualReturnAtSeconds;
  const states = snapshot.timeline.map((entry) => entry.state);
  const telemetry = snapshot.telemetry;
  console.log('\nPlain ride home -> venue -> home:');
  console.log(`  route length        ${telemetry.routeLengthMeters.toFixed(0)} m`);
  console.log(`  trip time           ${actual === null ? 'n/a' : (actual - decision.decidedAtSeconds).toFixed(1)} s`);
  console.log(`  cross-track mean    ${telemetry.crossTrackMeanMeters.toFixed(3)} m`);
  console.log(`  cross-track max     ${telemetry.crossTrackMaxMeters.toFixed(3)} m`);
  console.log(`  predicted return    ${predicted === null ? 'n/a' : formatClock(predicted)}`);
  console.log(`  actual return       ${actual === null ? 'n/a' : formatClock(actual)}`);
  console.log(`  trail points        ${snapshot.trail.length}`);
  console.log(`  timeline            ${states.join(' > ')}`);

  record('Plain ride returns to PARKED_AT_OWNER', parked, `state ${snapshot.state}`);
  record(
    'Plain ride returns on time',
    predicted !== null && actual !== null && actual <= snapshot.window.latestSafeReturnAtSeconds && Math.abs(actual - predicted) < 30,
    `predicted ${predicted?.toFixed(1)} s, actual ${actual?.toFixed(1)} s`,
  );
  record(
    'Plain ride tracks the path',
    telemetry.crossTrackMeanMeters < 1 && telemetry.crossTrackMaxMeters < 4,
    `mean ${telemetry.crossTrackMeanMeters.toFixed(3)} m, max ${telemetry.crossTrackMaxMeters.toFixed(3)} m`,
  );
  record('Trail recorded', snapshot.trail.length > 100, `${snapshot.trail.length} points`);
}

function planLegLanes(world: World, legs: [IRoadLocation, IRoadLocation][]): IJunctionLeg[] {
  const graph = buildRoadGraph(world);

  const planned: IJunctionLeg[] = [];
  let stoppedAt: IRoadLocation | null = null;

  for (const [from, to] of legs) {
    const trip = planTrip(graph, stoppedAt ?? from, to);

    if (trip.kind !== 'found') {
      continue;
    }

    const lanePath = buildTripLanePath(graph, trip);
    const lastPlan = lanePath.lanePlans[lanePath.lanePlans.length - 1];
    stoppedAt = lastPlan ? { edgeId: lastPlan.edgeId, distanceAlongEdgeMeters: lastPlan.toDistanceMeters } : to;
    planned.push({ lanePath, referencePath: buildTripLanePath(graph, trip, {}, 'legacy').path });
  }

  return planned;
}

function isCleanOnReference(junction: IStraightJunction): boolean {
  return junction.referenceSpeedShare >= straightJunctionMinSpeedShare && junction.referenceCurvature < straightJunctionMaxCurvature;
}

function describeJunction(junction: IStraightJunction): string {
  return (
    `edge ${junction.edgeId} -> ${junction.nextEdgeId} at (${junction.node.x.toFixed(0)}, ${junction.node.y.toFixed(0)}), ` +
    `${junction.headingChangeDegrees.toFixed(1)} deg bend, min speed ${(junction.minSpeedShare * 100).toFixed(0)}% of limit, ` +
    `path radius ${junction.maxCurvature > 1e-9 ? (1 / junction.maxCurvature).toFixed(0) : 'inf'} m`
  );
}

function driveLaneRide(world: World, label: string, pickup: IRoadLocation | null, destination: IRoadLocation): ILaneRide {
  const simulation = new RideSimulation(world, { timeScale: demoTimeScale });
  const home = simulation.getSnapshot().home;
  const pickupLocation = pickup ?? home;
  simulation.requestRide(pickupLocation, destination);
  const samples: IDrivenSample[] = [];
  runUntil(
    simulation,
    (snapshot) => {
      samples.push({ x: snapshot.car.x, y: snapshot.car.y, heading: snapshot.car.heading, speedMps: snapshot.car.speed });

      return snapshot.state === 'PARKED_AT_OWNER';
    },
    maxSimulatedSeconds,
  );
  const snapshot = simulation.getSnapshot();
  const legs = planLegLanes(world, [
    [home, pickupLocation],
    [pickupLocation, destination],
    [destination, home],
  ]);
  const plans = legs.flatMap((leg) => leg.lanePath.lanePlans);
  const positions = snapshot.trail.map(([x, y]) => ({ x, y }));
  const graph = buildRoadGraph(world);
  const audit = auditLaneDiscipline(graph, plans, positions);
  const junctions = auditStraightJunctions(graph, legs, samples);
  console.log(`  ${label}: ${describeLaneAudit(audit)}`);
  junctions
    .filter((junction) => junction.minSpeedShare < straightJunctionMinSpeedShare || junction.maxCurvature >= straightJunctionMaxCurvature)
    .filter(isCleanOnReference)
    .forEach((junction) => console.log(`    jog: ${describeJunction(junction)}`));
  [...audit.rightTurns.misses, ...audit.leftTurns.misses].forEach((miss) => console.log(`    miss: ${miss}`));
  audit.unsampledTurns.forEach((turn) => console.log(`    unsampled turn: ${turn}`));
  audit.clearanceViolations.forEach((violation) => console.log(`    lane change near a junction: ${violation}`));

  return {
    label,
    audit,
    junctions,
    crossTrackMeanMeters: snapshot.telemetry.crossTrackMeanMeters,
    crossTrackMaxMeters: snapshot.telemetry.crossTrackMaxMeters,
  };
}

function checkLaneDiscipline(world: World): void {
  console.log('\nLane discipline (car trail vs. rendered lanes):');
  const venue = roadLocationAtNode(world, world.landmark('venue').nodeId);
  const demoVenue = roadLocationAtNode(world, world.landmark('venue').nodeId, demoLandmarkStandoffMeters);
  const demoAirport = roadLocationAtNode(world, world.landmark('airport').nodeId, demoLandmarkStandoffMeters);
  const rides = [
    driveLaneRide(world, 'plain ride home -> venue -> home', null, venue),
    driveLaneRide(world, 'demo ride airport -> venue -> home', demoAirport, demoVenue),
  ];
  const evaluatedMeters = rides.reduce((sum, ride) => sum + ride.audit.evaluatedMeters, 0);
  const worstCenter = Math.max(...rides.map((ride) => ride.audit.maxCenterDeviationMeters));
  const offCenterMeters = rides.reduce((sum, ride) => sum + ride.audit.offCenterMeters, 0);
  const worstDivider = Math.max(...rides.map((ride) => ride.audit.worstDividerMetersOnEdge));
  const dividerTotal = rides.reduce((sum, ride) => sum + ride.audit.dividerMetersTotal, 0);
  const rightCorrect = rides.reduce((sum, ride) => sum + ride.audit.rightTurns.correct, 0);
  const rightTotal = rides.reduce((sum, ride) => sum + ride.audit.rightTurns.total, 0);
  const leftCorrect = rides.reduce((sum, ride) => sum + ride.audit.leftTurns.correct, 0);
  const leftTotal = rides.reduce((sum, ride) => sum + ride.audit.leftTurns.total, 0);
  const crossTrackDetails = rides
    .map((ride) => `${ride.label.split(' ')[0]} mean ${ride.crossTrackMeanMeters.toFixed(3)} m max ${ride.crossTrackMaxMeters.toFixed(3)} m`)
    .join(', ');

  record(
    'Car stays on lane centers',
    evaluatedMeters > 1000 && offCenterMeters === 0,
    `${evaluatedMeters.toFixed(0)} m checked, worst ${worstCenter.toFixed(2)} m from a lane center (limit ${laneCenterToleranceMeters} m), ${offCenterMeters.toFixed(1)} m off`,
  );
  record(
    'Car stays off lane dividers',
    worstDivider <= dividerAllowanceMeters,
    `${dividerTotal.toFixed(1)} m within 0.3 m of a divider in total, worst edge ${worstDivider.toFixed(1)} m (limit ${dividerAllowanceMeters} m)`,
  );
  const clearanceViolations = rides.flatMap((ride) => ride.audit.clearanceViolations);
  const shortEdgeTurns = rides.reduce((sum, ride) => sum + ride.audit.unsampledTurns.length, 0);
  record(
    'Lane changes stay out of junctions',
    clearanceViolations.length === 0,
    `${clearanceViolations.length} turn-lane changes within 7 m of a turning junction${clearanceViolations[0] ? ` (first: ${clearanceViolations[0]})` : ''} | ` +
      `${rides.reduce((sum, ride) => sum + ride.audit.blendsInJunctions.length, 0)} straight-junction blends with no room outside a turn zone`,
  );
  record('Right turns start from the rightmost lane', rightTotal > 0 && rightCorrect === rightTotal, `${rightCorrect}/${rightTotal} turns`);
  record(
    'Left turns start from the leftmost lane',
    leftTotal > 0 && leftCorrect === leftTotal,
    `${leftCorrect}/${leftTotal} turns (${shortEdgeTurns} turns across both rows judged from a whole short edge)`,
  );
  const junctions = rides.flatMap((ride) => ride.junctions);
  const cleanJunctions = junctions.filter(isCleanOnReference);
  const kinkedJunctions = junctions.filter((junction) => !isCleanOnReference(junction));
  const slowest = cleanJunctions.reduce<IStraightJunction | null>(
    (worst, junction) => (!worst || junction.minSpeedShare < worst.minSpeedShare ? junction : worst),
    null,
  );
  const tightest = cleanJunctions.reduce<IStraightJunction | null>(
    (worst, junction) => (!worst || junction.maxCurvature > worst.maxCurvature ? junction : worst),
    null,
  );
  const sharperThanBefore = kinkedJunctions.filter(
    (junction) => junction.maxCurvature > Math.max(straightJunctionMaxCurvature, junction.referenceCurvature * kinkedJunctionCurvatureSlack),
  );
  sharperThanBefore.forEach((junction) => console.log(`    sharper than the centerline path: ${describeJunction(junction)}`));
  record(
    'Straight junctions keep speed and stay smooth',
    cleanJunctions.length > 0 &&
      cleanJunctions.every(
        (junction) =>
          junction.minSpeedShare >= straightJunctionMinSpeedShare && junction.maxCurvature < straightJunctionMaxCurvature,
      ) &&
      sharperThanBefore.length === 0,
    `${cleanJunctions.length} straight junctions (< ${straightJunctionHeadingDegrees} deg, within ${straightJunctionRadiusMeters} m) | ` +
      `slowest: ${slowest ? describeJunction(slowest) : 'none'} | tightest: ${tightest ? describeJunction(tightest) : 'none'} | ` +
      `${kinkedJunctions.length} more sit on map centerline kinks (already slow on the centerline-offset path), ${sharperThanBefore.length} made sharper`,
  );
  record(
    'Lane-aware rides track the path',
    rides.every((ride) => ride.crossTrackMeanMeters <= laneRideCrossTrackMeanLimitMeters && ride.crossTrackMaxMeters < 4),
    crossTrackDetails,
  );
}

function checkClockJump(world: World): void {
  const simulation = new RideSimulation(world);
  const before = simulation.getSnapshot().window.nowSeconds;
  simulation.advanceClock(3600);
  const after = simulation.getSnapshot().window.nowSeconds;
  const venueLocation = roadLocationAtNode(world, world.landmark('venue').nodeId);
  simulation.requestRide(simulation.getSnapshot().home, venueLocation);
  const refusedBefore = simulation.getSnapshot().window.nowSeconds;
  simulation.advanceClock(600);
  const refusedAfter = simulation.getSnapshot().window.nowSeconds;
  record('Clock jump moves the clock', Math.abs(after - before - 3600) < 1e-6, `${formatClock(before)} -> ${formatClock(after)}`);
  record('Clock jump refused while driving', refusedBefore === refusedAfter, `${refusedBefore} vs ${refusedAfter}`);
}

function checkDemo(world: World): void {
  const simulation = new RideSimulation(world, { timeScale: demoTimeScale });
  const scenario = new DemoScenario(simulation);
  scenario.start();
  const stepsSeen: string[] = [scenario.getStep()];
  const narrations: string[] = [scenario.getNarration()];
  let firstRideParked = false;
  let simulatedSeconds = 0;

  while (scenario.isRunning() && simulatedSeconds < maxSimulatedSeconds) {
    simulation.advance(realStepSeconds);
    simulatedSeconds += realStepSeconds * demoTimeScale;
    scenario.update();

    if (scenario.getStep() !== stepsSeen[stepsSeen.length - 1]) {
      stepsSeen.push(scenario.getStep());
      narrations.push(scenario.getNarration());
    }

    if (scenario.getStep() === 'advancing-clock') {
      firstRideParked = true;
    }
  }

  const summary = scenario.getSummary();
  console.log('\nDemo story:');
  narrations.forEach((narration, index) => console.log(`  [${stepsSeen[index]}] ${narration}`));

  if (summary) {
    const first = summary.firstRide;
    console.log(`  ride 1: ${first.pickup} -> ${first.destination}`);
    console.log(
      `    ${first.routeLengthMeters.toFixed(0)} m, ${first.tripSeconds.toFixed(0)} s, predicted ${formatClock(first.predictedReturnAtSeconds)}, ` +
        `actual ${formatClock(first.actualReturnAtSeconds)}, cross-track mean ${first.crossTrackMeanMeters.toFixed(3)} m max ${first.crossTrackMaxMeters.toFixed(3)} m`,
    );
    console.log(`  ride 2: ${summary.secondRide.destination}: ${summary.secondRide.decision.reason}`);
    console.log(`  parked with ${(summary.parkedWithSpareSeconds / 60).toFixed(1)} min spare`);
  }

  record('Demo reaches done', scenario.getStep() === 'done', `steps: ${stepsSeen.join(' > ')}`);
  record('Demo request 1 accepted', summary?.firstRide.decision.accepted === true, summary?.firstRide.decision.reason ?? 'no summary');
  record('Demo car parks after ride 1', firstRideParked, firstRideParked ? 'PARKED_AT_OWNER before clock jump' : 'never parked');
  record(
    'Demo request 2 declined as late',
    summary?.secondRide.decision.accepted === false && summary.secondRide.decision.reason.includes('late'),
    summary?.secondRide.decision.reason ?? 'no summary',
  );
  record('Demo summary present', summary !== null, summary ? 'filled' : 'null');
  record(
    'Demo ends parked with time to spare',
    summary !== null && summary.parkedWithSpareSeconds > 0 && simulation.getSnapshot().state === 'PARKED_AT_OWNER',
    summary ? `${(summary.parkedWithSpareSeconds / 60).toFixed(1)} min` : 'no summary',
  );
}

function main(): void {
  const data = JSON.parse(readFileSync(worldPath, 'utf8')) as WorldData;
  const world = new World(data);
  checkGraph(world);
  checkPicking(world);
  checkPlainRide(world);
  checkLaneDiscipline(world);
  checkClockJump(world);
  checkDemo(world);

  const nameWidth = Math.max(...rows.map((row) => row.name.length), 5);
  console.log(`\n${'Check'.padEnd(nameWidth)}  Result  Details`);
  console.log(`${'-'.repeat(nameWidth)}  ------  ${'-'.repeat(60)}`);

  for (const row of rows) {
    console.log(`${row.name.padEnd(nameWidth)}  ${row.passed ? 'PASS  ' : 'FAIL  '}  ${row.details}`);
  }

  const failedCount = rows.filter((row) => !row.passed).length;
  console.log(`\n${rows.length - failedCount}/${rows.length} checks passed`);
  process.exitCode = failedCount > 0 ? 1 : 0;
}

main();
