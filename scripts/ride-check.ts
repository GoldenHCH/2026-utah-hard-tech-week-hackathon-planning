import { readFileSync } from 'node:fs';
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

interface ICheckRow {
  name: string;
  passed: boolean;
  details: string;
}

const realStepSeconds = 1 / 60;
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
