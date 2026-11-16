import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname } from 'node:path';
import { performance } from 'node:perf_hooks';
import { classicalPolicyDescriptor, createNeuralPolicy, validateDrivingPolicyModel } from '../src/autonomy/learned/policy';
import { createSafeguardedPolicy } from '../src/autonomy/learned/safety';
import type { IControlPolicyDescriptor, IDrivingPolicyModel, ISafeguardedPolicy } from '../src/autonomy/learned/types';
import { buildTripLanePath } from '../src/autonomy/path';
import { planTrip } from '../src/autonomy/planner';
import { defaultVehicleParameters } from '../src/autonomy/types';
import type { IRoadLocation } from '../src/autonomy/types';
import { RideSimulation } from '../src/integration/ride-simulation';
import { describeRoadLocation, roadLocationAtNode } from '../src/integration/world-to-road-graph';
import { laneCenterToleranceMeters } from './lane-audit';
import type { ILaneAudit } from './lane-audit';
import { buildDemoRide, loadSlcMap, planRideLegs, streetNameLocator } from './lib/driving-routes';
import type { IDrivingRoute, ISlcMap } from './lib/driving-routes';
import { auditRideLanes, driveRide, tickSeconds, windowClosesAtSeconds, windowOpensAtSeconds } from './lib/ride-run';
import type { IDrivenRide } from './lib/ride-run';

interface ICliOptions {
  modelPath: string;
  outPath: string;
}

interface IRideSpec {
  name: string;
  pickup: IRoadLocation;
  destination: IRoadLocation;
  pickupLabel: string;
  destinationLabel: string;
}

interface IDriverResult {
  driverLabel: string;
  ride: IDrivenRide;
  audit: ILaneAudit;
}

interface IRideResult {
  route: IDrivingRoute;
  lengthMeters: number;
  tripLengthMeters: number;
  planningMilliseconds: number;
  streets: string;
  routeLabel: string;
  turns: string;
  oneWayShare: number;
  drivers: IDriverResult[];
}

interface ILateResult {
  route: IDrivingRoute;
  requestClockSeconds: number;
  reason: string;
  accepted: boolean;
  marginMinutes: number;
}

const planningRepeats = 20;
const lateRequestClockSeconds = 16 * 3600 + 50 * 60;
const rideSpecs: IRideSpec[] = [
  {
    name: 'cross-grid',
    pickup: { edgeId: '408', distanceAlongEdgeMeters: 66 },
    destination: { edgeId: '62', distanceAlongEdgeMeters: 86 },
    pickupLabel: 'State Street near South Temple',
    destinationLabel: '300 South near Butterworth Court',
  },
  {
    name: 'short',
    pickup: { edgeId: '695', distanceAlongEdgeMeters: 40 },
    destination: { edgeId: '984', distanceAlongEdgeMeters: 27 },
    pickupLabel: '300 South near Denver Street',
    destinationLabel: '200 South near 400 East',
  },
  {
    name: 'one-way',
    pickup: { edgeId: '1115', distanceAlongEdgeMeters: 24 },
    destination: { edgeId: '1563', distanceAlongEdgeMeters: 111 },
    pickupLabel: 'State Street near North Temple',
    destinationLabel: 'South Temple near 300 West',
  },
  {
    name: 'multi-lane turns',
    pickup: { edgeId: '778', distanceAlongEdgeMeters: 47 },
    destination: { edgeId: '851', distanceAlongEdgeMeters: 12 },
    pickupLabel: '300 South near Main Street',
    destinationLabel: '500 South near Main Street',
  },
];

function parseOptions(argv: string[]): ICliOptions {
  const options: ICliOptions = { modelPath: 'public/models/driving-policy.json', outPath: 'docs/results.md' };

  for (let index = 0; index < argv.length; index++) {
    const value = argv[index + 1] ?? '';

    if (argv[index] === '--model') {
      options.modelPath = value;
      index++;
    } else if (argv[index] === '--out') {
      options.outPath = value;
      index++;
    }
  }

  return options;
}

function loadModel(modelPath: string): IDrivingPolicyModel {
  if (!existsSync(modelPath)) {
    throw new Error(`No driving policy model at ${modelPath}`);
  }

  return validateDrivingPolicyModel(JSON.parse(readFileSync(modelPath, 'utf8')));
}

function buildRoutes(map: ISlcMap): IDrivingRoute[] {
  const demo = buildDemoRide(map.world);
  const home = demo.home;
  const routes = rideSpecs.map((spec): IDrivingRoute => {
    const pickupLabel = describeRoadLocation(map.world, spec.pickup);
    const destinationLabel = describeRoadLocation(map.world, spec.destination);

    if (pickupLabel !== spec.pickupLabel || destinationLabel !== spec.destinationLabel) {
      throw new Error(`Ride ${spec.name} moved: ${pickupLabel} -> ${destinationLabel}`);
    }

    return {
      name: spec.name,
      home,
      pickup: spec.pickup,
      destination: spec.destination,
      description: `${pickupLabel} -> ${destinationLabel}`,
      totalLengthMeters: 0,
    };
  });

  return [{ ...demo, description: demo.description.replace(/^demo: /, '') }, ...routes];
}

function measurePlanningMilliseconds(map: ISlcMap, route: IDrivingRoute): number {
  const stops = [route.home, route.pickup, route.destination, route.home];
  const samples: number[] = [];

  for (let repeat = 0; repeat < planningRepeats + 1; repeat++) {
    const startedAt = performance.now();

    for (let stopIndex = 0; stopIndex < stops.length - 1; stopIndex++) {
      const from = stops[stopIndex];
      const to = stops[stopIndex + 1];

      if (from && to) {
        planTrip(map.graph, from, to);
      }
    }

    samples.push(performance.now() - startedAt);
  }

  const measured = samples.slice(1).sort((first, second) => first - second);

  const upperMiddle = Math.floor(measured.length / 2);

  return ((measured[upperMiddle - 1] ?? 0) + (measured[upperMiddle] ?? 0)) / 2;
}

function describePassengerLeg(map: ISlcMap, route: IDrivingRoute): Pick<IRideResult, 'streets' | 'turns' | 'oneWayShare'> {
  const trip = planTrip(map.graph, route.pickup, route.destination);
  const plans = trip.kind === 'found' ? buildTripLanePath(map.graph, trip).lanePlans : [];
  const edgesById = new Map(map.graph.edges.map((edge) => [edge.id, edge]));
  const streets: string[] = [];
  let oneWayMeters = 0;
  let totalMeters = 0;
  let leftTurns = 0;
  let rightTurns = 0;

  for (const plan of plans) {
    const edge = edgesById.get(plan.edgeId);
    const lengthMeters = plan.toDistanceMeters - plan.fromDistanceMeters;
    totalMeters += lengthMeters;
    oneWayMeters += edge?.isOneWay ? lengthMeters : 0;
    leftTurns += plan.turn === 'left' ? 1 : 0;
    rightTurns += plan.turn === 'right' ? 1 : 0;

    if (edge && edge.name !== '' && streets[streets.length - 1] !== edge.name) {
      streets.push(edge.name);
    }
  }

  return { streets: streets.join(' > '), turns: `${leftTurns} left, ${rightTurns} right`, oneWayShare: totalMeters > 0 ? oneWayMeters / totalMeters : 0 };
}

function runBothDrivers(
  map: ISlcMap,
  route: IDrivingRoute,
  neural: IControlPolicyDescriptor,
  createSafeguard: () => ISafeguardedPolicy,
): IDriverResult[] {
  const runs: [IControlPolicyDescriptor, ISafeguardedPolicy | null][] = [
    [neural, createSafeguard()],
    [classicalPolicyDescriptor, null],
  ];

  return runs.map(([descriptor, safeguard]) => {
    const ride = driveRide(map, route, descriptor, safeguard);

    return {
      driverLabel: ride.metrics.driverLabel,
      ride,
      audit: auditRideLanes(map.graph, route, ride.positions),
    };
  });
}

function runLateRequest(map: ISlcMap): ILateResult {
  const route = buildDemoRide(map.world);
  const ride = driveRide(map, route, classicalPolicyDescriptor, null, lateRequestClockSeconds);
  const predictedReturn = ride.decision.predictedReturnAtSeconds ?? 0;

  return {
    route: { ...route, description: route.description.replace(/^demo: /, '') },
    requestClockSeconds: lateRequestClockSeconds,
    reason: ride.decision.reason,
    accepted: ride.decision.accepted,
    marginMinutes: (ride.decision.latestSafeReturnAtSeconds - predictedReturn) / 60,
  };
}

function formatClock(secondsOfDay: number): string {
  const hours = Math.floor(secondsOfDay / 3600);
  const minutes = Math.floor((secondsOfDay % 3600) / 60);

  return `${hours}:${String(minutes).padStart(2, '0')}`;
}

function laneCenterShare(audit: ILaneAudit): number {
  return audit.evaluatedMeters > 0 ? (100 * (audit.evaluatedMeters - audit.offCenterMeters)) / audit.evaluatedMeters : 0;
}

const plannedOnlyMissPattern = /planned at/;

function allTurnMisses(audit: ILaneAudit): string[] {
  return [...audit.rightTurns.misses, ...audit.leftTurns.misses];
}

function formatLaneCell(audit: ILaneAudit): string {
  const total = audit.rightTurns.total + audit.leftTurns.total;
  const correct = audit.rightTurns.correct + audit.leftTurns.correct;
  const unsampled = audit.unsampledTurns.length;
  const unsampledMisses = allTurnMisses(audit).filter((miss) => plannedOnlyMissPattern.test(miss)).length;
  const observedTotal = total - unsampled;
  const observedCorrect = correct - (unsampled - unsampledMisses);
  const unsampledNote = unsampled > 0 ? `, +${unsampled} unsampled` : '';

  return `${laneCenterShare(audit).toFixed(1)} (turn lanes ${observedCorrect}/${observedTotal} driven${unsampledNote})`;
}

function formatRow(result: IRideResult, driver: IDriverResult): string {
  const { metrics, decision, actualReturnAtSeconds } = driver.ride;
  const isNeural = driver.driverLabel.startsWith('Neural');
  const arrival =
    metrics.predictedSeconds === null || metrics.actualSeconds === null
      ? 'n/a'
      : `${metrics.predictedSeconds.toFixed(1)} / ${metrics.actualSeconds.toFixed(1)}`;
  const marginMinutes = actualReturnAtSeconds === null ? 'n/a' : ((decision.latestSafeReturnAtSeconds - actualReturnAtSeconds) / 60).toFixed(1);
  const verdict = decision.accepted ? `accepted (${decision.reason})` : `declined (${decision.reason})`;

  return [
    '',
    result.route.name,
    result.routeLabel,
    driver.driverLabel,
    `${result.lengthMeters.toFixed(0)} / ${result.tripLengthMeters.toFixed(0)}`,
    result.planningMilliseconds.toFixed(2),
    metrics.completed ? 'yes' : `**no** (${metrics.outcome})`,
    metrics.meanCrossTrackMeters.toFixed(3),
    metrics.maxCrossTrackMeters.toFixed(2),
    formatLaneCell(driver.audit),
    arrival,
    marginMinutes,
    isNeural ? String(metrics.fallbackCount) : 'n/a',
    verdict,
    '',
  ]
    .join(' | ')
    .trim();
}

function formatLateRow(late: ILateResult): string {
  return [
    '',
    'late request',
    `demo ride (${late.route.description}) requested at ${formatClock(late.requestClockSeconds)}`,
    'declined, not driven',
    'n/a',
    'n/a',
    'n/a',
    'n/a',
    'n/a',
    'n/a',
    'n/a',
    late.marginMinutes.toFixed(1),
    'n/a',
    late.accepted ? `**accepted** (${late.reason})` : `declined (${late.reason})`,
    '',
  ]
    .join(' | ')
    .trim();
}

function buildSummary(results: IRideResult[], late: ILateResult): string {
  const neuralRuns = results.map((result) => result.drivers[0]);
  const classicalRuns = results.map((result) => result.drivers[1]);
  const completedClean = neuralRuns.filter((driver) => driver?.ride.metrics.completed && driver.ride.metrics.fallbackCount === 0).length;
  const classicalCompleted = classicalRuns.filter((driver) => driver?.ride.metrics.completed).length;
  const lateVerdict = !late.accepted && /would return \d+ min late/.test(late.reason) ? 'late request correctly declined' : 'late request NOT declined as expected';

  return `${completedClean} of ${results.length} rides completed by the neural driver with 0 fallbacks (classical: ${classicalCompleted} of ${results.length}); ${lateVerdict} (${late.reason}).`;
}

function buildFailures(results: IRideResult[]): string[] {
  const failures: string[] = [];

  for (const result of results) {
    const missLists = result.drivers.map((driver) => allTurnMisses(driver.audit));

    result.drivers.forEach((driver, driverIndex) => {
      const { metrics } = driver.ride;

      if (!metrics.completed) {
        failures.push(`- ${result.route.name}, ${driver.driverLabel}: did not finish (${metrics.outcome}).`);
      }

      if (metrics.fallbackCount > 0) {
        failures.push(`- ${result.route.name}, ${driver.driverLabel}: ${metrics.fallbackCount} safety fallback(s), first on ${metrics.firstFallback}; the classical controller finished that leg.`);
      }

      for (const miss of missLists[driverIndex] ?? []) {
        const isShared = missLists.every((misses) => misses.includes(miss));
        const basis = plannedOnlyMissPattern.test(miss) ? 'judged from the plan, not driven' : 'driven';
        failures.push(`- ${result.route.name}, ${driver.driverLabel}: turn not from the expected lane (${miss}; ${basis}${isShared ? '; same for both drivers' : ''}).`);
      }
    });
  }

  return failures.length > 0 ? failures : ['- None in this run: every ride finished, no safety fallback fired, every turn started from the expected lane.'];
}

function main(): void {
  const options = parseOptions(process.argv.slice(2));
  const map = loadSlcMap();
  const model = loadModel(options.modelPath);
  const neural = createNeuralPolicy(model);
  const locateStreetName = streetNameLocator(map);
  const routes = buildRoutes(map);
  const results: IRideResult[] = [];

  for (const route of routes) {
    const legs = planRideLegs(map.graph, route, defaultVehicleParameters);
    const lengthMeters = (legs ?? []).reduce((sum, leg) => sum + leg.path.totalLengthMeters, 0);
    const tripLengthMeters = legs?.[1]?.path.totalLengthMeters ?? 0;
    const createSafeguard = (): ISafeguardedPolicy =>
      createSafeguardedPolicy(neural.policy, classicalPolicyDescriptor.policy, { locateStreetName });
    console.log(`Driving ${route.name}`);
    const passengerLeg = describePassengerLeg(map, route);
    const routeLabel =
      route.name === 'demo'
        ? `airport -> Olympic venue (${route.description})`
        : `${route.description} via ${passengerLeg.streets}`;
    results.push({
      route,
      routeLabel,
      lengthMeters,
      tripLengthMeters,
      planningMilliseconds: measurePlanningMilliseconds(map, route),
      ...passengerLeg,
      drivers: runBothDrivers(map, route, neural, createSafeguard),
    });
  }

  const late = runLateRequest(map);
  const header =
    '| Ride | Route (pickup -> drop-off) | Driver | Length total / passenger leg (m) | A* (ms) | Completed | Mean xte (m) | Max xte (m) | Lane-center (%) | Arrival predicted / actual (s) | Return margin (min) | Fallbacks | Decision |';
  const divider = '|---|---|---|---|---|---|---|---|---|---|---|---|---|';
  const rows = results.flatMap((result) => result.drivers.map((driver) => formatRow(result, driver)));
  const lines = [
    '# Veylo ride results',
    '',
    buildSummary(results, late),
    '',
    `- Date: ${new Date().toISOString().slice(0, 10)}`,
    `- Model: \`${options.modelPath}\`, ${neural.parameterCount} parameters, trained ${model.trainedAt} on ${model.trainingSampleCount} samples. Rerun: \`npm run results\`.`,
    `- Setup: real downtown Salt Lake City graph, full rides home -> pickup -> drop-off -> home through \`RideDriver\`, owner window ${formatClock(windowOpensAtSeconds)}-${formatClock(windowClosesAtSeconds)}, ride requested at 13:30, ${tickSeconds} s ticks, 20 min limit. The neural driver runs behind the safety monitor (fallback to the classical controller).`,
    '- Length: planned driving distance of all three legs (home -> pickup -> drop-off -> home) / of the passenger leg alone. A* (ms): `planTrip` for the three legs, median of 20 runs on this machine.',
    '- Mean / max xte: absolute cross-track error to the planned lane path, sampled every tick while driving.',
    `- Lane-center: share of in-lane distance within ${laneCenterToleranceMeters} m of a rendered lane center (\`auditLaneDiscipline\`; junctions and lane changes excluded); turn lanes: right turns started from the rightmost lane, left turns from the leftmost, counted only where the car was sampled in the approach ("driven"); turns with no driven samples are judged from the planned lane keyframes and shown as "+K unsampled", not counted in N/M.`,
    '- Return margin: minutes between actual arrival home and the latest safe return (window close minus a 5 min buffer, 16:55). Negative on the declined row: predicted, since the car never leaves.',
    '- Only the demo ride is known to be in the training data; the other rides were not excluded from it (held-out rides: `docs/ai-driver-results.md`).',
    '',
    header,
    divider,
    ...rows,
    formatLateRow(late),
    '',
    'Passenger legs:',
    '',
    ...results.map((result) => `- ${result.route.name}: ${result.turns}, ${(result.oneWayShare * 100).toFixed(0)}% one-way`),
    '',
    'Failures:',
    '',
    ...buildFailures(results),
    '',
    ...buildTrafficSection(map, neural),
  ];
  const document = lines.join('\n');
  mkdirSync(dirname(options.outPath), { recursive: true });
  writeFileSync(options.outPath, document);
  console.log(document);
}

interface ITrafficRide {
  name: string;
  driverLabel: string;
  completed: boolean;
  predictedSeconds: number | null;
  actualSeconds: number | null;
  redStops: number;
  leadStops: number;
  yieldStops: number;
  fallbacks: string[];
}

const trafficSeed = 7;
const trafficVehicleCount = 80;
const trafficTimeScale = 20;
const trafficRideLimitSeconds = 45 * 60;

function runTrafficRide(
  map: ISlcMap,
  name: string,
  pickup: IRoadLocation,
  destination: IRoadLocation,
  neural: IControlPolicyDescriptor | null,
): ITrafficRide {
  const simulation = new RideSimulation(map.world, { timeScale: trafficTimeScale, traffic: { seed: trafficSeed, vehicleCount: trafficVehicleCount } });

  if (neural) {
    simulation.setNeuralDescriptor(neural);
  }

  const decision = simulation.requestRide(pickup, destination);
  const stops = { red: 0, lead: 0, yield: 0 };
  let previousCause: string | null = null;
  let steps = 0;

  while (decision.accepted && simulation.getSnapshot().state !== 'PARKED_AT_OWNER' && steps * tickSeconds < trafficRideLimitSeconds) {
    simulation.advance(tickSeconds / trafficTimeScale);
    steps += 1;
    const snapshot = simulation.getSnapshot();
    const governor = simulation.getGovernorState();
    const cause = governor?.holding && snapshot.car.speed < 0.1 && snapshot.isDriving ? governor.cause : null;

    if (cause !== previousCause && (cause === 'red' || cause === 'lead' || cause === 'yield')) {
      stops[cause] += 1;
    }

    previousCause = cause;
  }

  const snapshot = simulation.getSnapshot();
  const actual = snapshot.window.actualReturnAtSeconds;
  const predicted = decision.predictedReturnAtSeconds;
  const events = simulation.getDriverStatus();

  return {
    name,
    driverLabel: snapshot.driver.label,
    completed: snapshot.state === 'PARKED_AT_OWNER' && actual !== null,
    predictedSeconds: predicted === null ? null : predicted - decision.decidedAtSeconds,
    actualSeconds: actual === null ? null : actual - decision.decidedAtSeconds,
    redStops: stops.red,
    leadStops: stops.lead,
    yieldStops: stops.yield,
    fallbacks: events.lastFallback ? [`${events.fallbackCount} (last: ${events.lastFallback.reason} on ${events.lastFallback.streetName})`] : [],
  };
}

function buildTrafficSection(map: ISlcMap, neural: IControlPolicyDescriptor): string[] {
  const world = map.world;
  const home = roadLocationAtNode(world, world.landmark('home').nodeId, 8);
  const airport = roadLocationAtNode(world, world.landmark('airport').nodeId, 8);
  const venue = roadLocationAtNode(world, world.landmark('venue').nodeId, 8);
  const rides: ITrafficRide[] = [];

  for (const descriptor of [neural, null]) {
    console.log(`Driving with traffic: ${descriptor ? 'neural' : 'classical'}`);
    rides.push(runTrafficRide(map, 'demo: airport -> Olympic venue', airport, venue, descriptor));
    rides.push(runTrafficRide(map, 'plain: home -> Olympic venue', home, venue, descriptor));
  }

  const fallbackTotal = rides.reduce((sum, ride) => sum + (ride.fallbacks.length > 0 ? 1 : 0), 0);

  return [
    '## With traffic',
    '',
    `Same driver stack through \`RideSimulation\` with NPC traffic on (seed ${trafficSeed}, ${trafficVehicleCount} cars, fixed-time signals and stop signs), at ${trafficTimeScale}x with ${tickSeconds} s physics ticks. The traffic governor holds the car at red lights, stop signs, yields and behind other cars; predicted time includes the expected signal delay. Rides with a safety fallback: ${fallbackTotal} of ${rides.length}. Deeper checks (overlap, red entries, crossing yield): \`npm run integration-check\`.`,
    '',
    '| Ride | Driver | Completed | Trip predicted / actual (s) | Stops at red | Stops behind a car | Yield stops | Safety fallbacks |',
    '|---|---|---|---|---|---|---|---|',
    ...rides.map(
      (ride) =>
        `| ${ride.name} | ${ride.driverLabel} | ${ride.completed ? 'yes' : 'no'} | ${ride.predictedSeconds?.toFixed(0) ?? 'n/a'} / ${ride.actualSeconds?.toFixed(0) ?? 'n/a'} | ${ride.redStops} | ${ride.leadStops} | ${ride.yieldStops} | ${ride.fallbacks.length > 0 ? ride.fallbacks.join('; ') : '0'} |`,
    ),
    '',
  ];
}

main();
