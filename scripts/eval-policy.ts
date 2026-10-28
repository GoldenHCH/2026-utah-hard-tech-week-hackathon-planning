import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname } from 'node:path';
import { createNeuralPolicy, classicalPolicyDescriptor, validateDrivingPolicyModel } from '../src/autonomy/learned/policy';
import { createSafeguardedPolicy } from '../src/autonomy/learned/safety';
import type { IControlPolicyDescriptor, IDrivingPolicyModel, ISafeguardedPolicy } from '../src/autonomy/learned/types';
import { RideDriver } from '../src/autonomy/ride';
import type { RideState } from '../src/autonomy/ride';
import { defaultVehicleParameters } from '../src/autonomy/types';
import { buildDemoRide, buildHeldOutRoutes, loadSlcMap, streetNameLocator } from './lib/driving-routes';
import type { IDrivingRoute, ISlcMap } from './lib/driving-routes';

interface ICliOptions {
  modelPath: string;
  outPath: string;
}

interface IRunMetrics {
  routeName: string;
  seenInTraining: boolean;
  driverLabel: string;
  completed: boolean;
  outcome: string;
  meanCrossTrackMeters: number;
  maxCrossTrackMeters: number;
  oscillationsPerKm: number;
  distanceKm: number;
  stopErrorMeters: number | null;
  predictedSeconds: number | null;
  actualSeconds: number | null;
  fallbackCount: number;
  firstFallback: string;
}

const tickSeconds = 0.02;
const idleStepSeconds = 1;
const windowOpensAtSeconds = 9 * 3600;
const windowClosesAtSeconds = 17 * 3600;
const startClockSeconds = 13.5 * 3600;
const boardingWaitSeconds = 20;
const returnBufferSeconds = 300;
const rideLimitSeconds = 20 * 60;
const steeringDeadbandRadians = (0.5 * Math.PI) / 180;
const drivingStates: RideState[] = ['DRIVING_TO_PICKUP', 'DRIVING_TO_DESTINATION', 'RETURNING_TO_OWNER'];
const arrivalStates: RideState[] = ['ARRIVED_AT_PICKUP', 'TRIP_COMPLETED', 'PARKED_AT_OWNER'];
const stopPattern = /stopped ([\d.]+) m from target/;

function parseOptions(argv: string[]): ICliOptions {
  const options: ICliOptions = { modelPath: 'public/models/driving-policy.json', outPath: 'docs/ai-driver-results.md' };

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

function runRide(
  map: ISlcMap,
  route: IDrivingRoute,
  descriptor: IControlPolicyDescriptor,
  safeguard: ISafeguardedPolicy | null,
): IRunMetrics {
  const driver = new RideDriver({
    graph: map.graph,
    ownerHome: route.home,
    windowOpensAtSeconds,
    windowClosesAtSeconds,
    boardingWaitSeconds,
    returnBufferSeconds,
    vehicleParameters: defaultVehicleParameters,
    controlPolicy: safeguard?.policy ?? descriptor.policy,
  });

  while (driver.getTimeSeconds() < startClockSeconds) {
    driver.tick(idleStepSeconds);
  }

  const decision = driver.requestRide({ id: route.name, pickup: route.pickup, destination: route.destination });
  const metrics: IRunMetrics = {
    routeName: route.name,
    seenInTraining: route.name === 'demo',
    driverLabel: safeguard ? `${descriptor.label} + safety` : descriptor.label,
    completed: false,
    outcome: decision.accepted ? 'timed out' : `declined: ${decision.reason}`,
    meanCrossTrackMeters: 0,
    maxCrossTrackMeters: 0,
    oscillationsPerKm: 0,
    distanceKm: 0,
    stopErrorMeters: null,
    predictedSeconds: decision.predictedReturnAtSeconds === null ? null : decision.predictedReturnAtSeconds - decision.decidedAtSeconds,
    actualSeconds: null,
    fallbackCount: 0,
    firstFallback: '',
  };

  if (!decision.accepted) {
    return metrics;
  }

  let previous = driver.getVehicle();
  let crossTrackSum = 0;
  let crossTrackTicks = 0;
  let distanceMeters = 0;
  let lastSteeringSign = 0;
  let signChanges = 0;

  while (driver.getTimeSeconds() - decision.decidedAtSeconds < rideLimitSeconds && driver.getState() !== 'PARKED_AT_OWNER') {
    const tick = driver.tick(tickSeconds);

    if (!drivingStates.includes(tick.state)) {
      previous = tick.vehicle;
      continue;
    }

    const crossTrack = Math.abs(tick.crossTrackErrorMeters);
    crossTrackSum += crossTrack;
    crossTrackTicks++;
    metrics.maxCrossTrackMeters = Math.max(metrics.maxCrossTrackMeters, crossTrack);
    distanceMeters += Math.hypot(tick.vehicle.x - previous.x, tick.vehicle.y - previous.y);
    previous = tick.vehicle;

    if (Math.abs(tick.vehicle.steeringAngle) > steeringDeadbandRadians) {
      const sign = Math.sign(tick.vehicle.steeringAngle);

      if (lastSteeringSign !== 0 && sign !== lastSteeringSign) {
        signChanges++;
      }

      lastSteeringSign = sign;
    }
  }

  const stopErrors = driver
    .getTimeline()
    .filter((entry) => arrivalStates.includes(entry.state))
    .map((entry) => Number.parseFloat(stopPattern.exec(entry.detail)?.[1] ?? 'NaN'))
    .filter((value) => Number.isFinite(value));
  const actualReturn = driver.getActualReturnAtSeconds();
  const events = safeguard?.getEvents() ?? [];
  const firstEvent = events[0];

  metrics.completed = driver.getState() === 'PARKED_AT_OWNER';
  metrics.outcome = metrics.completed ? 'parked' : `stuck in ${driver.getState()}`;
  metrics.meanCrossTrackMeters = crossTrackTicks > 0 ? crossTrackSum / crossTrackTicks : 0;
  metrics.distanceKm = distanceMeters / 1000;
  metrics.oscillationsPerKm = distanceMeters > 0 ? signChanges / metrics.distanceKm : 0;
  metrics.stopErrorMeters = stopErrors.length > 0 ? stopErrors.reduce((sum, value) => sum + value, 0) / stopErrors.length : null;
  metrics.actualSeconds = actualReturn === null ? null : actualReturn - decision.decidedAtSeconds;
  metrics.fallbackCount = events.length;
  metrics.firstFallback = firstEvent ? `${firstEvent.streetName} (${firstEvent.reason})` : '';

  return metrics;
}

function formatOptional(value: number | null, digits: number): string {
  return value === null ? 'n/a' : value.toFixed(digits);
}

function formatTable(rows: IRunMetrics[]): string {
  const header =
    '| Route | Seen in training | Driver | Completed | Mean xte (m) | Max xte (m) | Osc. / km | Stop error (m) | Predicted (s) | Actual (s) | Fallbacks | First fallback |';
  const divider = '|---|---|---|---|---|---|---|---|---|---|---|---|';
  const lines = rows.map((row) =>
    [
      '',
      row.routeName,
      row.seenInTraining ? 'yes' : 'no',
      row.driverLabel,
      row.completed ? 'yes' : `no (${row.outcome})`,
      row.meanCrossTrackMeters.toFixed(3),
      row.maxCrossTrackMeters.toFixed(2),
      row.oscillationsPerKm.toFixed(1),
      formatOptional(row.stopErrorMeters, 2),
      formatOptional(row.predictedSeconds, 1),
      formatOptional(row.actualSeconds, 1),
      String(row.fallbackCount),
      row.firstFallback === '' ? '-' : row.firstFallback,
      '',
    ].join(' | ').trim(),
  );

  return [header, divider, ...lines].join('\n');
}

function loadModel(modelPath: string): IDrivingPolicyModel | null {
  if (!existsSync(modelPath)) {
    return null;
  }

  return validateDrivingPolicyModel(JSON.parse(readFileSync(modelPath, 'utf8')));
}

function main(): void {
  const options = parseOptions(process.argv.slice(2));
  const map = loadSlcMap();
  const routes = [buildDemoRide(map.world), ...buildHeldOutRoutes(map, defaultVehicleParameters)];
  const model = loadModel(options.modelPath);
  const neural = model ? createNeuralPolicy(model) : null;
  const locateStreetName = streetNameLocator(map);
  const rows: IRunMetrics[] = [];

  for (const route of routes) {
    rows.push(runRide(map, route, classicalPolicyDescriptor, null));

    if (neural) {
      const safeguard = createSafeguardedPolicy(neural.policy, classicalPolicyDescriptor.policy, { locateStreetName });
      rows.push(runRide(map, route, neural, safeguard));
    }
  }

  const headerLines = [
    '# AI driver results',
    '',
    `- Date: ${new Date().toISOString().slice(0, 10)}`,
    model
      ? `- Model: \`${options.modelPath}\`, ${neural?.parameterCount ?? 0} parameters, trained ${model.trainedAt} on ${model.trainingSampleCount} samples`
      : `- Model: none found at \`${options.modelPath}\`; classical driver only`,
    '- Each run is a full ride through `RideDriver` on the SLC graph: home -> pickup -> destination -> home, window 9:00-17:00, request at 13:30, 0.02 s ticks, 20 min limit.',
    '- The neural driver runs behind the safety monitor (2.0 m cross-track, 45° heading, or stalled 3 s short of the stop; the classical expert itself peaks at 1.48 m and 40° in the demo ride\'s tight corners); a fallback hands the rest of that leg to the classical controller.',
    '- The demo ride was seen in training. The held-out pickup/drop-off pairs were never used for training, and no training ride leg shares more than 2 road segments with a held-out passenger leg (home legs still use the streets around the owner\'s home).',
    '- Oscillation counts steering sign changes per km (0.5° deadband). Stop error is the mean distance to the target at each arrival.',
    '',
    'Routes:',
    '',
    ...routes.map((route) => `- ${route.description}`),
    '',
  ];
  const table = formatTable(rows);
  const document = `${headerLines.join('\n')}\n${table}\n`;
  mkdirSync(dirname(options.outPath), { recursive: true });
  writeFileSync(options.outPath, document);
  console.log(document);
}

main();
