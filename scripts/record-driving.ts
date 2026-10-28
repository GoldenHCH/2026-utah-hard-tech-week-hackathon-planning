import { existsSync, mkdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { computeControl } from '../src/autonomy/controller';
import { wrapAngle } from '../src/autonomy/geometry';
import { extractFeatures, featureNames } from '../src/autonomy/learned/features';
import { createNeuralControlPolicy, validateDrivingPolicyModel } from '../src/autonomy/learned/policy';
import type { ControlPolicy, ITrainingManifest, ITrainingSample } from '../src/autonomy/learned/types';
import { locateOnEdge, poseAtLocation } from '../src/autonomy/path';
import { defaultVehicleParameters } from '../src/autonomy/types';
import type { IRoadGraph, IRoadLocation, IVehicleState } from '../src/autonomy/types';
import { stepVehicle } from '../src/autonomy/vehicle';
import {
  buildDemoRide,
  buildHeldOutRoutes,
  buildSyntheticGridGraph,
  createSeededRandom,
  heldOutEdgeIds,
  homeLocation,
  loadSlcMap,
  pickableEdges,
  planLeg,
  planRideLegs,
  randomBetween,
  randomRoadLocation,
} from './lib/driving-routes';
import type { IDrivingRoute, ISlcMap, RandomSource } from './lib/driving-routes';

interface ICliOptions {
  round: number;
  modelPath: string;
  rideCount: number;
  stride: number;
}

interface IRideSpec {
  name: string;
  graph: IRoadGraph;
  stops: IRoadLocation[];
}

interface IRecorderStats {
  legCount: number;
  completedLegCount: number;
  abortedLegCount: number;
  sampleCount: number;
  crossTrackSum: number;
  crossTrackTicks: number;
}

interface ISteeringPerturbation {
  offsetRadians: number;
  remainingSeconds: number;
}

interface ILegOutcome {
  vehicle: IVehicleState;
  location: IRoadLocation;
  completed: boolean;
}

const dt = 0.02;
const vehicleParameters = defaultVehicleParameters;
const dataDirectory = 'data/training';
const manifestPath = `${dataDirectory}/manifest.json`;
const arrivalDistanceMeters = 2;
const arrivalSpeedMps = 0.2;
const gridRideShare = 0.25;
const demoRideEvery = 10;
const realHomeShare = 0.4;
const maxSharedHeldOutEdgesPerLeg = 2;
const minTrainingLegMeters = 300;
const maxTrainingLegMeters = 1800;
const startLateralOffsetMeters = 1.5;
const startHeadingOffsetRadians = (15 * Math.PI) / 180;
const noisyLegShare = 0.8;
const perturbationsPerSecond = 0.3;
const perturbationMaxRadians = (8 * Math.PI) / 180;
const perturbationMinSeconds = 0.5;
const perturbationMaxSeconds = 1.5;
const daggerAbortCrossTrackMeters = 6;
const legTimeoutFactor = 2;
const legTimeoutSlackSeconds = 20;
const featureDecimals = 1e4;

function parseOptions(argv: string[]): ICliOptions {
  const options: ICliOptions = { round: 0, modelPath: 'public/models/driving-policy.json', rideCount: 40, stride: 10 };

  for (let index = 0; index < argv.length; index++) {
    const flag = argv[index];
    const value = argv[index + 1] ?? '';

    if (flag === '--round') {
      options.round = Number.parseInt(value, 10);
      index++;
    } else if (flag === '--model') {
      options.modelPath = value;
      index++;
    } else if (flag === '--rides') {
      options.rideCount = Number.parseInt(value, 10);
      index++;
    } else if (flag === '--stride') {
      options.stride = Math.max(1, Number.parseInt(value, 10));
      index++;
    }
  }

  if (!Number.isInteger(options.round) || options.round < 0) {
    throw new Error('--round must be a non-negative integer');
  }

  if (!Number.isInteger(options.rideCount) || options.rideCount < 1) {
    throw new Error('--rides must be a positive integer');
  }

  return options;
}

function roundValue(value: number): number {
  return Math.round(value * featureDecimals) / featureDecimals;
}

function overlapsHeldOut(graph: IRoadGraph, home: IRoadLocation, pickup: IRoadLocation, destination: IRoadLocation, heldOut: Set<string>): boolean {
  if (heldOut.has(pickup.edgeId) || heldOut.has(destination.edgeId)) {
    return true;
  }

  const legs = planRideLegs(graph, { home, pickup, destination }, vehicleParameters);

  if (!legs) {
    return true;
  }

  return legs.some((leg) => leg.edgeIds.filter((edgeId) => heldOut.has(edgeId)).length > maxSharedHeldOutEdgesPerLeg);
}

function legLengthsInRange(graph: IRoadGraph, home: IRoadLocation, pickup: IRoadLocation, destination: IRoadLocation): boolean {
  const legs = planRideLegs(graph, { home, pickup, destination }, vehicleParameters);

  return (
    legs !== null &&
    legs.every((leg) => leg.path.totalLengthMeters <= maxTrainingLegMeters) &&
    (legs[1]?.path.totalLengthMeters ?? 0) >= minTrainingLegMeters
  );
}

function pickSlcRide(map: ISlcMap, random: RandomSource, heldOut: Set<string>, rideIndex: number): IRideSpec {
  const edges = pickableEdges(map.graph).filter((edge) => !heldOut.has(edge.id));

  for (let attempt = 0; attempt < 500; attempt++) {
    const home = random() < realHomeShare ? homeLocation(map.world) : randomRoadLocation(random, edges);
    const pickup = randomRoadLocation(random, edges);
    const destination = randomRoadLocation(random, edges);

    if (pickup.edgeId === destination.edgeId || overlapsHeldOut(map.graph, home, pickup, destination, heldOut)) {
      continue;
    }

    if (legLengthsInRange(map.graph, home, pickup, destination)) {
      return { name: `slc-${rideIndex}`, graph: map.graph, stops: [home, pickup, destination, home] };
    }
  }

  throw new Error('Could not find a training ride on the SLC graph');
}

function pickGridRide(graph: IRoadGraph, random: RandomSource, rideIndex: number): IRideSpec {
  const edges = pickableEdges(graph);

  for (let attempt = 0; attempt < 500; attempt++) {
    const home = randomRoadLocation(random, edges);
    const pickup = randomRoadLocation(random, edges);
    const destination = randomRoadLocation(random, edges);
    if (pickup.edgeId !== destination.edgeId && legLengthsInRange(graph, home, pickup, destination)) {
      return { name: `grid-${rideIndex}`, graph, stops: [home, pickup, destination, home] };
    }
  }

  throw new Error('Could not find a training ride on the grid graph');
}

function demoRideSpec(map: ISlcMap, demo: IDrivingRoute, rideIndex: number): IRideSpec {
  return { name: `demo-${rideIndex}`, graph: map.graph, stops: [demo.home, demo.pickup, demo.destination, demo.home] };
}

function hasArrived(vehicle: IVehicleState, finalPoint: { x: number; y: number }): boolean {
  return Math.hypot(finalPoint.x - vehicle.x, finalPoint.y - vehicle.y) <= arrivalDistanceMeters && vehicle.speed < arrivalSpeedMps;
}

function perturbStart(vehicle: IVehicleState, random: RandomSource): IVehicleState {
  const lateralOffset = randomBetween(random, -startLateralOffsetMeters, startLateralOffsetMeters);

  return {
    ...vehicle,
    x: vehicle.x - Math.sin(vehicle.heading) * lateralOffset,
    y: vehicle.y + Math.cos(vehicle.heading) * lateralOffset,
    heading: wrapAngle(vehicle.heading + randomBetween(random, -startHeadingOffsetRadians, startHeadingOffsetRadians)),
  };
}

function nextPerturbation(current: ISteeringPerturbation | null, random: RandomSource): ISteeringPerturbation | null {
  if (current && current.remainingSeconds > 0) {
    return { ...current, remainingSeconds: current.remainingSeconds - dt };
  }

  if (random() < perturbationsPerSecond * dt) {
    return {
      offsetRadians: randomBetween(random, -perturbationMaxRadians, perturbationMaxRadians),
      remainingSeconds: randomBetween(random, perturbationMinSeconds, perturbationMaxSeconds),
    };
  }

  return null;
}

function driveLeg(
  spec: IRideSpec,
  legIndex: number,
  startVehicle: IVehicleState,
  from: IRoadLocation,
  to: IRoadLocation,
  driverPolicy: ControlPolicy | null,
  random: RandomSource,
  stride: number,
  samples: string[],
  stats: IRecorderStats,
): ILegOutcome {
  const leg = planLeg(spec.graph, from, to, startVehicle.speed, vehicleParameters);
  stats.legCount++;

  if (!leg) {
    stats.abortedLegCount++;

    return { vehicle: startVehicle, location: from, completed: false };
  }

  const isNoisy = driverPolicy === null && random() < noisyLegShare;
  const finalPoint = leg.path.points[leg.path.points.length - 1] ?? { x: 0, y: 0 };
  const timeLimitSeconds = Math.max(leg.predictedSeconds * legTimeoutFactor, leg.predictedSeconds + legTimeoutSlackSeconds);
  const routeLabel = `${spec.name}/leg-${legIndex}`;
  let vehicle = isNoisy ? perturbStart(startVehicle, random) : startVehicle;
  let tracking = { nearestIndex: 0 };
  let perturbation: ISteeringPerturbation | null = null;
  let completed = false;

  for (let tick = 0; tick * dt < timeLimitSeconds; tick++) {
    if (hasArrived(vehicle, finalPoint)) {
      completed = true;
      break;
    }

    const expert = computeControl(vehicle, leg.path, leg.profile, tracking, vehicleParameters);

    if (tick % stride === 0) {
      const { features } = extractFeatures(vehicle, leg.path, leg.profile, tracking, vehicleParameters);
      const sample: ITrainingSample = {
        features: features.map(roundValue),
        steeringAngle: roundValue(expert.command.steeringAngle),
        acceleration: roundValue(expert.command.acceleration),
        source: driverPolicy === null ? 'expert' : 'dagger',
        route: routeLabel,
      };
      samples.push(JSON.stringify(sample));
      stats.sampleCount++;
    }

    stats.crossTrackSum += Math.abs(expert.crossTrackErrorMeters);
    stats.crossTrackTicks++;

    if (driverPolicy !== null && Math.abs(expert.crossTrackErrorMeters) > daggerAbortCrossTrackMeters) {
      break;
    }

    let executed = expert.command;

    if (driverPolicy !== null) {
      executed = driverPolicy(vehicle, leg.path, leg.profile, tracking, vehicleParameters).command;
    } else if (isNoisy) {
      perturbation = nextPerturbation(perturbation, random);
      executed = { ...expert.command, steeringAngle: expert.command.steeringAngle + (perturbation?.offsetRadians ?? 0) };
    }

    tracking = expert.tracking;
    vehicle = stepVehicle(vehicle, executed, vehicleParameters, dt);
  }

  completed = completed || hasArrived(vehicle, finalPoint);

  if (completed) {
    stats.completedLegCount++;

    return { vehicle, location: locateOnEdge(spec.graph, to.edgeId, vehicle), completed };
  }

  stats.abortedLegCount++;
  const targetPose = poseAtLocation(spec.graph, to);

  return {
    vehicle: { x: targetPose.x, y: targetPose.y, heading: targetPose.heading, speed: 0, steeringAngle: 0 },
    location: to,
    completed,
  };
}

function driveRide(
  spec: IRideSpec,
  driverPolicy: ControlPolicy | null,
  random: RandomSource,
  stride: number,
  samples: string[],
  stats: IRecorderStats,
): void {
  const start = spec.stops[0];

  if (!start) {
    return;
  }

  const startPose = poseAtLocation(spec.graph, start);
  let vehicle: IVehicleState = { x: startPose.x, y: startPose.y, heading: startPose.heading, speed: 0, steeringAngle: 0 };
  let location = start;

  for (let legIndex = 1; legIndex < spec.stops.length; legIndex++) {
    const destination = spec.stops[legIndex];

    if (!destination) {
      return;
    }

    const outcome = driveLeg(spec, legIndex, vehicle, location, destination, driverPolicy, random, stride, samples, stats);
    vehicle = outcome.vehicle;
    location = outcome.location;
  }
}

function loadDriverPolicy(options: ICliOptions): ControlPolicy | null {
  if (options.round === 0) {
    return null;
  }

  if (!existsSync(options.modelPath)) {
    throw new Error(`Round ${options.round} needs a trained model at ${options.modelPath}`);
  }

  return createNeuralControlPolicy(validateDrivingPolicyModel(JSON.parse(readFileSync(options.modelPath, 'utf8'))));
}

function updateManifest(roundFile: string, heldOutRoutes: IDrivingRoute[]): void {
  const existing: ITrainingManifest | null = existsSync(manifestPath)
    ? (JSON.parse(readFileSync(manifestPath, 'utf8')) as ITrainingManifest)
    : null;
  const rounds = [...new Set([...(existing?.rounds ?? []), roundFile])].sort();
  const manifest: ITrainingManifest = {
    featureNames,
    rounds,
    heldOutRoutes: heldOutRoutes.map((route) => route.description),
  };
  writeFileSync(manifestPath, `${JSON.stringify(manifest, null, 2)}\n`);
}

function main(): void {
  const options = parseOptions(process.argv.slice(2));
  const startedAt = Date.now();
  const driverPolicy = loadDriverPolicy(options);
  const map = loadSlcMap();
  const gridGraph = buildSyntheticGridGraph();
  const heldOutRoutes = buildHeldOutRoutes(map, vehicleParameters);
  const heldOut = heldOutEdgeIds(map, heldOutRoutes, vehicleParameters);
  const demo = buildDemoRide(map.world);
  const random = createSeededRandom(1000 + options.round);
  const samples: string[] = [];
  const stats: IRecorderStats = {
    legCount: 0,
    completedLegCount: 0,
    abortedLegCount: 0,
    sampleCount: 0,
    crossTrackSum: 0,
    crossTrackTicks: 0,
  };

  for (let rideIndex = 0; rideIndex < options.rideCount; rideIndex++) {
    const spec =
      rideIndex % demoRideEvery === 0
        ? demoRideSpec(map, demo, rideIndex)
        : random() < gridRideShare
          ? pickGridRide(gridGraph, random, rideIndex)
          : pickSlcRide(map, random, heldOut, rideIndex);
    driveRide(spec, driverPolicy, random, options.stride, samples, stats);
  }

  mkdirSync(dataDirectory, { recursive: true });
  const roundFile = `round-${options.round}.jsonl`;
  const roundPath = `${dataDirectory}/${roundFile}`;
  writeFileSync(roundPath, samples.length > 0 ? `${samples.join('\n')}\n` : '');
  updateManifest(roundFile, heldOutRoutes);

  const sizeMegabytes = statSync(roundPath).size / 1e6;
  const meanCrossTrack = stats.crossTrackTicks > 0 ? stats.crossTrackSum / stats.crossTrackTicks : 0;
  console.log(
    `round ${options.round} (${driverPolicy === null ? 'expert + noise' : 'dagger'}): ${options.rideCount} rides, ` +
      `${stats.legCount} legs (${stats.completedLegCount} completed, ${stats.abortedLegCount} aborted), ` +
      `${stats.sampleCount} samples (every ${options.stride} ticks), mean |cross-track| ${meanCrossTrack.toFixed(3)} m, ` +
      `${roundPath} ${sizeMegabytes.toFixed(1)} MB, ${((Date.now() - startedAt) / 1000).toFixed(1)} s`,
  );
}

main();
