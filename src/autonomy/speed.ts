import { defaultSpeedProfileParameters } from './types';
import type { IDrivablePath, ISpeedProfile, ISpeedProfileParameters } from './types';

const minimumCurvature = 1e-4;
const predictionFloorSpeedMps = 0.3;
const profileSpacingMeters = 1;

interface IProfileSample {
  distanceMeters: number;
  speedCapMps: number;
}

function sampleSpeedCaps(path: IDrivablePath, parameters: ISpeedProfileParameters): IProfileSample[] {
  const samples: IProfileSample[] = [];
  const capFor = (curvature: number, speedLimitMps: number): number =>
    Math.min(
      parameters.maxSpeedMps,
      speedLimitMps,
      Math.sqrt(parameters.maxLateralAccelerationMps2 / Math.max(Math.abs(curvature), minimumCurvature)),
    );

  for (let pointIndex = 0; pointIndex < path.points.length - 1; pointIndex++) {
    const start = path.points[pointIndex];
    const end = path.points[pointIndex + 1];

    if (!start || !end) {
      continue;
    }

    const spanMeters = end.distanceAlongPath - start.distanceAlongPath;
    const pieceCount = Math.max(1, Math.ceil(spanMeters / profileSpacingMeters - 1e-9));

    for (let piece = 0; piece < pieceCount; piece++) {
      const fraction = piece / pieceCount;
      const curvature = Math.abs(start.curvature) + (Math.abs(end.curvature) - Math.abs(start.curvature)) * fraction;
      samples.push({
        distanceMeters: start.distanceAlongPath + spanMeters * fraction,
        speedCapMps: Math.min(
          capFor(curvature, start.speedLimitMps),
          start.isTighterThanVehicle || end.isTighterThanVehicle ? parameters.tightCornerSpeedMps : Number.POSITIVE_INFINITY,
        ),
      });
    }
  }

  const finalPoint = path.points[path.points.length - 1];

  if (finalPoint) {
    samples.push({ distanceMeters: finalPoint.distanceAlongPath, speedCapMps: 0 });
  }

  return samples;
}

export function buildSpeedProfile(
  path: IDrivablePath,
  startSpeedMps: number,
  overrides: Partial<ISpeedProfileParameters> = {},
): ISpeedProfile {
  const parameters: ISpeedProfileParameters = { ...defaultSpeedProfileParameters, ...overrides };
  const samples = sampleSpeedCaps(path, parameters);
  const distancesMeters = samples.map((sample) => sample.distanceMeters);
  const targetSpeedsMps = samples.map((sample) => sample.speedCapMps);
  const lastIndex = targetSpeedsMps.length - 1;

  if (lastIndex < 0) {
    return { distancesMeters, targetSpeedsMps };
  }

  targetSpeedsMps[lastIndex] = 0;

  for (let i = lastIndex - 1; i >= 0; i--) {
    const stepMeters = (distancesMeters[i + 1] ?? 0) - (distancesMeters[i] ?? 0);
    const brakingLimit = Math.sqrt((targetSpeedsMps[i + 1] ?? 0) ** 2 + 2 * parameters.comfortableDecelerationMps2 * stepMeters);
    targetSpeedsMps[i] = Math.min(targetSpeedsMps[i] ?? 0, brakingLimit);
  }

  targetSpeedsMps[0] = Math.min(targetSpeedsMps[0] ?? 0, Math.max(0, startSpeedMps));

  for (let i = 1; i <= lastIndex; i++) {
    const stepMeters = (distancesMeters[i] ?? 0) - (distancesMeters[i - 1] ?? 0);
    const accelerationLimit = Math.sqrt(
      (targetSpeedsMps[i - 1] ?? 0) ** 2 + 2 * parameters.comfortableAccelerationMps2 * stepMeters,
    );
    targetSpeedsMps[i] = Math.min(targetSpeedsMps[i] ?? 0, accelerationLimit);
  }

  return { distancesMeters, targetSpeedsMps };
}

export function predictTravelTimeSeconds(path: IDrivablePath, profile: ISpeedProfile): number {
  if (path.points.length < 2) {
    return 0;
  }

  let totalSeconds = 0;

  for (let i = 0; i < profile.distancesMeters.length - 1; i++) {
    const stepMeters = (profile.distancesMeters[i + 1] ?? 0) - (profile.distancesMeters[i] ?? 0);
    const averageSpeed = ((profile.targetSpeedsMps[i] ?? 0) + (profile.targetSpeedsMps[i + 1] ?? 0)) / 2;
    totalSeconds += stepMeters / Math.max(averageSpeed, predictionFloorSpeedMps);
  }

  return totalSeconds;
}

export function cumulativeTravelSeconds(profile: ISpeedProfile): number[] {
  const seconds = [0];

  for (let i = 0; i < profile.distancesMeters.length - 1; i++) {
    const stepMeters = (profile.distancesMeters[i + 1] ?? 0) - (profile.distancesMeters[i] ?? 0);
    const averageSpeed = ((profile.targetSpeedsMps[i] ?? 0) + (profile.targetSpeedsMps[i + 1] ?? 0)) / 2;
    seconds.push((seconds[i] ?? 0) + stepMeters / Math.max(averageSpeed, predictionFloorSpeedMps));
  }

  return seconds;
}

export function speedAtDistance(profile: ISpeedProfile, distanceMeters: number): number {
  const distances = profile.distancesMeters;

  if (distances.length < 2) {
    return profile.targetSpeedsMps[0] ?? 0;
  }

  let lowIndex = 0;
  let highIndex = distances.length - 1;

  while (highIndex - lowIndex > 1) {
    const middleIndex = Math.floor((lowIndex + highIndex) / 2);

    if ((distances[middleIndex] ?? 0) <= distanceMeters) {
      lowIndex = middleIndex;
    } else {
      highIndex = middleIndex;
    }
  }

  const startDistance = distances[lowIndex] ?? 0;
  const endDistance = distances[highIndex] ?? startDistance;
  const startSpeed = profile.targetSpeedsMps[lowIndex] ?? 0;
  const endSpeed = profile.targetSpeedsMps[highIndex] ?? startSpeed;

  if (endDistance - startDistance < 1e-9) {
    return startSpeed;
  }

  const fraction = Math.min(1, Math.max(0, (distanceMeters - startDistance) / (endDistance - startDistance)));

  return Math.sqrt(startSpeed ** 2 + (endSpeed ** 2 - startSpeed ** 2) * fraction);
}
