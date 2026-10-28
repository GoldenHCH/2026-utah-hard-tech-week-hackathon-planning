import { defaultSpeedProfileParameters } from './types';
import type { IDrivablePath, ISpeedProfile, ISpeedProfileParameters } from './types';

const minimumCurvature = 1e-4;
const predictionFloorSpeedMps = 0.3;

export function buildSpeedProfile(
  path: IDrivablePath,
  startSpeedMps: number,
  overrides: Partial<ISpeedProfileParameters> = {},
): ISpeedProfile {
  const parameters: ISpeedProfileParameters = { ...defaultSpeedProfileParameters, ...overrides };
  const targetSpeedsMps = path.points.map((point) =>
    Math.min(
      parameters.maxSpeedMps,
      point.speedLimitMps,
      Math.sqrt(parameters.maxLateralAccelerationMps2 / Math.max(Math.abs(point.curvature), minimumCurvature)),
    ),
  );
  const lastIndex = targetSpeedsMps.length - 1;

  if (lastIndex < 0) {
    return { targetSpeedsMps };
  }

  targetSpeedsMps[lastIndex] = 0;

  for (let i = lastIndex - 1; i >= 0; i--) {
    const stepMeters = segmentLength(path, i);
    const brakingLimit = Math.sqrt((targetSpeedsMps[i + 1] ?? 0) ** 2 + 2 * parameters.comfortableDecelerationMps2 * stepMeters);
    targetSpeedsMps[i] = Math.min(targetSpeedsMps[i] ?? 0, brakingLimit);
  }

  targetSpeedsMps[0] = Math.min(targetSpeedsMps[0] ?? 0, Math.max(0, startSpeedMps));

  for (let i = 1; i <= lastIndex; i++) {
    const stepMeters = segmentLength(path, i - 1);
    const accelerationLimit = Math.sqrt(
      (targetSpeedsMps[i - 1] ?? 0) ** 2 + 2 * parameters.comfortableAccelerationMps2 * stepMeters,
    );
    targetSpeedsMps[i] = Math.min(targetSpeedsMps[i] ?? 0, accelerationLimit);
  }

  return { targetSpeedsMps };
}

export function predictTravelTimeSeconds(path: IDrivablePath, profile: ISpeedProfile): number {
  let totalSeconds = 0;

  for (let i = 0; i < path.points.length - 1; i++) {
    const averageSpeed = ((profile.targetSpeedsMps[i] ?? 0) + (profile.targetSpeedsMps[i + 1] ?? 0)) / 2;
    totalSeconds += segmentLength(path, i) / Math.max(averageSpeed, predictionFloorSpeedMps);
  }

  return totalSeconds;
}

export function speedAtDistance(path: IDrivablePath, profile: ISpeedProfile, distanceMeters: number, hintIndex: number): number {
  const points = path.points;
  let i = Math.max(0, Math.min(hintIndex, points.length - 2));

  while (i < points.length - 2 && (points[i + 1]?.distanceAlongPath ?? 0) < distanceMeters) {
    i++;
  }

  const startDistance = points[i]?.distanceAlongPath ?? 0;
  const endDistance = points[i + 1]?.distanceAlongPath ?? startDistance;
  const startSpeed = profile.targetSpeedsMps[i] ?? 0;
  const endSpeed = profile.targetSpeedsMps[i + 1] ?? startSpeed;

  if (endDistance - startDistance < 1e-9) {
    return startSpeed;
  }

  const fraction = Math.min(1, Math.max(0, (distanceMeters - startDistance) / (endDistance - startDistance)));

  return Math.sqrt(startSpeed ** 2 + (endSpeed ** 2 - startSpeed ** 2) * fraction);
}

function segmentLength(path: IDrivablePath, i: number): number {
  const start = path.points[i];
  const end = path.points[i + 1];

  if (!start || !end) {
    return 0;
  }

  return end.distanceAlongPath - start.distanceAlongPath;
}
