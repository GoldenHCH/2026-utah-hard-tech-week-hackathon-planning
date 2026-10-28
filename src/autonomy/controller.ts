import { clamp, wrapAngle } from './geometry';
import { speedAtDistance } from './speed';
import { defaultControllerParameters, defaultVehicleParameters } from './types';
import type {
  IControllerParameters,
  IControlOutput,
  IDrivablePath,
  IPoint,
  ISpeedProfile,
  ITrackingState,
  IVehicleParameters,
  IVehicleState,
} from './types';

interface IProjection {
  nearestIndex: number;
  distanceAlongPathMeters: number;
  crossTrackErrorMeters: number;
}

const stoppedSpeedMps = 0.05;
const feedforwardPreviewMeters = 1;

export function projectOntoPath(path: IDrivablePath, position: IPoint, startIndex: number): IProjection {
  const points = path.points;
  let segmentIndex = clamp(startIndex, 0, Math.max(0, points.length - 2));

  while (segmentIndex < points.length - 1) {
    const start = points[segmentIndex];
    const end = points[segmentIndex + 1];

    if (!start || !end) {
      break;
    }

    const segmentX = end.x - start.x;
    const segmentY = end.y - start.y;
    const segmentLengthSquared = segmentX * segmentX + segmentY * segmentY;
    const fraction =
      segmentLengthSquared > 1e-12
        ? ((position.x - start.x) * segmentX + (position.y - start.y) * segmentY) / segmentLengthSquared
        : 1;

    if (fraction > 1 && segmentIndex < points.length - 2) {
      segmentIndex++;
      continue;
    }

    const segmentLength = Math.sqrt(segmentLengthSquared);
    const clampedFraction = clamp(fraction, 0, 1);
    const offsetDistance = Math.hypot(
      position.x - (start.x + segmentX * clampedFraction),
      position.y - (start.y + segmentY * clampedFraction),
    );
    const sideOfPath = segmentX * (position.y - start.y) - segmentY * (position.x - start.x);
    const crossTrackErrorMeters = sideOfPath < 0 ? -offsetDistance : offsetDistance;

    return {
      nearestIndex: segmentIndex,
      distanceAlongPathMeters: start.distanceAlongPath + Math.max(0, fraction) * segmentLength,
      crossTrackErrorMeters,
    };
  }

  const only = points[0];

  return {
    nearestIndex: 0,
    distanceAlongPathMeters: 0,
    crossTrackErrorMeters: only ? Math.hypot(position.x - only.x, position.y - only.y) : 0,
  };
}

function pointAtPathDistance(path: IDrivablePath, distanceMeters: number, hintIndex: number): IPoint {
  const points = path.points;
  let segmentIndex = clamp(hintIndex, 0, Math.max(0, points.length - 2));

  while (segmentIndex < points.length - 2 && (points[segmentIndex + 1]?.distanceAlongPath ?? 0) < distanceMeters) {
    segmentIndex++;
  }

  const start = points[segmentIndex];
  const end = points[segmentIndex + 1] ?? start;

  if (!start || !end) {
    return { x: 0, y: 0 };
  }

  const span = end.distanceAlongPath - start.distanceAlongPath;
  const fraction = span > 1e-9 ? clamp((distanceMeters - start.distanceAlongPath) / span, 0, 1) : 0;

  return { x: start.x + (end.x - start.x) * fraction, y: start.y + (end.y - start.y) * fraction };
}

function choosePursuitTarget(
  path: IDrivablePath,
  vehicle: IVehicleState,
  projection: IProjection,
  lookaheadMeters: number,
  minLookaheadMeters: number,
): IPoint {
  const targetDistance = projection.distanceAlongPathMeters + lookaheadMeters;

  if (targetDistance <= path.totalLengthMeters) {
    return pointAtPathDistance(path, targetDistance, projection.nearestIndex);
  }

  const finalPoint = path.points[path.points.length - 1];

  if (!finalPoint) {
    return { x: vehicle.x, y: vehicle.y };
  }

  const distanceToFinal = Math.hypot(finalPoint.x - vehicle.x, finalPoint.y - vehicle.y);

  if (distanceToFinal >= minLookaheadMeters) {
    return { x: finalPoint.x, y: finalPoint.y };
  }

  const extension = minLookaheadMeters - distanceToFinal;

  return {
    x: finalPoint.x + Math.cos(finalPoint.heading) * extension,
    y: finalPoint.y + Math.sin(finalPoint.heading) * extension,
  };
}

function isTightCornerAhead(path: IDrivablePath, nearestIndex: number, windowMeters: number): boolean {
  const windowEnd = (path.points[nearestIndex]?.distanceAlongPath ?? 0) + windowMeters;

  for (let pointIndex = nearestIndex; pointIndex < path.points.length; pointIndex++) {
    const point = path.points[pointIndex];

    if (!point || point.distanceAlongPath > windowEnd) {
      return false;
    }

    if (point.isTighterThanVehicle) {
      return true;
    }
  }

  return false;
}

export function computeControl(
  vehicle: IVehicleState,
  path: IDrivablePath,
  profile: ISpeedProfile,
  tracking: ITrackingState,
  vehicleParameters: IVehicleParameters = defaultVehicleParameters,
  controllerOverrides: Partial<IControllerParameters> = {},
): IControlOutput {
  const parameters: IControllerParameters = { ...defaultControllerParameters, ...controllerOverrides };

  if (path.points.length < 2) {
    return {
      command: { steeringAngle: vehicle.steeringAngle, acceleration: -vehicleParameters.maxBrakeDeceleration },
      tracking,
      crossTrackErrorMeters: projectOntoPath(path, vehicle, 0).crossTrackErrorMeters,
      distanceAlongPathMeters: 0,
      remainingDistanceMeters: 0,
      targetSpeedMps: 0,
    };
  }

  const projection = projectOntoPath(path, vehicle, tracking.nearestIndex);
  const remainingDistanceMeters = path.totalLengthMeters - projection.distanceAlongPathMeters;
  const minLookaheadMeters = isTightCornerAhead(path, projection.nearestIndex, parameters.minLookaheadMeters)
    ? parameters.tightCornerLookaheadMeters
    : parameters.minLookaheadMeters;
  const lookaheadMeters = clamp(parameters.lookaheadGainSeconds * vehicle.speed, minLookaheadMeters, parameters.maxLookaheadMeters);
  const target = choosePursuitTarget(path, vehicle, projection, lookaheadMeters, minLookaheadMeters);
  const targetDistance = Math.max(Math.hypot(target.x - vehicle.x, target.y - vehicle.y), 1e-3);
  const bearingError = wrapAngle(Math.atan2(target.y - vehicle.y, target.x - vehicle.x) - vehicle.heading);
  const steeringAngle = Math.atan2(2 * vehicleParameters.wheelbaseMeters * Math.sin(bearingError), targetDistance);
  const targetSpeedMps = speedAtDistance(profile, projection.distanceAlongPathMeters);

  return {
    command: {
      steeringAngle,
      acceleration: chooseAcceleration(path, profile, vehicle, projection, targetSpeedMps, remainingDistanceMeters, parameters, vehicleParameters),
    },
    tracking: { nearestIndex: projection.nearestIndex },
    crossTrackErrorMeters: projection.crossTrackErrorMeters,
    distanceAlongPathMeters: projection.distanceAlongPathMeters,
    remainingDistanceMeters,
    targetSpeedMps,
  };
}

function chooseAcceleration(
  path: IDrivablePath,
  profile: ISpeedProfile,
  vehicle: IVehicleState,
  projection: IProjection,
  targetSpeedMps: number,
  remainingDistanceMeters: number,
  parameters: IControllerParameters,
  vehicleParameters: IVehicleParameters,
): number {
  if (remainingDistanceMeters <= parameters.hardStopDistanceMeters) {
    if (vehicle.speed < stoppedSpeedMps || remainingDistanceMeters <= stoppedSpeedMps) {
      return -vehicleParameters.maxBrakeDeceleration;
    }

    return -Math.min(vehicleParameters.maxBrakeDeceleration, (vehicle.speed * vehicle.speed) / (2 * remainingDistanceMeters));
  }

  const previewDistance = Math.min(path.totalLengthMeters, projection.distanceAlongPathMeters + feedforwardPreviewMeters);
  const previewSpeed = speedAtDistance(profile, previewDistance);
  const previewSpan = Math.max(previewDistance - projection.distanceAlongPathMeters, 1e-3);
  const feedforwardAcceleration = (previewSpeed * previewSpeed - targetSpeedMps * targetSpeedMps) / (2 * previewSpan);

  return feedforwardAcceleration + parameters.speedGainPerSecond * (targetSpeedMps - vehicle.speed);
}
