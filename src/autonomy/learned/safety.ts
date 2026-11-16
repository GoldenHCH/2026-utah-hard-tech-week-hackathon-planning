import { headingErrorAtProjection } from './features';
import type { IControlOutput, IDrivablePath, IVehicleParameters } from '../types';
import type { ControlPolicy, ISafeguardedPolicy, ISafetyFallbackEvent, ISafetyMonitorOptions } from './types';

export const defaultSafetyMonitorOptions: ISafetyMonitorOptions = {
  maxCrossTrackErrorMeters: 2,
  maxHeadingErrorRadians: (45 * Math.PI) / 180,
  stallSpeedMps: 0.1,
  stallTickLimit: 150,
  stallMinRemainingMeters: 3,
};

const commandTolerance = 1e-6;
const degreesPerRadian = 180 / Math.PI;

function describeCommandProblem(output: IControlOutput, vehicleParameters: IVehicleParameters): string | null {
  const { steeringAngle, acceleration } = output.command;

  if (!Number.isFinite(steeringAngle) || !Number.isFinite(acceleration)) {
    return `non-finite command (steer ${steeringAngle}, accel ${acceleration})`;
  }

  if (Math.abs(steeringAngle) > vehicleParameters.maxSteeringAngle + commandTolerance) {
    return `steering out of range ${(steeringAngle * degreesPerRadian).toFixed(1)}°`;
  }

  if (
    acceleration > vehicleParameters.maxAcceleration + commandTolerance ||
    acceleration < -vehicleParameters.maxBrakeDeceleration - commandTolerance
  ) {
    return `acceleration out of range ${acceleration.toFixed(2)} m/s²`;
  }

  return null;
}

export function createSafeguardedPolicy(
  candidate: ControlPolicy,
  fallback: ControlPolicy,
  overrides: Partial<ISafetyMonitorOptions> = {},
): ISafeguardedPolicy {
  const options: ISafetyMonitorOptions = { ...defaultSafetyMonitorOptions, ...overrides };
  const events: ISafetyFallbackEvent[] = [];
  let currentPath: IDrivablePath | null = null;
  let fallbackActive = false;
  let stalledTicks = 0;

  const policy: ControlPolicy = (vehicle, path, profile, tracking, vehicleParameters) => {
    if (path !== currentPath) {
      currentPath = path;
      fallbackActive = false;
      stalledTicks = 0;
    }

    if (fallbackActive) {
      return fallback(vehicle, path, profile, tracking, vehicleParameters);
    }

    const output = candidate(vehicle, path, profile, tracking, vehicleParameters);

    if (path.points.length < 2) {
      return output;
    }

    const headingErrorRadians = headingErrorAtProjection(vehicle, path, {
      nearestIndex: output.tracking.nearestIndex,
      distanceAlongPathMeters: output.distanceAlongPathMeters,
      crossTrackErrorMeters: output.crossTrackErrorMeters,
    });
    const isStalled =
      vehicle.speed < options.stallSpeedMps &&
      output.remainingDistanceMeters > options.stallMinRemainingMeters &&
      !(options.isIntentionalStop?.() ?? false);
    stalledTicks = isStalled ? stalledTicks + 1 : 0;
    const reason =
      describeCommandProblem(output, vehicleParameters) ??
      (Math.abs(output.crossTrackErrorMeters) > options.maxCrossTrackErrorMeters
        ? `cross-track ${Math.abs(output.crossTrackErrorMeters).toFixed(2)} m`
        : Math.abs(headingErrorRadians) > options.maxHeadingErrorRadians
          ? `heading error ${(Math.abs(headingErrorRadians) * degreesPerRadian).toFixed(1)}°`
          : stalledTicks >= options.stallTickLimit
            ? `stalled ${output.remainingDistanceMeters.toFixed(0)} m before the stop`
            : null);

    if (reason === null) {
      return output;
    }

    fallbackActive = true;
    const event: ISafetyFallbackEvent = {
      reason,
      streetName: options.locateStreetName?.({ x: vehicle.x, y: vehicle.y }) ?? 'unknown street',
      crossTrackErrorMeters: output.crossTrackErrorMeters,
      headingErrorRadians,
      distanceAlongPathMeters: output.distanceAlongPathMeters,
    };
    events.push(event);
    options.onFallback?.({ ...event });

    return fallback(vehicle, path, profile, tracking, vehicleParameters);
  };

  return {
    policy,
    getEvents: (): ISafetyFallbackEvent[] => events.map((event) => ({ ...event })),
    isFallbackActive: (): boolean => fallbackActive,
    reset: (): void => {
      events.length = 0;
      fallbackActive = false;
      currentPath = null;
      stalledTicks = 0;
    },
  };
}
