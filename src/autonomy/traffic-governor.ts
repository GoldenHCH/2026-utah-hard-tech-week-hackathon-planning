import type { ControlPolicy } from './learned/types';
import { defaultVehicleBody } from './types';
import type { IDrivablePath, IVehicleParameters, IVehicleState } from './types';

export type TrafficStopReason = 'red' | 'yellow' | 'stop-sign' | 'yield';

export interface ITrafficLead {
  distanceMeters: number;
  speedMps: number;
}

export interface ITrafficSituation {
  stopDistanceMeters: number | null;
  stopReason: TrafficStopReason | null;
  stopBlockersWaiting: boolean;
  lead: ITrafficLead | null;
  boxHold: ITrafficBoxHold | null;
}

export interface ITrafficBoxHold {
  distanceMeters: number;
  cause: 'lead' | 'red';
}

export type TrafficSensor = (vehicle: IVehicleState, path: IDrivablePath) => ITrafficSituation | null;

export type GovernorHoldCause = TrafficStopReason | 'lead';

export interface ITrafficGovernorParameters {
  frontReachMeters: number;
  stopMarginMeters: number;
  leadBodyLengthMeters: number;
  minimumGapMeters: number;
  timeHeadwaySeconds: number;
  comfortableAccelerationMps2: number;
  comfortableDecelerationMps2: number;
  yellowStopDecelerationMps2: number;
  yellowGoSeconds: number;
  committedPastLineMeters: number;
  approachResponseSeconds: number;
  holdingAccelerationMps2: number;
  deadlockReleaseSeconds: number;
  blockersStoppedSeconds: number;
  releasedLineToleranceMeters: number;
  stalledSpeedMps: number;
}

export interface ITrafficGovernorState {
  cause: GovernorHoldCause | null;
  holding: boolean;
  limitMps2: number;
  situation: ITrafficSituation | null;
  deadlockReleases: number;
}

export interface ITrafficGovernor {
  policy: ControlPolicy;
  isIntentionalStop(): boolean;
  getState(): ITrafficGovernorState;
}

export const defaultTrafficGovernorParameters: ITrafficGovernorParameters = {
  frontReachMeters: defaultVehicleBody.centreAheadMeters + defaultVehicleBody.lengthMeters / 2,
  stopMarginMeters: 0.5,
  leadBodyLengthMeters: 4.5,
  minimumGapMeters: 2,
  timeHeadwaySeconds: 1.5,
  comfortableAccelerationMps2: 1.5,
  comfortableDecelerationMps2: 2,
  yellowStopDecelerationMps2: 4,
  yellowGoSeconds: 2,
  committedPastLineMeters: 0.5,
  approachResponseSeconds: 0.5,
  holdingAccelerationMps2: 0.5,
  deadlockReleaseSeconds: 30,
  blockersStoppedSeconds: 4,
  releasedLineToleranceMeters: 3,
  stalledSpeedMps: 0.2,
};

interface ILimit {
  cause: GovernorHoldCause;
  accelerationMps2: number;
}

interface IReleasedLine {
  x: number;
  y: number;
}

export function createTrafficGovernor(
  inner: ControlPolicy,
  sense: TrafficSensor,
  overrides: Partial<ITrafficGovernorParameters> = {},
  clock: (() => number) | null = null,
): ITrafficGovernor {
  const parameters: ITrafficGovernorParameters = { ...defaultTrafficGovernorParameters, ...overrides };
  let state: ITrafficGovernorState = { cause: null, holding: false, limitMps2: Number.POSITIVE_INFINITY, situation: null, deadlockReleases: 0 };
  let yellowDecision: { stopDistanceMeters: number; stop: boolean } | null = null;
  let stalledSinceSeconds: number | null = null;
  let blockersStoppedSinceSeconds: number | null = null;
  let releasedLine: IReleasedLine | null = null;
  let deadlockReleases = 0;

  const linePoint = (vehicle: IVehicleState, stopDistanceMeters: number): IReleasedLine => ({
    x: vehicle.x + Math.cos(vehicle.heading) * stopDistanceMeters,
    y: vehicle.y + Math.sin(vehicle.heading) * stopDistanceMeters,
  });

  const isReleased = (vehicle: IVehicleState, situation: ITrafficSituation, stopDistanceMeters: number): boolean => {
    if (!releasedLine) {
      return false;
    }

    const line = linePoint(vehicle, stopDistanceMeters);
    const sameLine = Math.hypot(line.x - releasedLine.x, line.y - releasedLine.y) <= parameters.releasedLineToleranceMeters;

    if (situation.stopReason !== 'yield' || !situation.stopBlockersWaiting || !sameLine) {
      releasedLine = null;

      return false;
    }

    return true;
  };

  const trackStall = (vehicle: IVehicleState, situation: ITrafficSituation | null, cause: GovernorHoldCause | null): void => {
    const now = clock?.();

    const stopDistanceMeters = situation?.stopDistanceMeters ?? null;

    if (now === undefined || cause !== 'yield' || vehicle.speed >= parameters.stalledSpeedMps || stopDistanceMeters === null) {
      stalledSinceSeconds = null;
      blockersStoppedSinceSeconds = null;

      return;
    }

    stalledSinceSeconds ??= now;
    blockersStoppedSinceSeconds = situation?.stopBlockersWaiting === true ? (blockersStoppedSinceSeconds ?? now) : null;
    const blockersSettled = blockersStoppedSinceSeconds !== null && now - blockersStoppedSinceSeconds >= parameters.blockersStoppedSeconds;

    if (now - stalledSinceSeconds >= parameters.deadlockReleaseSeconds && blockersSettled) {
      releasedLine = linePoint(vehicle, stopDistanceMeters);
      stalledSinceSeconds = null;
      blockersStoppedSinceSeconds = null;
      deadlockReleases += 1;
    }
  };

  const limitFor = (vehicle: IVehicleState, situation: ITrafficSituation, vehicleParameters: IVehicleParameters): ILimit | null => {
    const limits: ILimit[] = [];
    const stop = situation.stopReason && situation.stopDistanceMeters !== null ? situation.stopReason : null;

    if (!stop) {
      releasedLine = null;
    }

    if (stop && situation.stopDistanceMeters !== null && !isReleased(vehicle, situation, situation.stopDistanceMeters)) {
      const gap = situation.stopDistanceMeters - parameters.frontReachMeters - parameters.stopMarginMeters;
      const mustStop = stop === 'yellow' ? shouldStopForYellow(vehicle.speed, gap, situation.stopDistanceMeters) : true;

      if (mustStop && gap > -parameters.committedPastLineMeters - parameters.stopMarginMeters) {
        limits.push({ cause: stop, accelerationMps2: stopAcceleration(vehicle.speed, gap, vehicleParameters) });
      }
    }

    if (stop !== 'yellow') {
      yellowDecision = null;
    }

    if (situation.lead) {
      limits.push({ cause: 'lead', accelerationMps2: followAcceleration(vehicle.speed, situation.lead) });
    }

    if (situation.boxHold) {
      const gap = situation.boxHold.distanceMeters - parameters.frontReachMeters - parameters.stopMarginMeters;

      if (gap > -parameters.committedPastLineMeters - parameters.stopMarginMeters) {
        limits.push({ cause: situation.boxHold.cause, accelerationMps2: stopAcceleration(vehicle.speed, gap, vehicleParameters) });
      }
    }

    return limits.reduce<ILimit | null>((lowest, limit) => (!lowest || limit.accelerationMps2 < lowest.accelerationMps2 ? limit : lowest), null);
  };

  const shouldStopForYellow = (speed: number, gap: number, stopDistanceMeters: number): boolean => {
    if (yellowDecision && Math.abs(yellowDecision.stopDistanceMeters - stopDistanceMeters) < 20) {
      yellowDecision.stopDistanceMeters = stopDistanceMeters;

      return yellowDecision.stop;
    }

    const stop =
      gap <= 0 ? speed < 1 : (speed * speed) / (2 * gap) <= parameters.yellowStopDecelerationMps2 || gap / Math.max(speed, 0.1) > parameters.yellowGoSeconds;
    yellowDecision = { stopDistanceMeters, stop };

    return stop;
  };

  const stopAcceleration = (speed: number, gap: number, vehicleParameters: IVehicleParameters): number => {
    if (gap <= 0.05) {
      return -vehicleParameters.maxBrakeDeceleration;
    }

    const required = (speed * speed) / (2 * gap);

    if (required >= parameters.comfortableDecelerationMps2) {
      return -Math.min(required, vehicleParameters.maxBrakeDeceleration);
    }

    const approachSpeed = Math.sqrt(2 * parameters.comfortableDecelerationMps2 * gap);

    return (approachSpeed - speed) / parameters.approachResponseSeconds;
  };

  const followAcceleration = (speed: number, lead: ITrafficLead): number => {
    const gap = Math.max(0.1, lead.distanceMeters - parameters.leadBodyLengthMeters);
    const closing = speed - lead.speedMps;
    const brakingTerm = (speed * closing) / (2 * Math.sqrt(parameters.comfortableAccelerationMps2 * parameters.comfortableDecelerationMps2));
    const desiredGap = parameters.minimumGapMeters + Math.max(0, speed * parameters.timeHeadwaySeconds + brakingTerm);

    return parameters.comfortableAccelerationMps2 * (1 - (desiredGap / gap) ** 2);
  };

  const policy: ControlPolicy = (vehicle, path, profile, tracking, vehicleParameters) => {
    const situation = sense(vehicle, path);

    if (!situation) {
      yellowDecision = null;
      releasedLine = null;
    }

    const limit = situation ? limitFor(vehicle, situation, vehicleParameters) : null;
    const holdingBeforeInner = limit !== null && limit.accelerationMps2 < parameters.holdingAccelerationMps2;
    state = {
      cause: holdingBeforeInner && limit ? limit.cause : null,
      holding: holdingBeforeInner,
      limitMps2: limit?.accelerationMps2 ?? Number.POSITIVE_INFINITY,
      situation,
      deadlockReleases,
    };
    const output = inner(vehicle, path, profile, tracking, vehicleParameters);
    const governed = limit !== null && limit.accelerationMps2 < output.command.acceleration;
    const holding = limit !== null && (governed || limit.accelerationMps2 < parameters.holdingAccelerationMps2);
    trackStall(vehicle, situation, holding && limit ? limit.cause : null);
    state = {
      cause: holding && limit ? limit.cause : null,
      holding,
      limitMps2: limit?.accelerationMps2 ?? Number.POSITIVE_INFINITY,
      situation,
      deadlockReleases,
    };

    if (!governed || !limit) {
      return output;
    }

    return {
      ...output,
      command: {
        steeringAngle: output.command.steeringAngle,
        acceleration: Math.max(-vehicleParameters.maxBrakeDeceleration, limit.accelerationMps2),
      },
    };
  };

  return {
    policy,
    isIntentionalStop: (): boolean => state.holding,
    getState: (): ITrafficGovernorState => ({ ...state }),
  };
}
