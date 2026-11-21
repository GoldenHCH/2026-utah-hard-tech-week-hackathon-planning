import { computeControl } from './controller';
import { buildTripLanePath, locateOnEdge, poseAtLocation } from './path';
import { planTrip } from './planner';
import { buildSpeedProfile, predictTravelTimeSeconds } from './speed';
import { stepVehicle } from './vehicle';
import { defaultVehicleParameters } from './types';
import type { ControlPolicy } from './learned/types';
import type {
  IDrivablePath,
  IEdgeLanePlan,
  IPose,
  IRoadGraph,
  IRoadLocation,
  ISpeedProfile,
  ITripFound,
  ITrackingState,
  IVehicleParameters,
  IVehicleState,
} from './types';

export type RideState =
  | 'OWNER_WINDOW_OPEN'
  | 'RIDE_REQUESTED'
  | 'DECLINED'
  | 'DRIVING_TO_PICKUP'
  | 'ARRIVED_AT_PICKUP'
  | 'PASSENGER_ONBOARD'
  | 'DRIVING_TO_DESTINATION'
  | 'TRIP_COMPLETED'
  | 'RETURNING_TO_OWNER'
  | 'PARKED_AT_OWNER';

export interface IRideRequest {
  id: string;
  pickup: IRoadLocation;
  destination: IRoadLocation;
}

export interface IRideDriverConfig {
  graph: IRoadGraph;
  ownerHome: IRoadLocation;
  windowOpensAtSeconds: number;
  windowClosesAtSeconds: number;
  boardingWaitSeconds: number;
  returnBufferSeconds: number;
  vehicleParameters: IVehicleParameters;
  controlPolicy: ControlPolicy;
  predictExtraDelaySeconds: (trip: ITripFound, departAtSeconds: number, path: IDrivablePath, profile: ISpeedProfile) => number;
}

export interface ILegPrediction {
  toPickupSeconds: number;
  toDestinationSeconds: number;
  toOwnerSeconds: number;
  extraDelaySeconds: number;
}

export interface IRideDecision {
  requestId: string;
  accepted: boolean;
  reason: string;
  decidedAtSeconds: number;
  predictedReturnAtSeconds: number | null;
  latestSafeReturnAtSeconds: number;
  legs: ILegPrediction | null;
}

export interface ITimelineEntry {
  state: RideState;
  atSeconds: number;
  detail: string;
}

export interface IRideTick {
  state: RideState;
  vehicle: IVehicleState;
  crossTrackErrorMeters: number;
  timeSeconds: number;
}

interface IActiveLeg {
  edgeIds: readonly string[];
  path: IDrivablePath;
  lanePlans: readonly IEdgeLanePlan[];
  profile: ISpeedProfile;
  tracking: ITrackingState;
  destination: IRoadLocation;
  destinationPose: IPose;
  predictedSeconds: number;
  extraDelaySeconds: number;
}

interface IRequestEvaluation {
  decision: IRideDecision;
  pickupLeg: IActiveLeg | null;
}

const arrivalDistanceMeters = 2;
const arrivalSpeedMps = 0.2;
const requestableStates: RideState[] = ['OWNER_WINDOW_OPEN', 'PARKED_AT_OWNER'];

export class RideDriver {
  private readonly config: IRideDriverConfig;
  private timeSeconds: number;
  private state: RideState = 'OWNER_WINDOW_OPEN';
  private vehicle: IVehicleState;
  private currentLocation: IRoadLocation;
  private activeLeg: IActiveLeg | null = null;
  private activeRequest: IRideRequest | null = null;
  private boardingElapsedSeconds = 0;
  private crossTrackErrorMeters = 0;
  private lastDecision: IRideDecision | null = null;
  private actualReturnAtSeconds: number | null = null;
  private readonly timeline: ITimelineEntry[] = [];

  public constructor(config: Partial<IRideDriverConfig> & Pick<IRideDriverConfig, 'graph' | 'ownerHome'>) {
    this.config = {
      windowOpensAtSeconds: 0,
      windowClosesAtSeconds: 4 * 3600,
      boardingWaitSeconds: 30,
      returnBufferSeconds: 300,
      vehicleParameters: defaultVehicleParameters,
      controlPolicy: computeControl,
      predictExtraDelaySeconds: () => 0,
      ...config,
    };
    this.timeSeconds = this.config.windowOpensAtSeconds;
    this.currentLocation = { ...this.config.ownerHome };
    const homePose = poseAtLocation(this.config.graph, this.config.ownerHome);
    this.vehicle = { x: homePose.x, y: homePose.y, heading: homePose.heading, speed: 0, steeringAngle: 0 };
    this.transition('OWNER_WINDOW_OPEN', 'owner idle window opened');
  }

  public getState(): RideState {
    return this.state;
  }

  public getVehicle(): IVehicleState {
    return { ...this.vehicle };
  }

  public getTimeSeconds(): number {
    return this.timeSeconds;
  }

  public getTimeline(): ITimelineEntry[] {
    return this.timeline.map((entry) => ({ ...entry }));
  }

  public getLastDecision(): IRideDecision | null {
    return this.lastDecision;
  }

  public getActualReturnAtSeconds(): number | null {
    return this.actualReturnAtSeconds;
  }

  public getActivePath(): IDrivablePath | null {
    return this.activeLeg?.path ?? null;
  }

  public getActiveRouteEdgeIds(): readonly string[] | null {
    return this.activeLeg?.edgeIds ?? null;
  }

  public getActiveLanePlans(): readonly IEdgeLanePlan[] | null {
    return this.activeLeg?.lanePlans ?? null;
  }

  public requestRide(request: IRideRequest): IRideDecision {
    const latestSafeReturnAtSeconds = this.config.windowClosesAtSeconds - this.config.returnBufferSeconds;

    if (!requestableStates.includes(this.state)) {
      return {
        requestId: request.id,
        accepted: false,
        reason: `vehicle is busy (${this.state})`,
        decidedAtSeconds: this.timeSeconds,
        predictedReturnAtSeconds: null,
        latestSafeReturnAtSeconds,
        legs: null,
      };
    }

    this.activeRequest = request;
    this.activeLeg = null;
    this.boardingElapsedSeconds = 0;
    this.actualReturnAtSeconds = null;
    this.transition('RIDE_REQUESTED', `request ${request.id}`);
    const decision = this.evaluateRequest(request, latestSafeReturnAtSeconds);
    this.lastDecision = decision.decision;

    if (!decision.decision.accepted || !decision.pickupLeg) {
      this.activeRequest = null;
      this.transition('DECLINED', decision.decision.reason);

      return decision.decision;
    }

    this.activeLeg = decision.pickupLeg;
    this.transition('DRIVING_TO_PICKUP', decision.decision.reason);

    return decision.decision;
  }

  public tick(dt: number): IRideTick {
    this.timeSeconds += dt;

    switch (this.state) {
      case 'DRIVING_TO_PICKUP':
        this.driveActiveLeg(dt, 'ARRIVED_AT_PICKUP');
        break;
      case 'DRIVING_TO_DESTINATION':
        this.driveActiveLeg(dt, 'TRIP_COMPLETED');
        break;
      case 'RETURNING_TO_OWNER':
        this.driveActiveLeg(dt, 'PARKED_AT_OWNER');
        break;
      case 'ARRIVED_AT_PICKUP':
        this.holdPosition(dt);
        this.boardingElapsedSeconds += dt;

        if (this.boardingElapsedSeconds >= this.config.boardingWaitSeconds) {
          this.transition('PASSENGER_ONBOARD', `boarded after ${this.boardingElapsedSeconds.toFixed(1)} s`);
        }

        break;
      case 'PASSENGER_ONBOARD':
        this.holdPosition(dt);
        this.startLeg(this.activeRequest?.destination ?? this.config.ownerHome, 'DRIVING_TO_DESTINATION');
        break;
      case 'TRIP_COMPLETED':
      case 'DECLINED':
        this.holdPosition(dt);
        this.startLeg(this.config.ownerHome, 'RETURNING_TO_OWNER');
        break;
      case 'OWNER_WINDOW_OPEN':
      case 'RIDE_REQUESTED':
      case 'PARKED_AT_OWNER':
        this.holdPosition(dt);
        break;
    }

    return {
      state: this.state,
      vehicle: { ...this.vehicle },
      crossTrackErrorMeters: this.crossTrackErrorMeters,
      timeSeconds: this.timeSeconds,
    };
  }

  private evaluateRequest(
    request: IRideRequest,
    latestSafeReturnAtSeconds: number,
  ): IRequestEvaluation {
    const pickupLeg = this.planLeg(this.currentLocation, request.pickup, this.vehicle.speed, this.timeSeconds);
    const destinationLeg =
      typeof pickupLeg === 'string' ? pickupLeg : this.planLeg(request.pickup, request.destination, 0, this.timeSeconds + pickupLeg.predictedSeconds + this.config.boardingWaitSeconds);
    const homeLeg =
      typeof pickupLeg === 'string' || typeof destinationLeg === 'string'
        ? destinationLeg
        : this.planLeg(request.destination, this.config.ownerHome, 0, this.timeSeconds + pickupLeg.predictedSeconds + this.config.boardingWaitSeconds + destinationLeg.predictedSeconds);
    const baseDecision = {
      requestId: request.id,
      decidedAtSeconds: this.timeSeconds,
      latestSafeReturnAtSeconds,
    };

    if (typeof pickupLeg === 'string' || typeof destinationLeg === 'string' || typeof homeLeg === 'string') {
      const reason = [pickupLeg, destinationLeg, homeLeg].find((leg): leg is string => typeof leg === 'string') ?? '';

      return {
        decision: { ...baseDecision, accepted: false, reason, predictedReturnAtSeconds: null, legs: null },
        pickupLeg: null,
      };
    }

    const legs: ILegPrediction = {
      toPickupSeconds: pickupLeg.predictedSeconds,
      toDestinationSeconds: destinationLeg.predictedSeconds,
      toOwnerSeconds: homeLeg.predictedSeconds,
      extraDelaySeconds: pickupLeg.extraDelaySeconds + destinationLeg.extraDelaySeconds + homeLeg.extraDelaySeconds,
    };
    const predictedReturnAtSeconds =
      this.timeSeconds +
      legs.toPickupSeconds +
      this.config.boardingWaitSeconds +
      legs.toDestinationSeconds +
      legs.toOwnerSeconds;

    if (predictedReturnAtSeconds > latestSafeReturnAtSeconds) {
      return {
        decision: {
          ...baseDecision,
          accepted: false,
          reason: this.describeLateReturn(predictedReturnAtSeconds, latestSafeReturnAtSeconds),
          predictedReturnAtSeconds,
          legs,
        },
        pickupLeg: null,
      };
    }

    const minutesSpare = Math.floor((latestSafeReturnAtSeconds - predictedReturnAtSeconds) / 60);

    return {
      decision: {
        ...baseDecision,
        accepted: true,
        reason: `returns with ${minutesSpare} min to spare`,
        predictedReturnAtSeconds,
        legs,
      },
      pickupLeg,
    };
  }

  private describeLateReturn(predictedReturnAtSeconds: number, latestSafeReturnAtSeconds: number): string {
    const secondsPastClose = predictedReturnAtSeconds - this.config.windowClosesAtSeconds;

    if (secondsPastClose > 0) {
      return `would return ${Math.ceil(secondsPastClose / 60)} min late`;
    }

    const bufferMinutes = Math.round(this.config.returnBufferSeconds / 60);
    const minutesIntoBuffer = Math.ceil((predictedReturnAtSeconds - latestSafeReturnAtSeconds) / 60);

    return `would cut into the ${bufferMinutes} min return buffer by ${minutesIntoBuffer} min`;
  }

  private planLeg(from: IRoadLocation, to: IRoadLocation, startSpeedMps: number, departAtSeconds: number): IActiveLeg | string {
    const trip = planTrip(this.config.graph, from, to);

    if (trip.kind === 'unreachable') {
      return `unreachable: ${trip.reason}`;
    }

    const lanePath = buildTripLanePath(this.config.graph, trip);
    const path = lanePath.path;
    const profile = buildSpeedProfile(path, startSpeedMps, { maxSpeedMps: this.config.vehicleParameters.maxSpeed });
    const extraDelaySeconds = this.config.predictExtraDelaySeconds(trip, departAtSeconds, path, profile);

    return {
      edgeIds: trip.edgeIds,
      path,
      lanePlans: lanePath.lanePlans,
      profile,
      tracking: { nearestIndex: 0 },
      destination: to,
      destinationPose: poseAtLocation(this.config.graph, to),
      predictedSeconds: predictTravelTimeSeconds(path, profile) + extraDelaySeconds,
      extraDelaySeconds,
    };
  }

  private startLeg(destination: IRoadLocation, drivingState: RideState): void {
    const leg = this.planLeg(this.currentLocation, destination, this.vehicle.speed, this.timeSeconds);

    if (typeof leg === 'string') {
      this.activeLeg = null;
      this.transition(drivingState, leg);

      return;
    }

    this.activeLeg = leg;
    this.transition(drivingState, `${leg.path.totalLengthMeters.toFixed(0)} m, predicted ${leg.predictedSeconds.toFixed(1)} s`);
  }

  private driveActiveLeg(dt: number, arrivalState: RideState): void {
    const leg = this.activeLeg;

    if (!leg) {
      this.holdPosition(dt);

      return;
    }

    if (this.hasArrived(leg)) {
      this.arrive(leg, arrivalState);

      return;
    }

    const output = this.config.controlPolicy(this.vehicle, leg.path, leg.profile, leg.tracking, this.config.vehicleParameters);
    leg.tracking = output.tracking;
    this.crossTrackErrorMeters = output.crossTrackErrorMeters;
    this.vehicle = stepVehicle(this.vehicle, output.command, this.config.vehicleParameters, dt);

    if (this.hasArrived(leg)) {
      this.arrive(leg, arrivalState);
    }
  }

  private hasArrived(leg: IActiveLeg): boolean {
    const finalPoint = leg.path.points[leg.path.points.length - 1] ?? leg.destinationPose;
    const distanceToFinal = Math.hypot(finalPoint.x - this.vehicle.x, finalPoint.y - this.vehicle.y);

    return distanceToFinal <= arrivalDistanceMeters && this.vehicle.speed < arrivalSpeedMps;
  }

  private arrive(leg: IActiveLeg, arrivalState: RideState): void {
    this.currentLocation = locateOnEdge(this.config.graph, leg.destination.edgeId, this.vehicle);
    this.activeLeg = null;

    if (arrivalState === 'ARRIVED_AT_PICKUP') {
      this.boardingElapsedSeconds = 0;
    }

    if (arrivalState === 'PARKED_AT_OWNER') {
      this.actualReturnAtSeconds = this.timeSeconds;
      this.activeRequest = null;
    }

    this.transition(arrivalState, `stopped ${this.distanceToLocation(leg.destinationPose).toFixed(2)} m from target`);
  }

  private distanceToLocation(pose: IPose): number {
    return Math.hypot(pose.x - this.vehicle.x, pose.y - this.vehicle.y);
  }

  private holdPosition(dt: number): void {
    this.vehicle = stepVehicle(
      this.vehicle,
      { steeringAngle: this.vehicle.steeringAngle, acceleration: -this.config.vehicleParameters.maxBrakeDeceleration },
      this.config.vehicleParameters,
      dt,
    );
  }

  private transition(nextState: RideState, detail: string): void {
    this.state = nextState;
    this.timeline.push({ state: nextState, atSeconds: this.timeSeconds, detail });
  }
}
