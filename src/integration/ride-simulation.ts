import { buildTripPath } from '../autonomy/path';
import { planTrip } from '../autonomy/planner';
import { classicalPolicyDescriptor } from '../autonomy/learned/policy';
import { createSafeguardedPolicy } from '../autonomy/learned/safety';
import type { DriverKind, IControlPolicyDescriptor, IDriverStatus, ISafeguardedPolicy } from '../autonomy/learned/types';
import { RideDriver } from '../autonomy/ride';
import { predictSignalDelaySeconds } from '../autonomy/signal-delay';
import type { ISignalTimingOracle } from '../autonomy/signal-delay';
import { createTrafficGovernor } from '../autonomy/traffic-governor';
import type { ITrafficGovernor, ITrafficGovernorState } from '../autonomy/traffic-governor';
import type { IRideDecision, ITimelineEntry, RideState } from '../autonomy/ride';
import type { IDrivablePath, IRoadGraph, IRoadLocation, ISpeedProfile, ITripFound } from '../autonomy/types';
import { createTrafficSystem } from '../simulation/traffic';
import type { TrafficSystem } from '../simulation/traffic';
import type { CarState, Point } from '../simulation/types';
import type { World } from '../simulation/world';
import { RobotaxiTrafficLink } from './traffic-link';
import { buildRoadGraph, carStateFromVehicle, roadLocationAtNode } from './world-to-road-graph';

export type TimeScale = 1 | 5 | 20;

export interface ITelemetry {
  speedMph: number;
  steeringDegrees: number;
  crossTrackNowMeters: number;
  crossTrackMeanMeters: number;
  crossTrackMaxMeters: number;
  routeLengthMeters: number;
  simTimeSeconds: number;
  timeScale: TimeScale;
}

export interface IOwnerWindow {
  opensAtSeconds: number;
  closesAtSeconds: number;
  nowSeconds: number;
  predictedReturnAtSeconds: number | null;
  latestSafeReturnAtSeconds: number;
  actualReturnAtSeconds: number | null;
}

export interface IRideSnapshot {
  state: RideState;
  car: CarState;
  telemetry: ITelemetry;
  window: IOwnerWindow;
  decision: IRideDecision | null;
  timeline: ITimelineEntry[];
  plannedPath: readonly Point[];
  trail: readonly Point[];
  isDriving: boolean;
  canRequest: boolean;
  canAdvanceClock: boolean;
  home: IRoadLocation;
  driver: IDriverStatus;
}

export interface IRideTrafficOptions {
  seed: number;
  vehicleCount: number;
}

export interface IRideSimulationOptions {
  traffic?: IRideTrafficOptions;
  windowOpensAtSeconds: number;
  windowClosesAtSeconds: number;
  startClockSeconds: number;
  timeScale: TimeScale;
  returnBufferSeconds: number;
  boardingWaitSeconds: number;
}

export const defaultRideSimulationOptions: IRideSimulationOptions = {
  windowOpensAtSeconds: 9 * 3600,
  windowClosesAtSeconds: 17 * 3600,
  startClockSeconds: 13.5 * 3600,
  timeScale: 5,
  returnBufferSeconds: 300,
  boardingWaitSeconds: 20,
};

const physicsStepSeconds = 0.02;
const trafficStepSeconds = 0.1;
const maxRealDeltaSeconds = 2;
const idleClockStepSeconds = 1;
const settleTickLimit = 1000;
const trailSpacingMeters = 1;
const trailPointLimit = 20000;
const homeStandoffMeters = 8;
const unnamedStreetLabel = 'an unnamed street';
const metersPerSecondToMph = 2.2369362920544;
const drivingStates: readonly RideState[] = ['DRIVING_TO_PICKUP', 'DRIVING_TO_DESTINATION', 'RETURNING_TO_OWNER'];
const clockAdvanceStates: readonly RideState[] = ['OWNER_WINDOW_OPEN', 'PARKED_AT_OWNER'];

export class RideSimulation {
  private readonly world: World;
  private readonly graph: IRoadGraph;
  private readonly options: IRideSimulationOptions;
  private readonly home: IRoadLocation;
  private readonly traffic: TrafficSystem | null;
  private readonly trafficLink: RobotaxiTrafficLink | null;
  private trafficAccumulatorSeconds = 0;
  private driver: RideDriver;
  private neuralDescriptor: IControlPolicyDescriptor | null = null;
  private selectedDriverKind: DriverKind = 'classical';
  private activeDescriptor: IControlPolicyDescriptor = classicalPolicyDescriptor;
  private safeguardedPolicy: ISafeguardedPolicy | null = null;
  private governor: ITrafficGovernor | null = null;
  private driverChangePending = false;
  private timeScale: TimeScale;
  private accumulatorSeconds = 0;
  private rideCounter = 0;
  private startedAtSeconds = 0;
  private crossTrackNowMeters = 0;
  private crossTrackSumMeters = 0;
  private crossTrackMaxMeters = 0;
  private crossTrackSampleCount = 0;
  private routeLengthMeters = 0;
  private trail: Point[] = [];
  private plannedPathSource: object | null = null;
  private plannedPath: Point[] = [];

  public constructor(world: World, options: Partial<IRideSimulationOptions> = {}) {
    this.world = world;
    this.graph = buildRoadGraph(world);
    this.options = { ...defaultRideSimulationOptions, ...options };
    this.home = roadLocationAtNode(world, world.landmark('home').nodeId, homeStandoffMeters);
    this.timeScale = this.options.timeScale;
    this.traffic = this.options.traffic ? createTrafficSystem(world, this.options.traffic) : null;
    this.trafficLink = this.traffic ? new RobotaxiTrafficLink(world, this.traffic) : null;
    this.driver = this.createDriver();
    this.restoreStartClock();
  }

  public getWorld(): World {
    return this.world;
  }

  public getGraph(): IRoadGraph {
    return this.graph;
  }

  public getTraffic(): TrafficSystem | null {
    return this.traffic;
  }

  public getTrafficLink(): RobotaxiTrafficLink | null {
    return this.trafficLink;
  }

  public getGovernorState(): ITrafficGovernorState | null {
    if (!drivingStates.includes(this.driver.getState())) {
      return null;
    }

    return this.governor?.getState() ?? null;
  }

  public getTrafficStepFraction(): number {
    return Math.min(Math.max((this.trafficAccumulatorSeconds + this.accumulatorSeconds) / trafficStepSeconds, 0), 1);
  }

  public getTimeScale(): TimeScale {
    return this.timeScale;
  }

  public setTimeScale(scale: TimeScale): void {
    this.timeScale = scale;
  }

  public setNeuralDescriptor(descriptor: IControlPolicyDescriptor | null): void {
    this.neuralDescriptor = descriptor;
    this.selectedDriverKind = descriptor ? 'neural' : 'classical';
    this.applyDriverChoice();
  }

  public setDriverKind(kind: DriverKind): void {
    this.selectedDriverKind = kind === 'neural' && this.neuralDescriptor ? 'neural' : 'classical';

    if (this.selectedDriverKind === this.activeDescriptor.kind) {
      this.driverChangePending = false;

      return;
    }

    this.applyDriverChoice();
  }

  public getSelectedDriverKind(): DriverKind {
    return this.selectedDriverKind;
  }

  public getDriverStatus(): IDriverStatus {
    const events = this.safeguardedPolicy?.getEvents() ?? [];

    return {
      kind: this.activeDescriptor.kind,
      label: this.activeDescriptor.label,
      parameterCount: this.activeDescriptor.parameterCount,
      fallbackCount: events.length,
      lastFallback: events[events.length - 1] ?? null,
      fallbackActive: this.safeguardedPolicy?.isFallbackActive() ?? false,
    };
  }

  public advance(realDeltaSeconds: number): void {
    if (this.driverChangePending && this.canRequest()) {
      this.recreateDriverKeepingClock();
    }

    const cappedRealDelta = Math.min(Math.max(realDeltaSeconds, 0), maxRealDeltaSeconds);
    this.accumulatorSeconds += cappedRealDelta * this.timeScale;

    while (this.accumulatorSeconds >= physicsStepSeconds - 1e-9) {
      this.accumulatorSeconds -= physicsStepSeconds;
      this.stepPhysics(physicsStepSeconds);
    }
  }

  public requestRide(pickup: IRoadLocation, destination: IRoadLocation): IRideDecision {
    this.rideCounter += 1;
    const wasRequestable = this.canRequest();
    const decision = this.driver.requestRide({ id: `ride-${this.rideCounter}`, pickup, destination });

    if (wasRequestable && decision.accepted) {
      this.resetCrossTrack();
      this.resetTrail();
      this.routeLengthMeters = this.measureRouteLength(pickup, destination);
    }

    return decision;
  }

  public advanceClock(seconds: number): void {
    if (!this.canAdvanceClock() || seconds <= 0) {
      return;
    }

    this.fastForwardTo(this.driver.getTimeSeconds() + seconds);
  }

  public reset(): void {
    this.driver = this.createDriver();
    this.traffic?.reset();
    this.trafficAccumulatorSeconds = 0;
    this.accumulatorSeconds = 0;
    this.rideCounter = 0;
    this.routeLengthMeters = 0;
    this.resetCrossTrack();
    this.restoreStartClock();
  }

  public getSnapshot(): IRideSnapshot {
    const state = this.driver.getState();
    const vehicle = this.driver.getVehicle();
    const decision = this.driver.getLastDecision();
    const sampleCount = this.crossTrackSampleCount;

    return {
      state,
      car: carStateFromVehicle(vehicle),
      telemetry: {
        speedMph: vehicle.speed * metersPerSecondToMph,
        steeringDegrees: (vehicle.steeringAngle * 180) / Math.PI,
        crossTrackNowMeters: this.crossTrackNowMeters,
        crossTrackMeanMeters: sampleCount === 0 ? 0 : this.crossTrackSumMeters / sampleCount,
        crossTrackMaxMeters: this.crossTrackMaxMeters,
        routeLengthMeters: this.routeLengthMeters,
        simTimeSeconds: this.driver.getTimeSeconds() - this.startedAtSeconds,
        timeScale: this.timeScale,
      },
      window: {
        opensAtSeconds: this.options.windowOpensAtSeconds,
        closesAtSeconds: this.options.windowClosesAtSeconds,
        nowSeconds: this.driver.getTimeSeconds(),
        predictedReturnAtSeconds: decision?.predictedReturnAtSeconds ?? null,
        latestSafeReturnAtSeconds: this.options.windowClosesAtSeconds - this.options.returnBufferSeconds,
        actualReturnAtSeconds: this.driver.getActualReturnAtSeconds(),
      },
      decision,
      timeline: this.driver.getTimeline(),
      plannedPath: this.readPlannedPath(),
      trail: this.trail,
      isDriving: drivingStates.includes(state),
      canRequest: this.canRequest(),
      canAdvanceClock: this.canAdvanceClock(),
      home: { ...this.home },
      driver: this.getDriverStatus(),
    };
  }

  private applyDriverChoice(): void {
    if (this.canRequest()) {
      this.recreateDriverKeepingClock();
    } else {
      this.driverChangePending = true;
    }
  }

  private recreateDriverKeepingClock(): void {
    const clockSeconds = this.driver.getTimeSeconds();
    this.driver = this.createDriver();
    this.fastForwardTo(clockSeconds);
    this.resetTrail();
  }

  private createDriver(): RideDriver {
    this.driverChangePending = false;
    this.safeguardedPolicy = null;
    this.activeDescriptor = classicalPolicyDescriptor;
    const neural = this.selectedDriverKind === 'neural' ? this.neuralDescriptor : null;

    if (neural) {
      this.activeDescriptor = neural;
      this.safeguardedPolicy = createSafeguardedPolicy(neural.policy, classicalPolicyDescriptor.policy, {
        locateStreetName: (point) => this.world.nearestEdge([point.x, point.y]).edge.name || unnamedStreetLabel,
        isIntentionalStop: () => this.governor?.isIntentionalStop() ?? false,
        onFallback: (event) =>
          console.warn(`Safety fallback: classical controller took over on ${event.streetName} (${event.reason})`),
      });
    }

    const basePolicy = this.safeguardedPolicy?.policy ?? classicalPolicyDescriptor.policy;
    const trafficLink = this.trafficLink;
    const traffic = this.traffic;
    this.governor = trafficLink
      ? createTrafficGovernor(
          basePolicy,
          (vehicle, path) => trafficLink.sense(vehicle, this.driver.getActiveRouteEdgeIds(), this.driver.getActiveLanePlans(), path),
          {},
          () => this.driver.getTimeSeconds(),
        )
      : null;

    return new RideDriver({
      graph: this.graph,
      ownerHome: this.home,
      windowOpensAtSeconds: this.options.windowOpensAtSeconds,
      windowClosesAtSeconds: this.options.windowClosesAtSeconds,
      boardingWaitSeconds: this.options.boardingWaitSeconds,
      returnBufferSeconds: this.options.returnBufferSeconds,
      controlPolicy: this.governor?.policy ?? basePolicy,
      ...(traffic
        ? {
            predictExtraDelaySeconds: (trip: ITripFound, departAtSeconds: number, path: IDrivablePath, profile: ISpeedProfile) =>
              predictSignalDelaySeconds(this.graph, trip, path, profile, this.signalTimingOracle(traffic), departAtSeconds),
          }
        : {}),
    });
  }

  private signalTimingOracle(traffic: TrafficSystem): ISignalTimingOracle {
    const trafficOffsetSeconds = traffic.timeSeconds() + this.trafficAccumulatorSeconds - this.driver.getTimeSeconds();

    return {
      controlAt: (edgeId) => traffic.approachControl(Number(edgeId)),
      secondsUntilGreen: (edgeId, atSeconds) => traffic.secondsUntilGreen(Number(edgeId), atSeconds + trafficOffsetSeconds),
      isPermissiveTurn: (edgeId, nextEdgeId) => traffic.isPermissiveTurn(Number(edgeId), Number(nextEdgeId)),
    };
  }

  private restoreStartClock(): void {
    this.fastForwardTo(this.options.startClockSeconds);
    this.startedAtSeconds = this.driver.getTimeSeconds();
    this.resetTrail();
  }

  private resetTrail(): void {
    const vehicle = this.driver.getVehicle();
    this.trail = [[vehicle.x, vehicle.y]];
  }

  private canRequest(): boolean {
    return clockAdvanceStates.includes(this.driver.getState());
  }

  private canAdvanceClock(): boolean {
    return clockAdvanceStates.includes(this.driver.getState());
  }

  private stepTraffic(dtSeconds: number): void {
    if (!this.traffic || !this.trafficLink) {
      return;
    }

    this.trafficAccumulatorSeconds += dtSeconds;

    if (this.trafficAccumulatorSeconds < trafficStepSeconds - 1e-9) {
      return;
    }

    const stepSeconds = this.trafficAccumulatorSeconds;
    this.trafficAccumulatorSeconds = 0;
    this.traffic.step(stepSeconds, [this.trafficLink.externalVehicle(this.driver.getVehicle())]);
  }

  private stepPhysics(dtSeconds: number): void {
    this.stepTraffic(dtSeconds);
    const wasDriving = drivingStates.includes(this.driver.getState());
    const tick = this.driver.tick(dtSeconds);

    if (wasDriving) {
      this.crossTrackNowMeters = tick.crossTrackErrorMeters;
      this.crossTrackSumMeters += Math.abs(tick.crossTrackErrorMeters);
      this.crossTrackMaxMeters = Math.max(this.crossTrackMaxMeters, Math.abs(tick.crossTrackErrorMeters));
      this.crossTrackSampleCount += 1;
    } else {
      this.crossTrackNowMeters = 0;
    }

    this.sampleTrail(tick.vehicle.x, tick.vehicle.y);
  }

  private sampleTrail(x: number, y: number): void {
    const last = this.trail[this.trail.length - 1];

    if (this.trail.length >= trailPointLimit) {
      return;
    }

    if (!last || Math.hypot(x - last[0], y - last[1]) >= trailSpacingMeters) {
      this.trail.push([x, y]);
    }
  }

  private fastForwardTo(targetSeconds: number): void {
    let settleTicks = 0;

    while (this.driver.getVehicle().speed > 0 && settleTicks < settleTickLimit && this.driver.getTimeSeconds() < targetSeconds) {
      this.driver.tick(Math.min(physicsStepSeconds, targetSeconds - this.driver.getTimeSeconds()));
      settleTicks += 1;
    }

    while (targetSeconds - this.driver.getTimeSeconds() > 1e-9) {
      this.driver.tick(Math.min(idleClockStepSeconds, targetSeconds - this.driver.getTimeSeconds()));
    }
  }

  private resetCrossTrack(): void {
    this.crossTrackNowMeters = 0;
    this.crossTrackSumMeters = 0;
    this.crossTrackMaxMeters = 0;
    this.crossTrackSampleCount = 0;
  }

  private measureRouteLength(pickup: IRoadLocation, destination: IRoadLocation): number {
    const pickupLegLength = this.driver.getActivePath()?.totalLengthMeters ?? 0;
    const destinationLegLength = this.measureLeg(pickup, destination);
    const homeLegLength = this.measureLeg(destination, this.home);

    return pickupLegLength + destinationLegLength + homeLegLength;
  }

  private measureLeg(from: IRoadLocation, to: IRoadLocation): number {
    const trip = planTrip(this.graph, from, to);

    return trip.kind === 'found' ? buildTripPath(this.graph, trip).totalLengthMeters : 0;
  }

  private readPlannedPath(): readonly Point[] {
    const activePath = this.driver.getActivePath();

    if (!activePath) {
      this.plannedPathSource = null;
      this.plannedPath = [];

      return this.plannedPath;
    }

    if (this.plannedPathSource !== activePath) {
      this.plannedPathSource = activePath;
      this.plannedPath = activePath.points.map((point): Point => [point.x, point.y]);
    }

    return this.plannedPath;
  }
}
