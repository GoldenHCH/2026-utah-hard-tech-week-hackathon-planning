import { buildTripLanePath } from '../../src/autonomy/path';
import { planTrip } from '../../src/autonomy/planner';
import { RideDriver } from '../../src/autonomy/ride';
import type { IRideDecision, RideState } from '../../src/autonomy/ride';
import { defaultVehicleParameters } from '../../src/autonomy/types';
import type { IEdgeLanePlan, IPoint, IRoadGraph, IRoadLocation } from '../../src/autonomy/types';
import type { IControlPolicyDescriptor, ISafeguardedPolicy } from '../../src/autonomy/learned/types';
import { auditLaneDiscipline } from '../lane-audit';
import type { ILaneAudit } from '../lane-audit';
import type { IDrivingRoute, ISlcMap } from './driving-routes';

export interface IRunMetrics {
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

export interface IDrivenRide {
  metrics: IRunMetrics;
  decision: IRideDecision;
  positions: IPoint[];
  actualReturnAtSeconds: number | null;
}

export const tickSeconds = 0.02;
export const windowOpensAtSeconds = 9 * 3600;
export const windowClosesAtSeconds = 17 * 3600;
export const defaultRequestClockSeconds = 13.5 * 3600;
export const returnBufferSeconds = 300;
export const rideLimitSeconds = 20 * 60;

const idleStepSeconds = 1;
const boardingWaitSeconds = 20;
const steeringDeadbandRadians = (0.5 * Math.PI) / 180;
const drivingStates: RideState[] = ['DRIVING_TO_PICKUP', 'DRIVING_TO_DESTINATION', 'RETURNING_TO_OWNER'];
const arrivalStates: RideState[] = ['ARRIVED_AT_PICKUP', 'TRIP_COMPLETED', 'PARKED_AT_OWNER'];
const stopPattern = /stopped ([\d.]+) m from target/;

export function driveRide(
  map: ISlcMap,
  route: IDrivingRoute,
  descriptor: IControlPolicyDescriptor,
  safeguard: ISafeguardedPolicy | null,
  requestClockSeconds: number = defaultRequestClockSeconds,
): IDrivenRide {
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

  while (driver.getTimeSeconds() < requestClockSeconds) {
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
  const positions: IPoint[] = [];

  if (!decision.accepted) {
    return { metrics, decision, positions, actualReturnAtSeconds: null };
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
    positions.push({ x: tick.vehicle.x, y: tick.vehicle.y });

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

  return { metrics, decision, positions, actualReturnAtSeconds: actualReturn };
}

export function planRideLanePlans(graph: IRoadGraph, route: Pick<IDrivingRoute, 'home' | 'pickup' | 'destination'>): IEdgeLanePlan[] {
  const stops = [route.home, route.pickup, route.destination, route.home];
  const lanePlans: IEdgeLanePlan[] = [];
  let stoppedAt: IRoadLocation | null = null;

  for (let stopIndex = 0; stopIndex < stops.length - 1; stopIndex++) {
    const from = stops[stopIndex];
    const to = stops[stopIndex + 1];

    if (!from || !to) {
      continue;
    }

    const trip = planTrip(graph, stoppedAt ?? from, to);

    if (trip.kind !== 'found') {
      continue;
    }

    const legPlans = buildTripLanePath(graph, trip).lanePlans;
    const lastPlan = legPlans[legPlans.length - 1];
    stoppedAt = lastPlan ? { edgeId: lastPlan.edgeId, distanceAlongEdgeMeters: lastPlan.toDistanceMeters } : to;
    lanePlans.push(...legPlans);
  }

  return lanePlans;
}

export function auditRideLanes(graph: IRoadGraph, route: IDrivingRoute, positions: IPoint[]): ILaneAudit {
  return auditLaneDiscipline(graph, planRideLanePlans(graph, route), positions);
}
