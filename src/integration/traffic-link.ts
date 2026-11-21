import { laneOffsetAt } from '../autonomy/lanes';
import type { ITrafficSituation } from '../autonomy/traffic-governor';
import type { IEdgeLanePlan, IVehicleState } from '../autonomy/types';
import type { ExternalVehicle, LookAheadResult, PlannedLaneSample, TrafficSystem } from '../simulation/traffic';
import type { Point } from '../simulation/types';
import type { World } from '../simulation/world';

export interface IRouteProjection {
  edgeId: number;
  routeIndex: number;
  distanceAlongEdge: number;
  laneOffsetMeters: number;
  lateralMeters: number;
}

interface IEdgeProjection {
  distance: number;
  offset: number;
  lateral: number;
  length: number;
}

export const robotaxiExternalId = 'robotaxi';
export const robotaxiLengthMeters = 4.5;
export const robotaxiWidthMeters = 1.8;
const lookAheadHorizonMeters = 90;
const candidateEdgeCount = 4;
const onEdgeLateralMeters = 8;
const edgeEndSlackMeters = 0.5;
const maxRouteLateralMeters = 15;
const laneSampleSpacingMeters = 5;

export class RobotaxiTrafficLink {
  private readonly world: World;
  private readonly traffic: TrafficSystem;
  private routeSource: readonly string[] | null = null;
  private routeEdgeIds: number[] = [];
  private plannedLanes: PlannedLaneSample[][] = [];
  private routeEndDistance: number | null = null;
  private planSource: readonly IEdgeLanePlan[] | null = null;
  private routeIndex = 0;
  private lastResult: LookAheadResult | null = null;
  private lastProjection: IRouteProjection | null = null;

  public constructor(world: World, traffic: TrafficSystem) {
    this.world = world;
    this.traffic = traffic;
  }

  public externalVehicle(vehicle: IVehicleState): ExternalVehicle {
    const projection = this.lastProjection;
    const external: ExternalVehicle = {
      id: robotaxiExternalId,
      x: vehicle.x,
      y: vehicle.y,
      heading: vehicle.heading,
      speed: vehicle.speed,
      length: robotaxiLengthMeters,
      width: robotaxiWidthMeters,
    };

    if (projection) {
      external.routePlacement = {
        edgeId: projection.edgeId,
        distanceAlongEdge: projection.distanceAlongEdge,
        laneOffsetMeters: projection.laneOffsetMeters,
      };
    }

    return external;
  }

  public getLastResult(): LookAheadResult | null {
    return this.lastResult;
  }

  public getLastProjection(): IRouteProjection | null {
    return this.lastProjection;
  }

  public sense(vehicle: IVehicleState, route: readonly string[] | null, lanePlans: readonly IEdgeLanePlan[] | null = null): ITrafficSituation | null {
    const projection = route ? this.project(vehicle, route) : null;
    this.updatePlannedOffsets(lanePlans);
    this.lastProjection = projection;
    const placement = projection ?? (route ? this.traffic.locate(vehicle.x, vehicle.y, vehicle.heading) : null);

    if (!placement) {
      this.lastResult = null;

      return null;
    }

    const result = this.traffic.lookAhead({
      edgeIds: projection ? this.routeEdgeIds : [placement.edgeId],
      edgeId: placement.edgeId,
      distanceAlongEdge: placement.distanceAlongEdge,
      laneOffsetMeters: placement.laneOffsetMeters,
      horizonMeters: lookAheadHorizonMeters,
      ...(projection && this.plannedLanes.length === this.routeEdgeIds.length ? { plannedLanes: this.plannedLanes } : {}),
      ...(projection && this.routeEndDistance !== null ? { routeEndDistance: this.routeEndDistance } : {}),
    });
    this.lastResult = result;

    return {
      stopDistanceMeters: result.stopLineDistance,
      stopReason: result.stopReason,
      stopBlockersWaiting: result.stopBlockersWaiting,
      lead: result.leadVehicle ? { distanceMeters: result.leadVehicle.distance, speedMps: result.leadVehicle.speed } : null,
      boxHold:
        result.boxHoldDistance !== null && result.boxHoldReason !== null ? { distanceMeters: result.boxHoldDistance, cause: result.boxHoldReason } : null,
    };
  }

  private updatePlannedOffsets(lanePlans: readonly IEdgeLanePlan[] | null): void {
    if (lanePlans === this.planSource) {
      return;
    }

    this.planSource = lanePlans;
    const matches = lanePlans !== null && lanePlans.length === this.routeEdgeIds.length && lanePlans.every((plan, index) => Number(plan.edgeId) === this.routeEdgeIds[index]);
    this.plannedLanes = matches ? lanePlans.map(sampleLanePlan) : [];
    this.routeEndDistance = matches ? (lanePlans[lanePlans.length - 1]?.toDistanceMeters ?? null) : null;
  }

  public project(vehicle: IVehicleState, route: readonly string[]): IRouteProjection | null {
    if (route !== this.routeSource) {
      this.routeSource = route;
      this.routeEdgeIds = route.map(Number);
      this.routeIndex = 0;
    }

    let best: IRouteProjection | null = null;
    const lastIndex = Math.min(this.routeEdgeIds.length, this.routeIndex + candidateEdgeCount);

    for (let index = this.routeIndex; index < lastIndex; index += 1) {
      const edgeId = this.routeEdgeIds[index];

      if (edgeId === undefined) {
        continue;
      }

      const edge = this.world.edgeById(edgeId);

      const projection = projectOntoPolyline(edge.points, vehicle.x, vehicle.y);
      const candidate: IRouteProjection = {
        edgeId,
        routeIndex: index,
        distanceAlongEdge: projection.distance,
        laneOffsetMeters: projection.offset,
        lateralMeters: projection.lateral,
      };

      if (index === this.routeIndex && projection.lateral < onEdgeLateralMeters && projection.distance < projection.length - edgeEndSlackMeters) {
        best = candidate;
        break;
      }

      if (!best || candidate.lateralMeters < best.lateralMeters) {
        best = candidate;
      }
    }

    if (!best || best.lateralMeters > maxRouteLateralMeters) {
      return null;
    }

    this.routeIndex = best.routeIndex;

    return best;
  }
}

function sampleLanePlan(plan: IEdgeLanePlan): PlannedLaneSample[] {
  const samples: PlannedLaneSample[] = [];
  const span = Math.max(0, plan.toDistanceMeters - plan.fromDistanceMeters);
  const count = Math.max(1, Math.ceil(span / laneSampleSpacingMeters));

  for (let index = 0; index <= count; index += 1) {
    const distanceAlongEdge = plan.fromDistanceMeters + (span * index) / count;
    samples.push({ distanceAlongEdge, offsetMeters: laneOffsetAt(plan, distanceAlongEdge) });
  }

  return samples;
}

function projectOntoPolyline(points: readonly Point[], x: number, y: number): IEdgeProjection {
  let travelled = 0;
  let best: IEdgeProjection = { distance: 0, offset: 0, lateral: Number.POSITIVE_INFINITY, length: 0 };

  for (let index = 1; index < points.length; index += 1) {
    const start = points[index - 1];
    const end = points[index];

    if (!start || !end) {
      continue;
    }

    const segmentX = end[0] - start[0];
    const segmentY = end[1] - start[1];
    const segmentLength = Math.hypot(segmentX, segmentY);

    if (segmentLength < 1e-6) {
      continue;
    }

    const fraction = Math.min(1, Math.max(0, ((x - start[0]) * segmentX + (y - start[1]) * segmentY) / (segmentLength * segmentLength)));
    const closestX = start[0] + segmentX * fraction;
    const closestY = start[1] + segmentY * fraction;
    const lateral = Math.hypot(x - closestX, y - closestY);

    if (lateral < best.lateral) {
      const directionX = segmentX / segmentLength;
      const directionY = segmentY / segmentLength;
      best = {
        distance: travelled + segmentLength * fraction,
        offset: (x - closestX) * directionY - (y - closestY) * directionX,
        lateral,
        length: 0,
      };
    }

    travelled += segmentLength;
  }

  return { ...best, length: travelled };
}
