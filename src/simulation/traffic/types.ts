export interface TrafficSystemOptions {
  seed: number;
  vehicleCount: number;
  cycleSeconds?: number;
  yellowSeconds?: number;
}

export interface ExternalVehicle {
  id: string;
  x: number;
  y: number;
  heading: number;
  speed: number;
  length: number;
  width: number;
  centreAheadMeters?: number;
  routePlacement?: ExternalRoutePlacement;
}

export interface VehicleBody {
  centreAheadMeters: number;
  lengthMeters: number;
  widthMeters: number;
}

export interface DrivenPath {
  x: number;
  y: number;
  heading: number;
  pointX: ArrayLike<number>;
  pointY: ArrayLike<number>;
  pointHeading: ArrayLike<number>;
  pointDistance: ArrayLike<number>;
  startIndex: number;
  endIndex: number;
  startDistance: number;
}

export interface ExternalRoutePlacement {
  edgeId: number;
  distanceAlongEdge: number;
  laneOffsetMeters: number;
}

export interface NetworkPlacement {
  edgeId: number;
  distanceAlongEdge: number;
  laneOffsetMeters: number;
}

export interface NpcVehicleState {
  id: number;
  x: number;
  y: number;
  heading: number;
  speed: number;
  bodyType: number;
  colorIndex: number;
  edgeId: number;
  laneIndex: number;
  distanceAlongEdge: number;
}

export type SignalPhase = 'red' | 'yellow' | 'green' | 'off';

export type SignalKind = 'signal' | 'stop';

export interface SignalHeadState {
  id: number;
  nodeId: number;
  approachEdgeId: number;
  x: number;
  y: number;
  heading: number;
  phase: SignalPhase;
  kind: SignalKind;
}

export type StopReason = 'red' | 'yellow' | 'stop-sign' | 'yield';

/**
 * Distances along the route of edge ids, measured from the querying vehicle's rear axle.
 * stopLineDistance runs to the stop line, which is where the front bumper must stop (subtract ~3.5 m for the rear axle).
 * At a cleared stop sign, on a permissive turn, or on a priority road with a conflicting vehicle in or approaching the box, stopReason is 'yield' with the stop line distance.
 * leadVehicle is the first vehicle whose body comes within the obstacle margin of the querying body swept along drivenPath (or, without one, along the route's lane centres and junction movements).
 * leadVehicle.distance minus 4.5 m is how far the querying vehicle can travel along that path before the margin is reached, so for a lead straight ahead it is rear axle to the lead's rear-axle equivalent; speed is projected onto the path.
 */
export interface LookAheadQuery {
  edgeIds: readonly number[];
  edgeId: number;
  distanceAlongEdge: number;
  laneOffsetMeters: number;
  horizonMeters: number;
  plannedLanes?: readonly (readonly PlannedLaneSample[])[];
  routeEndDistance?: number;
  drivenPath?: DrivenPath;
  body?: VehicleBody;
}

export interface ObstacleQuery {
  drivenPath: DrivenPath;
  body: VehicleBody;
  horizonMeters: number;
}

export interface JunctionAhead {
  nodeId: number;
  distanceMeters: number;
  clear: boolean;
}

export interface PlannedLaneSample {
  distanceAlongEdge: number;
  offsetMeters: number;
}

export interface LookAheadLead {
  distance: number;
  speed: number;
}

export interface LookAheadResult {
  stopLineDistance: number | null;
  stopReason: StopReason | null;
  leadVehicle: LookAheadLead | null;
  boxHoldDistance: number | null;
  boxHoldReason: BoxHoldReason | null;
  stopBlockersWaiting: boolean;
}

export type BoxHoldReason = 'lead' | 'red';

export interface TrafficMetrics {
  stuckRespawnCount: number;
  deadEndRespawnCount: number;
  redLightEntryCount: number;
  emergencyBrakeCount: number;
  externalDeadlockRespawnCount: number;
  narrowRoadHoldCount: number;
  redLineBlockRespawnCount: number;
}

export interface CrossingZoneEntry {
  edgeId: number;
  road: number;
  enterDistance: number;
  exitDistance: number;
}

export interface CrossingZone {
  x: number;
  y: number;
  entries: readonly CrossingZoneEntry[];
}
