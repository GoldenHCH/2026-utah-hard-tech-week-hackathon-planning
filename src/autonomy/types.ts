export interface IPoint {
  x: number;
  y: number;
}

export interface IRoadNode {
  control?: { kind: 'signals' | 'stop' | 'yield' | 'none' };
  id: string;
  x: number;
  y: number;
}

export interface IRoadEdge {
  id: string;
  from: string;
  to: string;
  points: IPoint[];
  lengthMeters: number;
  speedLimitMps: number;
  name: string;
  isOneWay: boolean;
  lanes?: number;
  width?: number;
}

export type LaneTurn = 'left' | 'right' | 'straight' | 'u-turn' | 'end';

export type LaneStrategy = 'turn-lanes' | 'centerline-u-turns' | 'curbside' | 'inner-lanes' | 'legacy';

export interface ILaneKeyframe {
  distanceAlongEdgeMeters: number;
  offsetMeters: number;
  easeFromShare?: number;
  easeToShare?: number;
}

export interface ILaneChangeWindow {
  fromDistanceMeters: number;
  toDistanceMeters: number;
}

export interface IEdgeLanePlan {
  edgeId: string;
  fromDistanceMeters: number;
  toDistanceMeters: number;
  laneOffsetsMeters: number[];
  turn: LaneTurn;
  keyframes: ILaneKeyframe[];
}

export interface IRoadGraph {
  nodes: IRoadNode[];
  edges: IRoadEdge[];
}

export interface IPose {
  x: number;
  y: number;
  heading: number;
}

export interface IRoadLocation {
  edgeId: string;
  distanceAlongEdgeMeters: number;
}

export interface IVehicleState {
  x: number;
  y: number;
  heading: number;
  speed: number;
  steeringAngle: number;
}

export interface IControlCommand {
  steeringAngle: number;
  acceleration: number;
}

export interface IVehicleParameters {
  wheelbaseMeters: number;
  maxSteeringAngle: number;
  maxSteeringRate: number;
  maxAcceleration: number;
  maxBrakeDeceleration: number;
  maxSpeed: number;
}

export const defaultVehicleParameters: IVehicleParameters = {
  wheelbaseMeters: 2.8,
  maxSteeringAngle: (35 * Math.PI) / 180,
  maxSteeringRate: 0.9,
  maxAcceleration: 3,
  maxBrakeDeceleration: 6,
  maxSpeed: 15,
};

export interface IVehicleBody {
  centreAheadMeters: number;
  lengthMeters: number;
  widthMeters: number;
}

export const defaultVehicleBody: IVehicleBody = {
  centreAheadMeters: defaultVehicleParameters.wheelbaseMeters / 2,
  lengthMeters: 4.5,
  widthMeters: 1.8,
};

export interface IPathPoint {
  x: number;
  y: number;
  heading: number;
  curvature: number;
  distanceAlongPath: number;
  speedLimitMps: number;
  isTighterThanVehicle: boolean;
}

export interface IDrivablePath {
  points: IPathPoint[];
  totalLengthMeters: number;
}

export interface ILanePath {
  path: IDrivablePath;
  lanePlans: IEdgeLanePlan[];
  strategy: LaneStrategy;
}

export interface ISpeedProfile {
  distancesMeters: number[];
  targetSpeedsMps: number[];
}

export interface IPathBuildOptions {
  startDistanceMeters: number;
  endDistanceMeters: number;
  laneOffsetMeters: number;
  cornerRadiusMeters: number;
  minTurnRadiusMeters: number;
  maxFilletDeviationMeters: number;
  sampleSpacingMeters: number;
}

export interface ISpeedProfileParameters {
  maxLateralAccelerationMps2: number;
  comfortableAccelerationMps2: number;
  comfortableDecelerationMps2: number;
  tightCornerSpeedMps: number;
  maxSpeedMps: number;
}

export const defaultSpeedProfileParameters: ISpeedProfileParameters = {
  maxLateralAccelerationMps2: 2.5,
  comfortableAccelerationMps2: 1.5,
  comfortableDecelerationMps2: 2,
  tightCornerSpeedMps: 1.5,
  maxSpeedMps: defaultVehicleParameters.maxSpeed,
};

export interface IControllerParameters {
  lookaheadGainSeconds: number;
  minLookaheadMeters: number;
  tightCornerLookaheadMeters: number;
  maxLookaheadMeters: number;
  speedGainPerSecond: number;
  hardStopDistanceMeters: number;
}

export const defaultControllerParameters: IControllerParameters = {
  lookaheadGainSeconds: 0.5,
  minLookaheadMeters: 3,
  tightCornerLookaheadMeters: 2.5,
  maxLookaheadMeters: 12,
  speedGainPerSecond: 1.5,
  hardStopDistanceMeters: 1,
};

export interface ITrackingState {
  nearestIndex: number;
}

export interface IControlOutput {
  command: IControlCommand;
  tracking: ITrackingState;
  crossTrackErrorMeters: number;
  distanceAlongPathMeters: number;
  remainingDistanceMeters: number;
  targetSpeedMps: number;
}

export interface IRouteFound {
  kind: 'found';
  nodeIds: string[];
  edgeIds: string[];
  travelTimeSeconds: number;
}

export interface IRouteUnreachable {
  kind: 'unreachable';
  reason: string;
}

export type RouteResult = IRouteFound | IRouteUnreachable;

export interface IRouteOptions {
  arrivalEdgeId: string;
  departureEdgeId: string;
}

export interface ITripFound {
  kind: 'found';
  edgeIds: string[];
  startDistanceMeters: number;
  endDistanceMeters: number;
  travelTimeSeconds: number;
}

export type TripResult = ITripFound | IRouteUnreachable;
