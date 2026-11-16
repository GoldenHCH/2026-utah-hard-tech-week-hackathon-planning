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

export interface LookAheadQuery {
  edgeIds: readonly number[];
  edgeId: number;
  distanceAlongEdge: number;
  laneOffsetMeters: number;
  horizonMeters: number;
}

export interface LookAheadLead {
  distance: number;
  speed: number;
}

export interface LookAheadResult {
  stopLineDistance: number | null;
  stopReason: StopReason | null;
  leadVehicle: LookAheadLead | null;
}

export interface TrafficMetrics {
  stuckRespawnCount: number;
  redLightEntryCount: number;
  sameLaneOverlapCount: number;
}
