export interface NpcVehicleRenderState {
  id: number;
  x: number;
  y: number;
  heading: number;
  bodyType: number;
  colorIndex: number;
}

export type TrafficLightPhase = 'red' | 'yellow' | 'green' | 'off';

export interface TrafficLightRenderState {
  id: number;
  x: number;
  y: number;
  heading: number;
  phase: TrafficLightPhase;
  kind?: 'stop';
}
