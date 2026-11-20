import type { SignalHeadState } from '../simulation/traffic';
import type { TrafficLightRenderState } from './vehicles/types';

export function createTrafficLightStates(heads: readonly SignalHeadState[]): TrafficLightRenderState[] {
  return heads.map((head) => ({
    id: head.id,
    x: head.x,
    y: head.y,
    heading: head.heading,
    phase: head.phase,
    ...(head.kind === 'stop' ? { kind: 'stop' as const } : {}),
  }));
}

export function syncTrafficLightStates(
  heads: readonly SignalHeadState[],
  states: TrafficLightRenderState[],
): readonly TrafficLightRenderState[] {
  heads.forEach((head, index) => {
    const state = states[index];

    if (state) {
      state.phase = head.phase;
    }
  });

  return states;
}
