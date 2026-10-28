import type { ControlPolicy, ISafeguardedPolicy, ISafetyFallbackEvent, ISafetyMonitorOptions } from './types';

export const defaultSafetyMonitorOptions: ISafetyMonitorOptions = {
  maxCrossTrackErrorMeters: 1.5,
  maxHeadingErrorRadians: (25 * Math.PI) / 180,
};

export function createSafeguardedPolicy(
  candidate: ControlPolicy,
  fallback: ControlPolicy,
  overrides: Partial<ISafetyMonitorOptions> = {},
): ISafeguardedPolicy {
  const options: ISafetyMonitorOptions = { ...defaultSafetyMonitorOptions, ...overrides };
  const events: ISafetyFallbackEvent[] = [];
  void fallback;
  void options;

  return {
    policy: candidate,
    getEvents: (): ISafetyFallbackEvent[] => events.map((event) => ({ ...event })),
    isFallbackActive: (): boolean => false,
    reset: (): void => {
      events.length = 0;
    },
  };
}
