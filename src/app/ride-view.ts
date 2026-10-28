import type { IRideDecision, ITimelineEntry, RideState } from '../autonomy/ride';
import type { IRoadLocation } from '../autonomy/types';
import type { IDemoSummary } from '../integration/demo-scenario';
import type { IRideSnapshot } from '../integration/ride-simulation';
import type { Point } from '../simulation/types';
import { formatClock, formatDuration } from '../ui/ride-panel-model';
import type { RideDecisionView, RidePanelModel, RidePhase, RideStep, SummaryRow } from '../ui/ride-panel-model';

export interface IRideStop {
  location: IRoadLocation;
  point: Point;
  label: string;
}

export interface IRideViewInput {
  snapshot: IRideSnapshot;
  pickup: IRideStop | null;
  dropoff: IRideStop | null;
  showDecision: boolean;
  busyMessage: string | null;
  chaseCameraAuto: boolean;
  demoRunning: boolean;
  demoNarration: string;
  demoSummary: IDemoSummary | null;
}

type StepKey = 'requested' | 'to-pickup' | 'boarding' | 'to-destination' | 'completed' | 'returning' | 'parked';

const rideSteps: readonly { key: StepKey; label: string }[] = [
  { key: 'requested', label: 'Requested' },
  { key: 'to-pickup', label: 'To pickup' },
  { key: 'boarding', label: 'Boarding' },
  { key: 'to-destination', label: 'To destination' },
  { key: 'completed', label: 'Completed' },
  { key: 'returning', label: 'Returning home' },
  { key: 'parked', label: 'Parked' },
];

const stepKeyByState: Record<RideState, StepKey | null> = {
  OWNER_WINDOW_OPEN: null,
  RIDE_REQUESTED: 'requested',
  DECLINED: null,
  DRIVING_TO_PICKUP: 'to-pickup',
  ARRIVED_AT_PICKUP: 'boarding',
  PASSENGER_ONBOARD: 'boarding',
  DRIVING_TO_DESTINATION: 'to-destination',
  TRIP_COMPLETED: 'completed',
  RETURNING_TO_OWNER: 'returning',
  PARKED_AT_OWNER: 'parked',
};

const idleHint = 'Tap a road to set your pickup';
const readyHint = 'Press Request ride to ask the car.';
const metersPerKilometer = 1000;

export function buildRidePanelModel(input: IRideViewInput): RidePanelModel {
  const { snapshot } = input;
  const decision = input.showDecision ? snapshot.decision : null;
  const isDeclined = decision !== null && !decision.accepted;
  const phase = describePhase(input, decision);

  return {
    phase,
    hint: phase === 'idle' ? idleHint : phase === 'ready' ? readyHint : null,
    busyMessage: input.busyMessage,
    pickupLabel: input.pickup?.label ?? null,
    dropoffLabel: input.dropoff?.label ?? null,
    canRequest: input.pickup !== null && input.dropoff !== null && snapshot.canRequest && !input.demoRunning,
    canReset: true,
    canAdvanceClock: snapshot.canAdvanceClock && !input.demoRunning,
    isDriving: snapshot.isDriving,
    decision: decision ? describeDecision(decision) : null,
    steps: isDeclined ? declinedSteps(snapshot.timeline, decision) : buildSteps(snapshot, decision !== null),
    window: {
      ...snapshot.window,
      predictedReturnAtSeconds: decision?.predictedReturnAtSeconds ?? null,
      actualReturnAtSeconds: isDeclined ? null : snapshot.window.actualReturnAtSeconds,
    },
    timeScale: snapshot.telemetry.timeScale,
    chaseCameraAuto: input.chaseCameraAuto,
    demo: { running: input.demoRunning, narration: input.demoRunning ? input.demoNarration : null },
    summary: input.demoSummary ? describeDemoSummary(input.demoSummary) : describeLastRide(snapshot, decision),
  };
}

function describePhase(input: IRideViewInput, decision: IRideDecision | null): RidePhase {
  if (decision === null) {
    if (input.pickup === null) {
      return 'idle';
    }

    return input.dropoff === null ? 'picking-dropoff' : 'ready';
  }

  if (!decision.accepted) {
    return 'declined';
  }

  switch (input.snapshot.state) {
    case 'RIDE_REQUESTED':
      return 'requested';
    case 'DRIVING_TO_PICKUP':
      return 'to-pickup';
    case 'ARRIVED_AT_PICKUP':
    case 'PASSENGER_ONBOARD':
      return 'boarding';
    case 'DRIVING_TO_DESTINATION':
      return 'to-destination';
    case 'TRIP_COMPLETED':
      return 'completed';
    case 'RETURNING_TO_OWNER':
      return 'returning';
    case 'PARKED_AT_OWNER':
      return 'parked';
    case 'DECLINED':
      return 'declined';
    case 'OWNER_WINDOW_OPEN':
      return 'ready';
  }
}

function describeDecision(decision: IRideDecision): RideDecisionView {
  if (!decision.accepted || decision.legs === null || decision.predictedReturnAtSeconds === null) {
    return {
      accepted: false,
      headline: 'Declined',
      detail: capitalize(decision.reason),
      toPickupSeconds: null,
      toDestinationSeconds: null,
      toOwnerSeconds: null,
    };
  }

  const spareSeconds = decision.latestSafeReturnAtSeconds - decision.predictedReturnAtSeconds;
  const { legs } = decision;

  return {
    accepted: true,
    headline: `Accepted — back ${formatDuration(spareSeconds)} before you need the car`,
    detail: `Predicted ${formatDuration(legs.toPickupSeconds)} to pickup, ${formatDuration(legs.toDestinationSeconds)} trip, ${formatDuration(legs.toOwnerSeconds)} home. Home by ${formatClock(decision.predictedReturnAtSeconds)}.`,
    toPickupSeconds: legs.toPickupSeconds,
    toDestinationSeconds: legs.toDestinationSeconds,
    toOwnerSeconds: legs.toOwnerSeconds,
  };
}

function currentRideEntries(timeline: readonly ITimelineEntry[]): readonly ITimelineEntry[] {
  for (let index = timeline.length - 1; index >= 0; index--) {
    if (timeline[index]?.state === 'RIDE_REQUESTED') {
      return timeline.slice(index);
    }
  }

  return [];
}

function buildSteps(snapshot: IRideSnapshot, hasRequest: boolean): RideStep[] {
  const entries = hasRequest ? currentRideEntries(snapshot.timeline) : [];
  const activeKey = hasRequest ? stepKeyByState[snapshot.state] : null;

  return rideSteps.map(({ key, label }) => {
    const entry = entries.find((candidate) => stepKeyByState[candidate.state] === key);
    const isActive = key === activeKey && key !== 'parked';

    return {
      key,
      label,
      status: isActive ? 'active' : entry ? 'done' : 'pending',
      atSeconds: entry?.atSeconds ?? null,
    };
  });
}

function declinedSteps(timeline: readonly ITimelineEntry[], decision: IRideDecision): RideStep[] {
  const entries = currentRideEntries(timeline);
  const declinedEntry = entries.find((entry) => entry.state === 'DECLINED');

  return [
    { key: 'requested', label: 'Requested', status: 'done', atSeconds: entries[0]?.atSeconds ?? decision.decidedAtSeconds },
    { key: 'declined', label: 'Declined', status: 'declined', atSeconds: declinedEntry?.atSeconds ?? decision.decidedAtSeconds },
  ];
}

function describeLastRide(snapshot: IRideSnapshot, decision: IRideDecision | null): RidePanelModel['summary'] {
  const actualReturnAtSeconds = snapshot.window.actualReturnAtSeconds;

  if (
    decision === null ||
    !decision.accepted ||
    decision.predictedReturnAtSeconds === null ||
    snapshot.state !== 'PARKED_AT_OWNER' ||
    actualReturnAtSeconds === null ||
    actualReturnAtSeconds < decision.decidedAtSeconds
  ) {
    return null;
  }

  const { telemetry } = snapshot;

  return {
    title: 'Last ride',
    rows: [
      { label: 'Route length', value: formatKilometers(telemetry.routeLengthMeters) },
      { label: 'Trip time', value: formatDuration(actualReturnAtSeconds - decision.decidedAtSeconds) },
      { label: 'Cross-track mean / max', value: formatCrossTrack(telemetry.crossTrackMeanMeters, telemetry.crossTrackMaxMeters) },
      { label: 'Predicted return', value: formatClock(decision.predictedReturnAtSeconds) },
      { label: 'Actual return', value: formatClock(actualReturnAtSeconds) },
      { label: 'Spare before owner', value: formatDuration(decision.latestSafeReturnAtSeconds - actualReturnAtSeconds) },
    ],
  };
}

function describeDemoSummary(summary: IDemoSummary): RidePanelModel['summary'] {
  const { firstRide, secondRide } = summary;
  const rows: SummaryRow[] = [
    { label: 'Ride 1', value: firstRide.decision.accepted ? 'Accepted' : 'Declined' },
    { label: 'Route length', value: formatKilometers(firstRide.routeLengthMeters) },
    { label: 'Trip time', value: formatDuration(firstRide.tripSeconds) },
    { label: 'Cross-track mean / max', value: formatCrossTrack(firstRide.crossTrackMeanMeters, firstRide.crossTrackMaxMeters) },
    { label: 'Predicted return', value: formatClock(firstRide.predictedReturnAtSeconds) },
    { label: 'Actual return', value: formatClock(firstRide.actualReturnAtSeconds) },
    { label: 'Ride 2', value: secondRide.decision.accepted ? 'Accepted' : 'Declined' },
    { label: 'Reason', value: capitalize(secondRide.decision.reason) },
    { label: 'Parked with spare', value: formatDuration(summary.parkedWithSpareSeconds) },
  ];

  return { title: 'Demo summary', rows };
}

function formatKilometers(meters: number): string {
  return `${(meters / metersPerKilometer).toFixed(2)} km`;
}

function formatCrossTrack(meanMeters: number, maxMeters: number): string {
  return `${meanMeters.toFixed(2)} / ${maxMeters.toFixed(2)} m`;
}

function capitalize(text: string): string {
  return text.length === 0 ? text : `${text[0]?.toUpperCase() ?? ''}${text.slice(1)}`;
}
