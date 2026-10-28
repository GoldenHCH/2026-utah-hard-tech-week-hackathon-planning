export type RidePhase =
  | 'idle'
  | 'picking-dropoff'
  | 'ready'
  | 'requested'
  | 'declined'
  | 'to-pickup'
  | 'boarding'
  | 'to-destination'
  | 'completed'
  | 'returning'
  | 'parked';

export type StepStatus = 'pending' | 'active' | 'done' | 'declined';

export type TimeScale = 1 | 5 | 20;

export interface RideStep {
  key: string;
  label: string;
  status: StepStatus;
  atSeconds: number | null;
}

export interface RideDecisionView {
  accepted: boolean;
  headline: string;
  detail: string;
  toPickupSeconds: number | null;
  toDestinationSeconds: number | null;
  toOwnerSeconds: number | null;
}

export interface OwnerWindowView {
  opensAtSeconds: number;
  closesAtSeconds: number;
  nowSeconds: number;
  predictedReturnAtSeconds: number | null;
  latestSafeReturnAtSeconds: number;
  actualReturnAtSeconds: number | null;
}

export interface TelemetryView {
  speedMph: number;
  steeringDegrees: number;
  crossTrackNowMeters: number;
  crossTrackMeanMeters: number;
  crossTrackMaxMeters: number;
  routeLengthMeters: number;
  simTimeSeconds: number;
  timeScale: TimeScale;
}

export interface SummaryRow {
  label: string;
  value: string;
}

export interface RidePanelModel {
  phase: RidePhase;
  hint: string | null;
  busyMessage: string | null;
  pickupLabel: string | null;
  dropoffLabel: string | null;
  canRequest: boolean;
  canReset: boolean;
  canAdvanceClock: boolean;
  isDriving: boolean;
  decision: RideDecisionView | null;
  steps: readonly RideStep[];
  window: OwnerWindowView;
  timeScale: TimeScale;
  chaseCameraAuto: boolean;
  demo: { running: boolean; narration: string | null };
  summary: { title: string; rows: readonly SummaryRow[] } | null;
}

export interface RidePanelHandlers {
  onRequestRide(): void;
  onReset(): void;
  onRunDemo(): void;
  onTimeScale(scale: TimeScale): void;
  onAdvanceClock(seconds: number): void;
  onChaseAutoToggle(enabled: boolean): void;
}

const SECONDS_PER_MINUTE = 60;
const SECONDS_PER_HOUR = 3600;
const SECONDS_PER_DAY = 86400;

function splitClock(secondsOfDay: number): { hour12: number; minutes: number; meridiem: 'AM' | 'PM' } {
  const totalMinutes = Math.floor((((secondsOfDay % SECONDS_PER_DAY) + SECONDS_PER_DAY) % SECONDS_PER_DAY) / SECONDS_PER_MINUTE);
  const hour24 = Math.floor(totalMinutes / 60);
  const minutes = totalMinutes % 60;
  const hour12 = hour24 % 12 === 0 ? 12 : hour24 % 12;
  return { hour12, minutes, meridiem: hour24 < 12 ? 'AM' : 'PM' };
}

export function formatClock(secondsOfDay: number): string {
  const { hour12, minutes, meridiem } = splitClock(secondsOfDay);
  return `${hour12}:${String(minutes).padStart(2, '0')} ${meridiem}`;
}

export function formatClockHour(secondsOfDay: number): string {
  const { hour12, minutes, meridiem } = splitClock(secondsOfDay);
  return minutes === 0 ? `${hour12} ${meridiem}` : `${hour12}:${String(minutes).padStart(2, '0')}`;
}

export function formatDuration(seconds: number): string {
  const totalSeconds = Math.max(0, Math.round(seconds));
  if (totalSeconds < SECONDS_PER_MINUTE) {
    return `${totalSeconds} s`;
  }
  if (totalSeconds < SECONDS_PER_HOUR) {
    const minutes = Math.floor(totalSeconds / SECONDS_PER_MINUTE);
    const remainingSeconds = totalSeconds % SECONDS_PER_MINUTE;
    return remainingSeconds === 0 ? `${minutes} min` : `${minutes} min ${remainingSeconds} s`;
  }
  const totalMinutes = Math.round(totalSeconds / SECONDS_PER_MINUTE);
  const hours = Math.floor(totalMinutes / 60);
  const minutes = totalMinutes % 60;
  return `${hours} h ${String(minutes).padStart(2, '0')} min`;
}
