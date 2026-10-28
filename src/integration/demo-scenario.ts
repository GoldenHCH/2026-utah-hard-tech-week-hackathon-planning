import type { IRideDecision } from '../autonomy/ride';
import type { IRoadLocation } from '../autonomy/types';
import type { IRideSnapshot, RideSimulation } from './ride-simulation';
import { describeRoadLocation, roadLocationAtNode } from './world-to-road-graph';

export type DemoStep =
  | 'idle'
  | 'first-request'
  | 'first-ride'
  | 'advancing-clock'
  | 'second-request'
  | 'second-declined'
  | 'parking'
  | 'done';

export interface IDemoSummary {
  firstRide: {
    pickup: string;
    destination: string;
    decision: IRideDecision;
    predictedReturnAtSeconds: number;
    actualReturnAtSeconds: number;
    routeLengthMeters: number;
    crossTrackMeanMeters: number;
    crossTrackMaxMeters: number;
    tripSeconds: number;
  };
  secondRide: {
    destination: string;
    decision: IRideDecision;
  };
  parkedWithSpareSeconds: number;
}

type IFirstRideSummary = IDemoSummary['firstRide'];

const holdRealSeconds = 1.5;
const clockJumpLeadSeconds = 180;
const farPointLabel = 'the airport';
const landmarkStandoffMeters = 8;

export class DemoScenario {
  private readonly simulation: RideSimulation;
  private step: DemoStep = 'idle';
  private narration = 'Press start to run the demo.';
  private holdRemainingRealSeconds = 0;
  private holdLastSimSeconds = 0;
  private firstDecision: IRideDecision | null = null;
  private secondDecision: IRideDecision | null = null;
  private firstRideSummary: IFirstRideSummary | null = null;
  private summary: IDemoSummary | null = null;
  private readonly airport: IRoadLocation;
  private readonly venue: IRoadLocation;
  private readonly home: IRoadLocation;

  public constructor(simulation: RideSimulation) {
    this.simulation = simulation;
    const world = simulation.getWorld();
    this.airport = roadLocationAtNode(world, world.landmark('airport').nodeId, landmarkStandoffMeters);
    this.venue = roadLocationAtNode(world, world.landmark('venue').nodeId, landmarkStandoffMeters);
    this.home = simulation.getSnapshot().home;
  }

  public start(): void {
    this.simulation.reset();
    this.secondDecision = null;
    this.firstRideSummary = null;
    this.summary = null;
    this.firstDecision = this.simulation.requestRide(this.airport, this.venue);
    this.step = 'first-request';
    this.narration = this.describeFirstRequest(this.firstDecision);
    this.holdFrom(this.simulation.getSnapshot());

    if (!this.firstDecision.accepted) {
      this.step = 'done';
    }
  }

  public update(): void {
    if (this.step === 'idle' || this.step === 'done') {
      return;
    }

    const snapshot = this.simulation.getSnapshot();

    switch (this.step) {
      case 'first-request':
        if (this.holdElapsed(snapshot)) {
          this.step = 'first-ride';
          this.narration = 'Driving the ride: airport, then the Olympic venue, then back home.';
        }

        break;
      case 'first-ride':
        if (snapshot.state === 'PARKED_AT_OWNER' && snapshot.window.actualReturnAtSeconds !== null) {
          this.completeFirstRide(snapshot);
        }

        break;
      case 'advancing-clock':
        if (this.holdElapsed(snapshot)) {
          this.requestSecondRide();
        }

        break;
      case 'second-request':
        if (this.holdElapsed(snapshot)) {
          this.step = 'second-declined';
          this.narration = this.describeSecondDecision();
          this.holdFrom(snapshot);
        }

        break;
      case 'second-declined':
        if (this.holdElapsed(snapshot)) {
          this.step = 'parking';
          this.narration = 'The car stays on the owner schedule and parks at home.';
        }

        break;
      case 'parking':
        if (snapshot.state === 'PARKED_AT_OWNER' && snapshot.window.actualReturnAtSeconds !== null) {
          this.finish(snapshot);
        }

        break;
    }
  }

  public getStep(): DemoStep {
    return this.step;
  }

  public getNarration(): string {
    return this.narration;
  }

  public getSummary(): IDemoSummary | null {
    return this.summary;
  }

  public isRunning(): boolean {
    return this.step !== 'idle' && this.step !== 'done';
  }

  public stop(): void {
    this.step = 'idle';
    this.narration = 'Demo stopped.';
  }

  private completeFirstRide(snapshot: IRideSnapshot): void {
    const decision = this.firstDecision;
    const actualReturnAtSeconds = snapshot.window.actualReturnAtSeconds;

    if (!decision || decision.predictedReturnAtSeconds === null || actualReturnAtSeconds === null) {
      return;
    }

    this.firstRideSummary = {
      pickup: this.describeLandmark('airport', this.airport),
      destination: this.describeLandmark('venue', this.venue),
      decision,
      predictedReturnAtSeconds: decision.predictedReturnAtSeconds,
      actualReturnAtSeconds,
      routeLengthMeters: snapshot.telemetry.routeLengthMeters,
      crossTrackMeanMeters: snapshot.telemetry.crossTrackMeanMeters,
      crossTrackMaxMeters: snapshot.telemetry.crossTrackMaxMeters,
      tripSeconds: actualReturnAtSeconds - decision.decidedAtSeconds,
    };

    const jumpSeconds = snapshot.window.latestSafeReturnAtSeconds - clockJumpLeadSeconds - snapshot.window.nowSeconds;
    this.simulation.advanceClock(jumpSeconds);
    this.step = 'advancing-clock';
    this.narration = `Back home ${formatMinutes(decision.latestSafeReturnAtSeconds - actualReturnAtSeconds)} before the owner needs the car. Skipping ahead to ${formatClock(this.simulation.getSnapshot().window.nowSeconds)}.`;
    this.holdFrom(this.simulation.getSnapshot());
  }

  private requestSecondRide(): void {
    this.secondDecision = this.simulation.requestRide(this.home, this.airport);
    this.step = 'second-request';
    this.narration = `Request 2: home → ${farPointLabel}, minutes before the owner needs the car.`;
    this.holdFrom(this.simulation.getSnapshot());
  }

  private finish(snapshot: IRideSnapshot): void {
    const firstRide = this.firstRideSummary;
    const secondDecision = this.secondDecision;
    const actualReturnAtSeconds = snapshot.window.actualReturnAtSeconds;

    if (!firstRide || !secondDecision || actualReturnAtSeconds === null) {
      return;
    }

    this.summary = {
      firstRide,
      secondRide: { destination: this.describeLandmark('airport', this.airport), decision: secondDecision },
      parkedWithSpareSeconds: snapshot.window.latestSafeReturnAtSeconds - actualReturnAtSeconds,
    };
    this.step = 'done';
    this.narration = `Parked at home with ${formatMinutes(this.summary.parkedWithSpareSeconds)} to spare. The owner's time was protected.`;
  }

  private describeFirstRequest(decision: IRideDecision): string {
    if (!decision.accepted) {
      return `Request 1: airport → Olympic venue. Declined, ${decision.reason}.`;
    }

    const spareSeconds = decision.latestSafeReturnAtSeconds - (decision.predictedReturnAtSeconds ?? 0);

    return `Request 1: airport → Olympic venue. Accepted, back with ${formatMinutes(spareSeconds)} to spare.`;
  }

  private describeSecondDecision(): string {
    const decision = this.secondDecision;

    if (!decision) {
      return '';
    }

    return decision.accepted
      ? `Request 2 accepted, ${decision.reason}.`
      : `Request 2 declined: ${decision.reason}. The owner's return time comes first.`;
  }

  private describeLandmark(kind: 'airport' | 'venue', location: IRoadLocation): string {
    const world = this.simulation.getWorld();

    return `${world.landmark(kind).label} (${describeRoadLocation(world, location)})`;
  }

  private holdFrom(snapshot: IRideSnapshot): void {
    this.holdRemainingRealSeconds = holdRealSeconds;
    this.holdLastSimSeconds = snapshot.telemetry.simTimeSeconds;
  }

  private holdElapsed(snapshot: IRideSnapshot): boolean {
    const simDeltaSeconds = snapshot.telemetry.simTimeSeconds - this.holdLastSimSeconds;
    this.holdLastSimSeconds = snapshot.telemetry.simTimeSeconds;
    this.holdRemainingRealSeconds -= simDeltaSeconds / snapshot.telemetry.timeScale;

    return this.holdRemainingRealSeconds <= 0;
  }
}

function formatMinutes(totalSeconds: number): string {
  const totalMinutes = Math.max(0, Math.floor(totalSeconds / 60));
  const hours = Math.floor(totalMinutes / 60);
  const minutes = totalMinutes % 60;

  return hours > 0 ? `${hours} h ${minutes} min` : `${minutes} min`;
}

function formatClock(secondsOfDay: number): string {
  const hours = Math.floor(secondsOfDay / 3600) % 24;
  const minutes = Math.floor((secondsOfDay % 3600) / 60);

  return `${hours}:${String(minutes).padStart(2, '0')}`;
}
