import type { IDriverStatus } from '../autonomy/learned/types';
import type { WorldData } from '../simulation/types';
import { formatClock } from '../ui/ride-panel-model';
import type { TelemetryView } from '../ui/ride-panel-model';
import { CAMERA_MODE_LABELS } from './cameras';
import type { CameraMode } from './cameras';

const METERS_PER_KILOMETER = 1000;

function requireElement<ElementType extends HTMLElement>(selector: string): ElementType {
  const element = document.querySelector<ElementType>(selector);
  if (!element) {
    throw new Error(`Missing HUD element ${selector} in index.html.`);
  }
  return element;
}

function isCameraMode(value: string | undefined): value is CameraMode {
  return value === 'orbit' || value === 'chase' || value === 'topdown';
}

function formatSignedDegrees(degrees: number): string {
  const rounded = Number(degrees.toFixed(1));
  const sign = rounded > 0 ? '+' : rounded < 0 ? '−' : '';
  return `${sign}${Math.abs(rounded).toFixed(1)}°`;
}

export class Hud {
  readonly sceneRoot = requireElement<HTMLDivElement>('#scene-root');
  readonly ridePanelRoot = requireElement<HTMLElement>('#ride-panel');
  readonly driverControlRoot = requireElement<HTMLElement>('#driver-control');
  private readonly statusOverlay = requireElement<HTMLDivElement>('#status-overlay');
  private readonly viewValue = requireElement<HTMLElement>('#hud-view');
  private readonly npcCountValue = requireElement<HTMLElement>('#hud-npc-count');
  private readonly fpsValue = requireElement<HTMLElement>('#hud-fps');
  private readonly clockValue = requireElement<HTMLElement>('#hud-clock');
  private readonly timeScaleValue = requireElement<HTMLElement>('#hud-time-scale');
  private readonly speedValue = requireElement<HTMLElement>('#hud-speed');
  private readonly steeringValue = requireElement<HTMLElement>('#hud-steering');
  private readonly crossTrackNowValue = requireElement<HTMLElement>('#hud-cross-track-now');
  private readonly crossTrackStatsValue = requireElement<HTMLElement>('#hud-cross-track-stats');
  private readonly driverValue = requireElement<HTMLElement>('#hud-driver');
  private readonly routeLengthValue = requireElement<HTMLElement>('#hud-route-length');
  private readonly worldCountsLine = requireElement<HTMLElement>('#hud-world-counts');
  private readonly graphToggleButton = requireElement<HTMLButtonElement>('#graph-toggle');
  private readonly hudPanel = requireElement<HTMLElement>('#hud-panel');
  private readonly hudToggleButton = requireElement<HTMLButtonElement>('#hud-toggle');
  private readonly hudSummary = requireElement<HTMLElement>('#hud-summary');
  private driverSummary = '';
  private timeScaleSummary = '';
  private readonly cameraModeButtons = [...document.querySelectorAll<HTMLButtonElement>('[data-camera-mode]')];
  private readonly textCache = new Map<HTMLElement, string>();

  constructor() {
    this.hudToggleButton.addEventListener('click', () => {
      const collapsed = this.hudPanel.dataset['collapsed'] !== 'true';
      this.hudPanel.dataset['collapsed'] = String(collapsed);
      this.hudToggleButton.setAttribute('aria-expanded', String(!collapsed));
    });
  }

  showLoading(message: string): void {
    this.statusOverlay.textContent = message;
    this.statusOverlay.dataset['state'] = 'loading';
    this.statusOverlay.hidden = false;
    this.setRidePanelVisible(false);
  }

  showError(title: string, detail: string): void {
    this.statusOverlay.replaceChildren();
    const heading = document.createElement('strong');
    heading.textContent = title;
    const body = document.createElement('p');
    body.textContent = detail;
    this.statusOverlay.append(heading, body);
    this.statusOverlay.dataset['state'] = 'error';
    this.statusOverlay.hidden = false;
    this.setRidePanelVisible(false);
  }

  hideStatus(): void {
    this.statusOverlay.hidden = true;
    this.setRidePanelVisible(true);
  }

  setRidePanelVisible(visible: boolean): void {
    this.ridePanelRoot.hidden = !visible;
  }

  setWorldCounts(world: WorldData): void {
    this.worldCountsLine.textContent = [
      `${world.nodes.length.toLocaleString()} nodes`,
      `${world.edges.length.toLocaleString()} edges`,
      `${world.buildings.length.toLocaleString()} buildings`,
    ].join(' · ');
  }

  setFramesPerSecond(framesPerSecond: number): void {
    this.fpsValue.textContent = String(Math.round(framesPerSecond));
  }

  public setNpcCount(count: number): void {
    this.setText(this.npcCountValue, String(count));
  }

  setTelemetry(telemetry: TelemetryView, clockSecondsOfDay: number): void {
    this.setText(this.clockValue, formatClock(clockSecondsOfDay));
    this.setText(this.timeScaleValue, `${telemetry.timeScale}×`);
    this.timeScaleSummary = `${telemetry.timeScale}×`;
    this.renderSummary();
    this.setText(this.speedValue, `${Math.round(telemetry.speedMph)} mph`);
    this.setText(this.steeringValue, formatSignedDegrees(telemetry.steeringDegrees));
    this.setText(this.crossTrackNowValue, `${telemetry.crossTrackNowMeters.toFixed(2)} m`);
    this.setText(
      this.crossTrackStatsValue,
      `${telemetry.crossTrackMeanMeters.toFixed(2)} / ${telemetry.crossTrackMaxMeters.toFixed(2)} m`,
    );
    this.setText(this.routeLengthValue, `${(telemetry.routeLengthMeters / METERS_PER_KILOMETER).toFixed(2)} km`);
  }

  setDriverStatus(status: IDriverStatus): void {
    const detail = status.kind === 'neural' ? `${status.parameterCount.toLocaleString()} params` : 'pure pursuit';
    this.setText(this.driverValue, `${status.label} · ${detail}`);
    this.driverSummary = status.label;
    this.renderSummary();
  }

  setCameraMode(mode: CameraMode): void {
    this.viewValue.textContent = CAMERA_MODE_LABELS[mode];
    for (const button of this.cameraModeButtons) {
      button.setAttribute('aria-pressed', String(button.dataset['cameraMode'] === mode));
    }
  }

  setGraphVisible(visible: boolean): void {
    this.graphToggleButton.setAttribute('aria-pressed', String(visible));
  }

  onCameraModeRequested(handler: (mode: CameraMode) => void): void {
    for (const button of this.cameraModeButtons) {
      button.addEventListener('click', () => {
        const mode = button.dataset['cameraMode'];
        if (isCameraMode(mode)) {
          handler(mode);
        }
      });
    }
  }

  onGraphToggleRequested(handler: () => void): void {
    this.graphToggleButton.addEventListener('click', handler);
  }

  private renderSummary(): void {
    this.setText(this.hudSummary, `${this.driverSummary} · ${this.timeScaleSummary}`);
  }

  private setText(element: HTMLElement, text: string): void {
    if (this.textCache.get(element) === text) {
      return;
    }
    this.textCache.set(element, text);
    element.textContent = text;
  }
}
