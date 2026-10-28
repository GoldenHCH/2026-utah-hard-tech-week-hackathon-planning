import type { WorldData, WorldNode } from '../simulation/types';
import { CAMERA_MODE_LABELS } from './cameras';
import type { CameraMode } from './cameras';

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

export class Hud {
  readonly sceneRoot = requireElement<HTMLDivElement>('#scene-root');
  private readonly statusOverlay = requireElement<HTMLDivElement>('#status-overlay');
  private readonly viewValue = requireElement<HTMLElement>('#hud-view');
  private readonly fpsValue = requireElement<HTMLElement>('#hud-fps');
  private readonly nodeCountValue = requireElement<HTMLElement>('#hud-nodes');
  private readonly edgeCountValue = requireElement<HTMLElement>('#hud-edges');
  private readonly buildingCountValue = requireElement<HTMLElement>('#hud-buildings');
  private readonly pickReadout = requireElement<HTMLDivElement>('#pick-readout');
  private readonly graphToggleButton = requireElement<HTMLButtonElement>('#graph-toggle');
  private readonly cameraModeButtons = [...document.querySelectorAll<HTMLButtonElement>('[data-camera-mode]')];

  showLoading(message: string): void {
    this.statusOverlay.textContent = message;
    this.statusOverlay.dataset['state'] = 'loading';
    this.statusOverlay.hidden = false;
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
  }

  hideStatus(): void {
    this.statusOverlay.hidden = true;
  }

  setWorldCounts(world: WorldData): void {
    this.nodeCountValue.textContent = world.nodes.length.toLocaleString();
    this.edgeCountValue.textContent = world.edges.length.toLocaleString();
    this.buildingCountValue.textContent = world.buildings.length.toLocaleString();
  }

  setFramesPerSecond(framesPerSecond: number): void {
    this.fpsValue.textContent = String(Math.round(framesPerSecond));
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

  showPickedNode(node: WorldNode): void {
    this.pickReadout.textContent = `Node ${node.id} · (${node.x.toFixed(1)}, ${node.y.toFixed(1)})`;
    this.pickReadout.hidden = false;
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
}
