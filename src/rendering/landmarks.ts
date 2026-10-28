import { BufferGeometry, Float32BufferAttribute, Group, LineBasicMaterial, LineSegments } from 'three';
import { CSS2DObject } from 'three/examples/jsm/renderers/CSS2DRenderer.js';
import type { Landmark } from '../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';

const LABEL_HEIGHT = 20;
const LABEL_VIEWPORT_MARGIN = 8;
const LABEL_TOOLBAR_GAP = 6;
const LABEL_STACK_GAP = 4;
const PHONE_MAX_WIDTH = 820;

function createLabelElement(landmark: Landmark): HTMLDivElement {
  const anchor = document.createElement('div');
  anchor.className = 'landmark-label-anchor';
  const pill = document.createElement('div');
  pill.className = `landmark-label landmark-label--${landmark.kind}`;
  pill.textContent = landmark.label;
  anchor.append(pill);
  return anchor;
}

function clampBetween(value: number, low: number, high: number): number {
  return Math.min(Math.max(value, Math.min(low, high)), high);
}

export function keepLandmarkLabelsInView(labelLayer: HTMLElement): void {
  const layerRect = labelLayer.getBoundingClientRect();
  const toolbar = document.querySelector<HTMLElement>('.toolbar');
  const toolbarRect = toolbar && toolbar.offsetParent !== null ? toolbar.getBoundingClientRect() : null;
  const isPhone = layerRect.width <= PHONE_MAX_WIDTH;
  const left = layerRect.left + LABEL_VIEWPORT_MARGIN;
  const right = layerRect.right - LABEL_VIEWPORT_MARGIN;
  const top = layerRect.top + LABEL_VIEWPORT_MARGIN;
  const bottom =
    isPhone && toolbarRect ? toolbarRect.top - LABEL_TOOLBAR_GAP : layerRect.bottom - LABEL_VIEWPORT_MARGIN;
  const anchors = labelLayer.querySelectorAll<HTMLElement>('.landmark-label-anchor');
  const shifts: { pill: HTMLElement; transform: string }[] = [];
  const placed: { left: number; right: number; top: number; bottom: number }[] = [];

  for (const anchor of anchors) {
    const pill = anchor.firstElementChild;

    if (!(pill instanceof HTMLElement)) {
      continue;
    }

    const rect = anchor.getBoundingClientRect();
    const inView = rect.right > layerRect.left && rect.left < layerRect.right && rect.bottom > layerRect.top && rect.top < layerRect.bottom;

    if (!inView || anchor.style.display === 'none') {
      shifts.push({ pill, transform: '' });
      continue;
    }

    const shiftX = clampBetween(rect.left, left, right - rect.width) - rect.left;
    let shiftY = clampBetween(rect.top, top, bottom - rect.height) - rect.top;

    for (let pass = 0; pass <= placed.length; pass++) {
      const other = placed.find(
        (candidate) =>
          rect.left + shiftX < candidate.right &&
          rect.right + shiftX > candidate.left &&
          rect.top + shiftY < candidate.bottom &&
          rect.bottom + shiftY > candidate.top,
      );

      if (!other) {
        break;
      }

      const belowShiftY = other.bottom + LABEL_STACK_GAP - rect.top;
      shiftY =
        rect.bottom + belowShiftY <= bottom ? belowShiftY : other.top - LABEL_STACK_GAP - rect.bottom;
    }

    shiftY = clampBetween(rect.top + shiftY, top, bottom - rect.height) - rect.top;

    placed.push({
      left: rect.left + shiftX,
      right: rect.right + shiftX,
      top: rect.top + shiftY,
      bottom: rect.bottom + shiftY,
    });
    shifts.push({ pill, transform: shiftX === 0 && shiftY === 0 ? '' : `translate(${shiftX}px, ${shiftY}px)` });
  }

  for (const { pill, transform } of shifts) {
    if (pill.style.transform !== transform) {
      pill.style.transform = transform;
    }
  }
}

export function createLandmarkLabels(landmarks: readonly Landmark[]): Group {
  const group = new Group();
  group.name = 'landmarks';
  const pinPositions: number[] = [];

  for (const landmark of landmarks) {
    const sceneX = sceneXFromWorld(landmark.x);
    const sceneZ = sceneZFromWorld(landmark.y);
    const label = new CSS2DObject(createLabelElement(landmark));
    label.position.set(sceneX, LABEL_HEIGHT, sceneZ);
    label.center.set(0.5, 1);
    group.add(label);
    pinPositions.push(sceneX, 0.1, sceneZ, sceneX, LABEL_HEIGHT, sceneZ);
  }

  const pinGeometry = new BufferGeometry();
  pinGeometry.setAttribute('position', new Float32BufferAttribute(pinPositions, 3));
  group.add(new LineSegments(pinGeometry, new LineBasicMaterial({ color: 0x111827 })));
  return group;
}
