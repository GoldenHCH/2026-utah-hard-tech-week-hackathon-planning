import { BufferGeometry, Float32BufferAttribute, Group, LineBasicMaterial, LineSegments } from 'three';
import { CSS2DObject } from 'three/examples/jsm/renderers/CSS2DRenderer.js';
import type { Landmark } from '../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';

const LABEL_HEIGHT = 20;

function createLabelElement(landmark: Landmark): HTMLDivElement {
  const element = document.createElement('div');
  element.className = `landmark-label landmark-label--${landmark.kind}`;
  element.textContent = landmark.label;
  return element;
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
