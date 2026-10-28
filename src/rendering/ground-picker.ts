import { Plane, Raycaster, Vector2, Vector3 } from 'three';
import type { Camera } from 'three';
import type { Point } from '../simulation/types';
import { worldXFromScene, worldYFromScene } from './coordinates';

const MAXIMUM_TAP_MOVEMENT_PIXELS = 5;
const MAXIMUM_TAP_DURATION_MS = 500;

export interface GroundPickerOptions {
  readonly domElement: HTMLElement;
  readonly getCamera: () => Camera;
  readonly onTap: (point: Point) => void;
}

export function attachGroundPicker(options: GroundPickerOptions): void {
  const raycaster = new Raycaster();
  const groundPlane = new Plane(new Vector3(0, 1, 0), 0);
  const pointer = new Vector2();
  const groundHit = new Vector3();
  let pointerDownX = 0;
  let pointerDownY = 0;
  let pointerDownTime = 0;
  let maximumMovement = 0;
  let activePointerId: number | null = null;

  const cancelTap = (): void => {
    activePointerId = null;
  };

  options.domElement.addEventListener('pointerdown', (event) => {
    if (!event.isPrimary || event.button > 0) {
      cancelTap();
      return;
    }
    activePointerId = event.pointerId;
    pointerDownX = event.clientX;
    pointerDownY = event.clientY;
    pointerDownTime = performance.now();
    maximumMovement = 0;
  });

  options.domElement.addEventListener('pointermove', (event) => {
    if (event.pointerId !== activePointerId) {
      return;
    }
    maximumMovement = Math.max(
      maximumMovement,
      Math.hypot(event.clientX - pointerDownX, event.clientY - pointerDownY),
    );
  });

  options.domElement.addEventListener('pointercancel', cancelTap);

  options.domElement.addEventListener('pointerup', (event) => {
    if (event.pointerId !== activePointerId) {
      return;
    }
    activePointerId = null;
    const movement = Math.max(
      maximumMovement,
      Math.hypot(event.clientX - pointerDownX, event.clientY - pointerDownY),
    );
    if (movement >= MAXIMUM_TAP_MOVEMENT_PIXELS || performance.now() - pointerDownTime > MAXIMUM_TAP_DURATION_MS) {
      return;
    }
    const rect = options.domElement.getBoundingClientRect();
    pointer.set(((event.clientX - rect.left) / rect.width) * 2 - 1, -((event.clientY - rect.top) / rect.height) * 2 + 1);
    raycaster.setFromCamera(pointer, options.getCamera());
    if (!raycaster.ray.intersectPlane(groundPlane, groundHit)) {
      return;
    }
    options.onTap([worldXFromScene(groundHit.x), worldYFromScene(groundHit.z)]);
  });
}
