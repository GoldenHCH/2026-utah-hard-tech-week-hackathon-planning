import { Mesh, MeshBasicMaterial, Plane, Raycaster, RingGeometry, Vector2, Vector3 } from 'three';
import type { Camera } from 'three';
import type { WorldNode } from '../simulation/types';
import { sceneXFromWorld, sceneZFromWorld, worldXFromScene, worldYFromScene } from './coordinates';

const MAXIMUM_TAP_MOVEMENT_PIXELS = 6;
const MAXIMUM_TAP_DURATION_MS = 500;

export function findNearestNodeForRendering(nodes: readonly WorldNode[], worldX: number, worldY: number): WorldNode | undefined {
  let nearest: WorldNode | undefined;
  let nearestDistanceSquared = Number.POSITIVE_INFINITY;
  for (const node of nodes) {
    const distanceSquared = (node.x - worldX) ** 2 + (node.y - worldY) ** 2;
    if (distanceSquared < nearestDistanceSquared) {
      nearestDistanceSquared = distanceSquared;
      nearest = node;
    }
  }
  return nearest;
}

export interface NodePickerOptions {
  readonly domElement: HTMLElement;
  readonly getCamera: () => Camera;
  readonly nodes: readonly WorldNode[];
  readonly onPick: (node: WorldNode) => void;
}

export function attachNodePicker(options: NodePickerOptions): void {
  const raycaster = new Raycaster();
  const groundPlane = new Plane(new Vector3(0, 1, 0), 0);
  const pointer = new Vector2();
  const groundHit = new Vector3();
  let pointerDownX = 0;
  let pointerDownY = 0;
  let pointerDownTime = 0;
  let activePointerId: number | null = null;

  options.domElement.addEventListener('pointerdown', (event) => {
    if (!event.isPrimary) {
      activePointerId = null;
      return;
    }
    activePointerId = event.pointerId;
    pointerDownX = event.clientX;
    pointerDownY = event.clientY;
    pointerDownTime = performance.now();
  });

  options.domElement.addEventListener('pointerup', (event) => {
    if (event.pointerId !== activePointerId) {
      return;
    }
    activePointerId = null;
    const movement = Math.hypot(event.clientX - pointerDownX, event.clientY - pointerDownY);
    if (movement > MAXIMUM_TAP_MOVEMENT_PIXELS || performance.now() - pointerDownTime > MAXIMUM_TAP_DURATION_MS) {
      return;
    }
    const rect = options.domElement.getBoundingClientRect();
    pointer.set(((event.clientX - rect.left) / rect.width) * 2 - 1, -((event.clientY - rect.top) / rect.height) * 2 + 1);
    raycaster.setFromCamera(pointer, options.getCamera());
    if (!raycaster.ray.intersectPlane(groundPlane, groundHit)) {
      return;
    }
    const nearest = findNearestNodeForRendering(options.nodes, worldXFromScene(groundHit.x), worldYFromScene(groundHit.z));
    if (nearest) {
      options.onPick(nearest);
    }
  });
}

export function createPickMarker(): Mesh {
  const marker = new Mesh(
    new RingGeometry(3, 4.5, 32),
    new MeshBasicMaterial({ color: 0xff2bd6, transparent: true, depthTest: false }),
  );
  marker.rotation.x = -Math.PI / 2;
  marker.renderOrder = 12;
  marker.visible = false;
  marker.name = 'pick-marker';
  return marker;
}

export function placePickMarker(marker: Mesh, node: WorldNode): void {
  marker.position.set(sceneXFromWorld(node.x), 1.3, sceneZFromWorld(node.y));
  marker.visible = true;
}
