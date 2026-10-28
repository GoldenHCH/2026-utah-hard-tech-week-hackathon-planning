import { Vector3 } from 'three';
import type { WorldBounds } from '../simulation/types';

export function sceneXFromWorld(worldX: number): number {
  return worldX;
}

export function sceneZFromWorld(worldY: number): number {
  return -worldY;
}

export function worldXFromScene(sceneX: number): number {
  return sceneX;
}

export function worldYFromScene(sceneZ: number): number {
  return -sceneZ;
}

export function setSceneVectorFromWorld(target: Vector3, worldX: number, worldY: number, height = 0): Vector3 {
  return target.set(sceneXFromWorld(worldX), height, sceneZFromWorld(worldY));
}

export function worldBoundsCenter(bounds: WorldBounds, target: Vector3): Vector3 {
  return setSceneVectorFromWorld(target, (bounds.minX + bounds.maxX) / 2, (bounds.minY + bounds.maxY) / 2);
}

export function worldBoundsRadius(bounds: WorldBounds): number {
  return Math.hypot(bounds.maxX - bounds.minX, bounds.maxY - bounds.minY) / 2;
}
