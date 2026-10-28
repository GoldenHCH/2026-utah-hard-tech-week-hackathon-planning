import { BoxGeometry, Group, Mesh, MeshBasicMaterial, MeshLambertMaterial, RingGeometry } from 'three';
import type { CarState } from '../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';

export const CAR_LENGTH = 4.5;
export const CAR_WIDTH = 1.8;
export const CAR_HEIGHT = 1.5;

const HALO_NAME = 'car-halo';
const BODY_HEIGHT = 0.8;
const BODY_CLEARANCE = 0.15;
const CABIN_HEIGHT = CAR_HEIGHT - BODY_HEIGHT - BODY_CLEARANCE;

export function createCarMesh(): Group {
  const car = new Group();
  car.name = 'car';

  const body = new Mesh(new BoxGeometry(CAR_LENGTH, BODY_HEIGHT, CAR_WIDTH), new MeshLambertMaterial({ color: 0x14b8a6 }));
  body.position.y = BODY_CLEARANCE + BODY_HEIGHT / 2;

  const cabin = new Mesh(
    new BoxGeometry(CAR_LENGTH * 0.52, CABIN_HEIGHT, CAR_WIDTH * 0.9),
    new MeshLambertMaterial({ color: 0x1f2933 }),
  );
  cabin.position.set(-CAR_LENGTH * 0.06, BODY_CLEARANCE + BODY_HEIGHT + CABIN_HEIGHT / 2, 0);

  const halo = new Mesh(
    new RingGeometry(4.2, 5.4, 40),
    new MeshBasicMaterial({ color: 0x2dd4bf, transparent: true, opacity: 0.75, depthWrite: false }),
  );
  halo.rotation.x = -Math.PI / 2;
  halo.position.y = 0.12;
  halo.name = HALO_NAME;

  car.add(body, cabin, halo);
  return car;
}

export function applyCarStateToMesh(car: Group, state: CarState): void {
  car.position.set(sceneXFromWorld(state.x), 0, sceneZFromWorld(state.y));
  car.rotation.y = state.heading;
}

export function setCarHaloVisible(car: Group, visible: boolean): void {
  const halo = car.getObjectByName(HALO_NAME);
  if (halo) {
    halo.visible = visible;
  }
}
