import { BoxGeometry, Color, DoubleSide, Group, Mesh, MeshBasicMaterial, MeshLambertMaterial, RingGeometry } from 'three';
import type { Material, Object3D } from 'three';
import type { CarState } from '../simulation/types';
import { ROBOTAXI_COLOR_HEX, ROBOTAXI_MODEL_FILE, vehicleModelUrl } from './vehicles/catalog';
import { loadBakedVehicle } from './vehicles/geometry';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';

export const CAR_LENGTH = 4.5;
export const CAR_WIDTH = 1.8;
export const CAR_HEIGHT = 1.5;

const HALO_NAME = 'car-halo';
const PLACEHOLDER_NAME = 'car-placeholder';
const BODY_HEIGHT = 0.8;
const BODY_CLEARANCE = 0.15;
const CABIN_HEIGHT = CAR_HEIGHT - BODY_HEIGHT - BODY_CLEARANCE;
const ROBOTAXI_COLOR = new Color(ROBOTAXI_COLOR_HEX);
const disposedCars = new WeakSet<Group>();

export function createCarMesh(): Group {
  const car = new Group();
  car.name = 'car';

  const body = new Mesh(new BoxGeometry(CAR_LENGTH, BODY_HEIGHT, CAR_WIDTH), new MeshLambertMaterial({ color: ROBOTAXI_COLOR_HEX }));
  body.name = PLACEHOLDER_NAME;
  body.position.y = BODY_CLEARANCE + BODY_HEIGHT / 2;

  const cabin = new Mesh(
    new BoxGeometry(CAR_LENGTH * 0.52, CABIN_HEIGHT, CAR_WIDTH * 0.9),
    new MeshLambertMaterial({ color: 0x1f2933 }),
  );
  cabin.name = PLACEHOLDER_NAME;
  cabin.position.set(-CAR_LENGTH * 0.06, BODY_CLEARANCE + BODY_HEIGHT + CABIN_HEIGHT / 2, 0);

  const halo = new Mesh(
    new RingGeometry(4.2, 5.4, 40),
    new MeshBasicMaterial({ color: 0x2dd4bf, transparent: true, opacity: 0.75, depthWrite: false }),
  );
  halo.rotation.x = -Math.PI / 2;
  halo.position.y = 0.12;
  halo.name = HALO_NAME;

  car.add(body, cabin, halo);
  void mountRobotaxi(car);

  return car;
}

export function applyCarStateToMesh(car: Group, state: CarState): void {
  car.position.set(sceneXFromWorld(state.x), 0, sceneZFromWorld(state.y));
  car.rotation.y = state.heading;
}

export function disposeCarMesh(car: Group): void {
  disposedCars.add(car);
  car.parent?.remove(car);

  for (const child of [...car.children]) {
    car.remove(child);
    disposeMesh(child);
  }
}

export function setCarHaloVisible(car: Group, visible: boolean): void {
  const halo = car.getObjectByName(HALO_NAME);

  if (halo) {
    halo.visible = visible;
  }
}

async function mountRobotaxi(car: Group): Promise<void> {
  try {
    const geometry = await loadBakedVehicle(vehicleModelUrl(ROBOTAXI_MODEL_FILE), {
      targetLength: CAR_LENGTH,
      paintColor: ROBOTAXI_COLOR,
    });

    if (isAbandoned(car)) {
      geometry.dispose();
      return;
    }

    const model = new Mesh(geometry, new MeshLambertMaterial({ vertexColors: true, side: DoubleSide }));
    model.name = 'car-model';
    removePlaceholders(car);
    car.add(model);
  } catch (error) {
    console.error('Robotaxi model failed to load; keeping the placeholder body.', error);
  }
}

function isAbandoned(car: Group): boolean {
  return disposedCars.has(car) || !car.children.some((child) => child.name === PLACEHOLDER_NAME);
}

function removePlaceholders(car: Group): void {
  const placeholders = car.children.filter((child) => child.name === PLACEHOLDER_NAME);

  for (const placeholder of placeholders) {
    car.remove(placeholder);
    disposeMesh(placeholder);
  }
}

function disposeMesh(object: Object3D): void {
  if (!(object instanceof Mesh)) {
    return;
  }

  object.geometry.dispose();
  const materials: Material[] = Array.isArray(object.material) ? object.material : [object.material];

  for (const material of materials) {
    material.dispose();
  }
}
