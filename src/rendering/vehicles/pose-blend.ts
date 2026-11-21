import type { NpcVehicleRenderState } from './types';

export const NPC_TRAFFIC_STEP_SECONDS = 0.1;

const MAXIMUM_NPC_SPEED_METERS_PER_SECOND = 25;
const SNAP_MARGIN_METERS = 2;
const MINIMUM_SNAPSHOT_INTERVAL_SECONDS = 1e-6;
const FULL_TURN = Math.PI * 2;

export interface NpcPoseBlender {
  blend(vehicles: readonly NpcVehicleRenderState[], stepFraction: number, clockSeconds: number): readonly NpcVehicleRenderState[];
}

export function createNpcPoseBlender(stepSeconds = NPC_TRAFFIC_STEP_SECONDS): NpcPoseBlender {
  let current: readonly NpcVehicleRenderState[] | null = null;
  let currentTime = 0;
  let stepsBetweenSnapshots = 0;
  let generation = 0;
  let previousX = new Float64Array(0);
  let previousY = new Float64Array(0);
  let previousHeading = new Float64Array(0);
  let previousStamp = new Uint32Array(0);
  const pool: NpcVehicleRenderState[] = [];
  const output: NpcVehicleRenderState[] = [];

  const ensureIdCapacity = (id: number): void => {
    if (id < previousStamp.length) {
      return;
    }

    const capacity = Math.max(id + 1, previousStamp.length * 2, 64);
    previousX = growFloats(previousX, capacity);
    previousY = growFloats(previousY, capacity);
    previousHeading = growFloats(previousHeading, capacity);
    const stamps = new Uint32Array(capacity);
    stamps.set(previousStamp);
    previousStamp = stamps;
  };

  const rememberCurrent = (): void => {
    generation += 1;

    if (!current) {
      return;
    }

    for (const vehicle of current) {
      if (!isTrackableId(vehicle.id)) {
        continue;
      }

      ensureIdCapacity(vehicle.id);
      previousX[vehicle.id] = vehicle.x;
      previousY[vehicle.id] = vehicle.y;
      previousHeading[vehicle.id] = vehicle.heading;
      previousStamp[vehicle.id] = generation;
    }
  };

  return {
    blend(vehicles, stepFraction, clockSeconds) {
      const fraction = clampUnit(stepFraction);

      if (vehicles !== current) {
        const snapshotTime = clockSeconds - fraction * stepSeconds;
        const interval = snapshotTime - currentTime;
        stepsBetweenSnapshots = current !== null && interval > MINIMUM_SNAPSHOT_INTERVAL_SECONDS ? Math.max(1, Math.round(interval / stepSeconds)) : 0;
        rememberCurrent();
        current = vehicles;
        currentTime = snapshotTime;
      }

      const blendable = stepsBetweenSnapshots > 0;
      const progress = blendable ? blendProgress(stepsBetweenSnapshots, fraction) : 1;
      const snapDistance = MAXIMUM_NPC_SPEED_METERS_PER_SECOND * stepsBetweenSnapshots * stepSeconds + SNAP_MARGIN_METERS;
      output.length = vehicles.length;

      for (let index = 0; index < vehicles.length; index += 1) {
        const vehicle = vehicles[index];
        const target = pooledState(pool, index);
        output[index] = target;

        if (!vehicle) {
          continue;
        }

        target.id = vehicle.id;
        target.bodyType = vehicle.bodyType;
        target.colorIndex = vehicle.colorIndex;
        target.x = vehicle.x;
        target.y = vehicle.y;
        target.heading = vehicle.heading;

        if (!blendable || progress >= 1 || !isTrackableId(vehicle.id) || previousStamp[vehicle.id] !== generation) {
          continue;
        }

        const fromX = previousX[vehicle.id] ?? vehicle.x;
        const fromY = previousY[vehicle.id] ?? vehicle.y;

        if (Math.hypot(vehicle.x - fromX, vehicle.y - fromY) > snapDistance) {
          continue;
        }

        const fromHeading = previousHeading[vehicle.id] ?? vehicle.heading;
        target.x = fromX + (vehicle.x - fromX) * progress;
        target.y = fromY + (vehicle.y - fromY) * progress;
        target.heading = fromHeading + shortestTurn(fromHeading, vehicle.heading) * progress;
      }

      return output;
    },
  };
}

export function blendProgress(stepsBetweenSnapshots: number, stepFraction: number): number {
  if (stepsBetweenSnapshots < 1) {
    return 1;
  }

  return clampUnit((stepsBetweenSnapshots - 1 + clampUnit(stepFraction)) / stepsBetweenSnapshots);
}

export function shortestTurn(from: number, to: number): number {
  const difference = (to - from) % FULL_TURN;

  if (difference > Math.PI) {
    return difference - FULL_TURN;
  }

  if (difference < -Math.PI) {
    return difference + FULL_TURN;
  }

  return difference;
}

function pooledState(pool: NpcVehicleRenderState[], index: number): NpcVehicleRenderState {
  const existing = pool[index];

  if (existing) {
    return existing;
  }

  const created: NpcVehicleRenderState = { id: 0, x: 0, y: 0, heading: 0, bodyType: 0, colorIndex: 0 };
  pool[index] = created;

  return created;
}

function growFloats(values: Float64Array<ArrayBuffer>, capacity: number): Float64Array<ArrayBuffer> {
  const grown = new Float64Array(capacity);
  grown.set(values);

  return grown;
}

function isTrackableId(id: number): boolean {
  return Number.isInteger(id) && id >= 0 && id < 1_000_000;
}

function clampUnit(value: number): number {
  if (!Number.isFinite(value)) {
    return 1;
  }

  return Math.min(Math.max(value, 0), 1);
}
