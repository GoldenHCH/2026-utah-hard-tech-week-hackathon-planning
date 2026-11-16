import { Color, DoubleSide, Group, InstancedMesh, Matrix4, MeshLambertMaterial, Quaternion, Vector3 } from 'three';
import { CAR_LENGTH } from '../car';
import { sceneXFromWorld, sceneZFromWorld } from '../coordinates';
import { FLEET_INSTANCE_CAPACITY, VEHICLE_BODIES, VEHICLE_BODY_COUNT, VEHICLE_COLOR_HEXES, vehicleModelUrl } from './catalog';
import { loadBakedVehicle } from './geometry';
import type { NpcVehicleRenderState } from './types';

const HIDDEN_MATRIX = new Matrix4().makeScale(0, 0, 0);
const UP_AXIS = new Vector3(0, 1, 0);

const vehicleColors = VEHICLE_COLOR_HEXES.map((hex) => new Color(hex));

let capacityWarned = false;

export interface VehicleFleetRenderer {
  readonly group: Group;
  readonly ready: Promise<void>;
  update(states: readonly NpcVehicleRenderState[]): void;
}

export function createVehicleFleetRenderer(): VehicleFleetRenderer {
  const group = new Group();
  group.name = 'vehicle-fleet';
  const meshes: (InstancedMesh | null)[] = VEHICLE_BODIES.map(() => null);
  const material = createFleetMaterial();
  const bucketCounts = new Uint16Array(VEHICLE_BODY_COUNT);
  const buckets = VEHICLE_BODIES.map(() => new Uint32Array(FLEET_INSTANCE_CAPACITY));
  const position = new Vector3();
  const quaternion = new Quaternion();
  const scale = new Vector3(1, 1, 1);
  const poseMatrix = new Matrix4();
  const paint = new Color();
  let pendingStates: readonly NpcVehicleRenderState[] | null = null;
  let loaded = false;

  const ready = Promise.allSettled(
    VEHICLE_BODIES.map((body, bodyIndex) =>
      loadBakedVehicle(vehicleModelUrl(body.file), { targetLength: CAR_LENGTH, paintColor: null }).then((geometry) => {
        const mesh = createFleetMesh(geometry, material, `fleet-${body.id}`);
        meshes[bodyIndex] = mesh;
        group.add(mesh);
      }),
    ),
  ).then((results) => {
    for (const result of results) {
      if (result.status === 'rejected') {
        console.error('NPC vehicle model failed to load.', result.reason);
      }
    }

    if (!meshes.some((mesh) => mesh !== null)) {
      throw new Error('No NPC vehicle models could be loaded.');
    }

    loaded = true;

    if (pendingStates) {
      writeFleet(pendingStates);
    }
  });

  return {
    group,
    ready,
    update(states) {
      pendingStates = states;

      if (loaded) {
        writeFleet(states);
      }
    },
  };

  function writeFleet(states: readonly NpcVehicleRenderState[]): void {
    bucketCounts.fill(0);

    for (let index = 0; index < states.length; index += 1) {
      const state = states[index];

      if (!state) {
        continue;
      }

      const bodyIndex = wrapIndex(state.bodyType, VEHICLE_BODY_COUNT);
      const used = bucketCounts[bodyIndex] ?? 0;

      if (used >= FLEET_INSTANCE_CAPACITY) {
        warnCapacity();
        continue;
      }

      const bucket = buckets[bodyIndex];

      if (!bucket) {
        continue;
      }

      bucket[used] = index;
      bucketCounts[bodyIndex] = used + 1;
    }

    for (let bodyIndex = 0; bodyIndex < VEHICLE_BODY_COUNT; bodyIndex += 1) {
      const mesh = meshes[bodyIndex];
      const bucket = buckets[bodyIndex];
      const used = bucketCounts[bodyIndex] ?? 0;

      if (!mesh || !bucket) {
        continue;
      }

      for (let slot = 0; slot < FLEET_INSTANCE_CAPACITY; slot += 1) {
        if (slot >= used) {
          mesh.setMatrixAt(slot, HIDDEN_MATRIX);
          continue;
        }

        const state = states[bucket[slot] ?? 0];

        if (!state) {
          mesh.setMatrixAt(slot, HIDDEN_MATRIX);
          continue;
        }

        position.set(sceneXFromWorld(state.x), 0, sceneZFromWorld(state.y));
        quaternion.setFromAxisAngle(UP_AXIS, state.heading);
        poseMatrix.compose(position, quaternion, scale);
        mesh.setMatrixAt(slot, poseMatrix);
        paint.copy(vehicleColors[wrapIndex(state.colorIndex, vehicleColors.length)] ?? vehicleColors[0] ?? paint);
        mesh.setColorAt(slot, paint);
      }

      mesh.count = used;
      mesh.visible = used > 0;
      mesh.instanceMatrix.needsUpdate = true;

      if (mesh.instanceColor) {
        mesh.instanceColor.needsUpdate = true;
      }
    }
  }
}

function warnCapacity(): void {
  if (capacityWarned) {
    return;
  }

  capacityWarned = true;
  console.warn(`More than ${FLEET_INSTANCE_CAPACITY} NPC vehicles of one body type; the extra ones are not drawn.`);
}

function createFleetMesh(geometry: InstancedMesh['geometry'], material: MeshLambertMaterial, name: string): InstancedMesh {
  const mesh = new InstancedMesh(geometry, material, FLEET_INSTANCE_CAPACITY);
  mesh.name = name;
  mesh.frustumCulled = false;
  mesh.count = 0;
  mesh.visible = false;
  const white = new Color(0xffffff);

  for (let index = 0; index < FLEET_INSTANCE_CAPACITY; index += 1) {
    mesh.setMatrixAt(index, HIDDEN_MATRIX);
    mesh.setColorAt(index, white);
  }

  mesh.instanceMatrix.needsUpdate = true;

  if (mesh.instanceColor) {
    mesh.instanceColor.needsUpdate = true;
  }

  return mesh;
}

function createFleetMaterial(): MeshLambertMaterial {
  const material = new MeshLambertMaterial({ vertexColors: true, side: DoubleSide });
  material.name = 'fleet-paint';
  material.customProgramCacheKey = () => 'fleet-paint-shade';
  material.onBeforeCompile = (shader) => {
    shader.vertexShader = shader.vertexShader
      .replace(
        '#include <common>',
        `#include <common>
attribute float paintShade;
varying float vPaintShade;
varying vec3 vInstancePaint;
`,
      )
      .replace(
        '#include <color_vertex>',
        `#include <color_vertex>
vPaintShade = paintShade;
#if defined(USE_COLOR) && defined(USE_INSTANCING_COLOR)
vColor.rgb = color.rgb;
vInstancePaint = instanceColor;
#elif defined(USE_INSTANCING_COLOR)
vInstancePaint = instanceColor;
#else
vInstancePaint = vec3(1.0);
#endif
`,
      );
    shader.fragmentShader = shader.fragmentShader
      .replace(
        '#include <common>',
        `#include <common>
varying float vPaintShade;
varying vec3 vInstancePaint;
`,
      )
      .replace(
        '#include <color_fragment>',
        `diffuseColor.rgb *= mix(vColor.rgb, vInstancePaint * vPaintShade, step(0.001, vPaintShade));
diffuseColor.a *= vColor.a;
`,
      );
  };

  return material;
}

function wrapIndex(value: number, length: number): number {
  if (!Number.isFinite(value) || length <= 0) {
    return 0;
  }

  const truncated = Math.trunc(value);

  return ((truncated % length) + length) % length;
}
