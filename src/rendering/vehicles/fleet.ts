import { Color, DoubleSide, Group, InstancedMesh, Matrix4, MeshLambertMaterial, Quaternion, Vector3 } from 'three';
import type { InstancedBufferAttribute } from 'three';
import { CAR_LENGTH } from '../car';
import { sceneXFromWorld, sceneZFromWorld } from '../coordinates';
import { FLEET_INSTANCE_CAPACITY, VEHICLE_BODIES, VEHICLE_BODY_COUNT, VEHICLE_COLOR_HEXES, vehicleModelUrl } from './catalog';
import { loadBakedVehicle } from './geometry';
import type { NpcVehicleRenderState } from './types';

const HIDDEN_MATRIX = new Matrix4().makeScale(0, 0, 0);
const UP_AXIS = new Vector3(0, 1, 0);
const POSE_FIELDS = 5;
const MATRIX_FLOATS = 16;
const COLOR_FLOATS = 3;

const vehicleColors = VEHICLE_COLOR_HEXES.map((hex) => new Color(hex));

let capacityWarned = false;

export interface VehicleFleetRenderer {
  readonly group: Group;
  readonly ready: Promise<void>;
  update(states: readonly NpcVehicleRenderState[]): void;
  getDrawnCount(): number;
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
  let writtenPoses = new Float64Array(0);
  let writtenCount = -1;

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
    getDrawnCount() {
      let drawn = 0;

      for (const mesh of meshes) {
        if (mesh && mesh.visible) {
          drawn += mesh.count;
        }
      }

      return drawn;
    },
  };

  function posesChanged(states: readonly NpcVehicleRenderState[]): boolean {
    let changed = states.length !== writtenCount;

    if (writtenPoses.length < states.length * POSE_FIELDS) {
      writtenPoses = new Float64Array(Math.max(states.length, 64) * POSE_FIELDS * 2);
      changed = true;
    }

    for (let index = 0; index < states.length; index += 1) {
      const state = states[index];

      if (!state) {
        continue;
      }

      const offset = index * POSE_FIELDS;

      if (
        writtenPoses[offset] !== state.x ||
        writtenPoses[offset + 1] !== state.y ||
        writtenPoses[offset + 2] !== state.heading ||
        writtenPoses[offset + 3] !== state.bodyType ||
        writtenPoses[offset + 4] !== state.colorIndex
      ) {
        writtenPoses[offset] = state.x;
        writtenPoses[offset + 1] = state.y;
        writtenPoses[offset + 2] = state.heading;
        writtenPoses[offset + 3] = state.bodyType;
        writtenPoses[offset + 4] = state.colorIndex;
        changed = true;
      }
    }

    writtenCount = states.length;

    return changed;
  }

  function writeFleet(states: readonly NpcVehicleRenderState[]): void {
    if (!posesChanged(states)) {
      return;
    }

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

      for (let slot = 0; slot < used; slot += 1) {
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

      if (used === 0) {
        continue;
      }

      markUsedRange(mesh.instanceMatrix, used, MATRIX_FLOATS);

      if (mesh.instanceColor) {
        markUsedRange(mesh.instanceColor, used, COLOR_FLOATS);
      }
    }
  }
}

function markUsedRange(attribute: InstancedBufferAttribute, used: number, floatsPerInstance: number): void {
  attribute.clearUpdateRanges();
  attribute.addUpdateRange(0, used * floatsPerInstance);
  attribute.needsUpdate = true;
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
  mesh.setColorAt(0, new Color(0xffffff));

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
