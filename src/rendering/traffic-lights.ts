import {
  BoxGeometry,
  BufferGeometry,
  Color,
  CylinderGeometry,
  Float32BufferAttribute,
  Group,
  InstancedMesh,
  Matrix4,
  MeshLambertMaterial,
  MeshBasicMaterial,
  Quaternion,
  SphereGeometry,
  Vector3,
} from 'three';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';
import type { TrafficLightPhase, TrafficLightRenderState } from './vehicles/types';

export const TRAFFIC_LIGHT_CAPACITY = 256;

const SIGNAL_HEAD_Y = 4.62;
const SIGNAL_HEAD_Z = 2.35;
const LAMP_FORWARD_X = 0.2;
const LAMP_SPACING = 0.3;
const RED_Y = SIGNAL_HEAD_Y + LAMP_SPACING;
const YELLOW_Y = SIGNAL_HEAD_Y;
const GREEN_Y = SIGNAL_HEAD_Y - LAMP_SPACING;

const POLE_COLOR = new Color(0x3f4650);
const HOUSING_COLOR = new Color(0x12171e);
const VISOR_COLOR = new Color(0x0b0f14);
const SOCKET_COLOR = new Color(0x242a33);
const STOP_POLE_COLOR = new Color(0x9aa1a8);
const STOP_BORDER_COLOR = new Color(0xf8fafc);
const STOP_FACE_COLOR = new Color(0xdc2626);
const LAMP_RED = new Color(0xff2d2d);
const LAMP_YELLOW = new Color(0xffd60a);
const LAMP_GREEN = new Color(0x30d158);

const HIDDEN_MATRIX = new Matrix4().makeScale(0, 0, 0);
const LAMP_PLACEMENTS = [
  new Matrix4().makeTranslation(LAMP_FORWARD_X, RED_Y, SIGNAL_HEAD_Z),
  new Matrix4().makeTranslation(LAMP_FORWARD_X, YELLOW_Y, SIGNAL_HEAD_Z),
  new Matrix4().makeTranslation(LAMP_FORWARD_X, GREEN_Y, SIGNAL_HEAD_Z),
];
const UP_AXIS = new Vector3(0, 1, 0);

let capacityWarned = false;

export interface TrafficLightRenderer {
  readonly group: Group;
  update(lights: readonly TrafficLightRenderState[]): void;
}

// heading is the direction the signal faces drivers (their approach heading + PI), matching T4 SignalHeadState.heading.
// After the yaw, lamp and stop faces look along local +X and the mast arm reaches over the lanes along local +Z
// from a pole on the right-hand kerb.
export function createTrafficLightRenderer(): TrafficLightRenderer {
  const group = new Group();
  group.name = 'traffic-lights';
  const structureMaterial = new MeshLambertMaterial({ vertexColors: true });
  const signalMesh = createInstances(buildSignalGeometry(), structureMaterial, 'traffic-signal');
  const stopMesh = createInstances(buildStopSignGeometry(), structureMaterial, 'stop-sign');
  const lampMaterial = new MeshBasicMaterial({ color: 0xffffff, toneMapped: false });
  const lampMesh = createInstances(new SphereGeometry(0.115, 16, 12), lampMaterial, 'traffic-lamp');
  lampMesh.setColorAt(0, LAMP_RED);

  if (lampMesh.instanceColor) {
    lampMesh.instanceColor.needsUpdate = true;
  }

  group.add(signalMesh, stopMesh, lampMesh);

  const position = new Vector3();
  const quaternion = new Quaternion();
  const scale = new Vector3(1, 1, 1);
  const poseMatrix = new Matrix4();
  const lampMatrix = new Matrix4();

  return {
    group,
    update(lights) {
      let signalCount = 0;
      let stopCount = 0;
      let lampCount = 0;

      for (let index = 0; index < lights.length; index += 1) {
        const light = lights[index];

        if (!light) {
          continue;
        }

        if (light.kind === 'stop') {
          if (stopCount >= TRAFFIC_LIGHT_CAPACITY) {
            warnCapacity();
            continue;
          }

          writePose(poseMatrix, position, quaternion, scale, light.x, light.y, light.heading);
          stopMesh.setMatrixAt(stopCount, poseMatrix);
          stopCount += 1;
          continue;
        }

        if (signalCount >= TRAFFIC_LIGHT_CAPACITY) {
          warnCapacity();
          continue;
        }

        writePose(poseMatrix, position, quaternion, scale, light.x, light.y, light.heading);
        signalMesh.setMatrixAt(signalCount, poseMatrix);
        signalCount += 1;
        const placement = lampPlacement(light.phase);
        const color = lampColor(light.phase);

        if (placement && color && lampCount < TRAFFIC_LIGHT_CAPACITY) {
          lampMatrix.multiplyMatrices(poseMatrix, placement);
          lampMesh.setMatrixAt(lampCount, lampMatrix);
          lampMesh.setColorAt(lampCount, color);
          lampCount += 1;
        }
      }

      hideTail(signalMesh, signalCount);
      hideTail(stopMesh, stopCount);
      hideTail(lampMesh, lampCount);
    },
  };
}

function warnCapacity(): void {
  if (capacityWarned) {
    return;
  }

  capacityWarned = true;
  console.warn(`More than ${TRAFFIC_LIGHT_CAPACITY} traffic lights of one kind; the extra ones are not drawn.`);
}

function createInstances(geometry: BufferGeometry, material: MeshLambertMaterial | MeshBasicMaterial, name: string): InstancedMesh {
  const mesh = new InstancedMesh(geometry, material, TRAFFIC_LIGHT_CAPACITY);
  mesh.name = name;
  mesh.frustumCulled = false;
  mesh.count = 0;
  mesh.visible = false;

  for (let index = 0; index < TRAFFIC_LIGHT_CAPACITY; index += 1) {
    mesh.setMatrixAt(index, HIDDEN_MATRIX);
  }

  mesh.instanceMatrix.needsUpdate = true;
  geometry.computeBoundingSphere();

  return mesh;
}

function writePose(
  target: Matrix4,
  position: Vector3,
  quaternion: Quaternion,
  scale: Vector3,
  worldX: number,
  worldY: number,
  heading: number,
): void {
  position.set(sceneXFromWorld(worldX), 0, sceneZFromWorld(worldY));
  quaternion.setFromAxisAngle(UP_AXIS, heading);
  target.compose(position, quaternion, scale);
}

function hideTail(mesh: InstancedMesh, used: number): void {
  for (let index = used; index < TRAFFIC_LIGHT_CAPACITY; index += 1) {
    mesh.setMatrixAt(index, HIDDEN_MATRIX);
  }

  mesh.count = used;
  mesh.visible = used > 0;
  mesh.instanceMatrix.needsUpdate = true;

  if (mesh.instanceColor) {
    mesh.instanceColor.needsUpdate = true;
  }
}

function lampPlacement(phase: TrafficLightPhase): Matrix4 | null {
  if (phase === 'red') {
    return LAMP_PLACEMENTS[0] ?? null;
  }

  if (phase === 'yellow') {
    return LAMP_PLACEMENTS[1] ?? null;
  }

  if (phase === 'green') {
    return LAMP_PLACEMENTS[2] ?? null;
  }

  return null;
}

function lampColor(phase: TrafficLightPhase): Color | null {
  if (phase === 'red') {
    return LAMP_RED;
  }

  if (phase === 'yellow') {
    return LAMP_YELLOW;
  }

  if (phase === 'green') {
    return LAMP_GREEN;
  }

  return null;
}

function buildSignalGeometry(): BufferGeometry {
  const pole = new BoxGeometry(0.16, 5.05, 0.16);
  pole.translate(0, 2.525, 0);
  const arm = new BoxGeometry(0.12, 0.1, SIGNAL_HEAD_Z);
  arm.translate(0, 4.98, SIGNAL_HEAD_Z / 2);
  const housing = new BoxGeometry(0.24, 1.08, 0.42);
  housing.translate(0, SIGNAL_HEAD_Y, SIGNAL_HEAD_Z);
  const parts = [
    paintGeometry(pole, POLE_COLOR),
    paintGeometry(arm, POLE_COLOR),
    paintGeometry(housing, HOUSING_COLOR),
  ];

  for (const lampY of [RED_Y, YELLOW_Y, GREEN_Y]) {
    const socket = new SphereGeometry(0.08, 12, 8);
    socket.translate(LAMP_FORWARD_X - 0.04, lampY, SIGNAL_HEAD_Z);
    const visor = new BoxGeometry(0.2, 0.045, 0.28);
    visor.translate(LAMP_FORWARD_X + 0.02, lampY + 0.14, SIGNAL_HEAD_Z);
    parts.push(paintGeometry(socket, SOCKET_COLOR), paintGeometry(visor, VISOR_COLOR));
  }

  return mergeParts(parts);
}

function buildStopSignGeometry(): BufferGeometry {
  const pole = new BoxGeometry(0.09, 2.2, 0.09);
  pole.translate(0, 1.1, 0);
  const border = new CylinderGeometry(0.52, 0.52, 0.04, 8, 1, false, Math.PI / 8);
  border.rotateZ(Math.PI / 2);
  border.translate(0.005, 2.15, 0);
  const face = new CylinderGeometry(0.38, 0.38, 0.07, 8, 1, false, Math.PI / 8);
  face.rotateZ(Math.PI / 2);
  face.translate(0.035, 2.15, 0);

  return mergeParts([
    paintGeometry(pole, STOP_POLE_COLOR),
    paintGeometry(border, STOP_BORDER_COLOR),
    paintGeometry(face, STOP_FACE_COLOR),
  ]);
}

function paintGeometry(geometry: BufferGeometry, color: Color): BufferGeometry {
  const position = geometry.getAttribute('position');
  const colors = new Float32Array(position.count * 3);

  for (let index = 0; index < position.count; index += 1) {
    const offset = index * 3;
    colors[offset] = color.r;
    colors[offset + 1] = color.g;
    colors[offset + 2] = color.b;
  }

  geometry.setAttribute('color', new Float32BufferAttribute(colors, 3));
  geometry.deleteAttribute('uv');

  return geometry;
}

function mergeParts(parts: BufferGeometry[]): BufferGeometry {
  const merged = mergeGeometries(parts, false);

  for (const part of parts) {
    part.dispose();
  }

  if (!merged) {
    throw new Error('Could not build traffic-light geometry.');
  }

  merged.computeBoundingSphere();

  return merged;
}
