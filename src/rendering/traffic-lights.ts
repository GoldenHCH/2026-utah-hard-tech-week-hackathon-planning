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

const LAMP_PLACEMENTS = [
  new Matrix4().makeTranslation(LAMP_FORWARD_X, RED_Y, SIGNAL_HEAD_Z),
  new Matrix4().makeTranslation(LAMP_FORWARD_X, YELLOW_Y, SIGNAL_HEAD_Z),
  new Matrix4().makeTranslation(LAMP_FORWARD_X, GREEN_Y, SIGNAL_HEAD_Z),
];
const UP_AXIS = new Vector3(0, 1, 0);
const HIDDEN_MATRIX = new Matrix4().makeScale(0, 0, 0);
const LAMP_WIDTH_SEGMENTS = 8;
const LAMP_HEIGHT_SEGMENTS = 6;
const SOCKET_WIDTH_SEGMENTS = 8;
const SOCKET_HEIGHT_SEGMENTS = 6;
const PHASE_OFF = 3;
const PHASE_UNSET = 255;
const phaseCodes: Record<TrafficLightPhase, number> = { red: 0, yellow: 1, green: 2, off: PHASE_OFF };

export interface TrafficLightCounts {
  readonly signals: number;
  readonly stops: number;
}

export interface TrafficLightDrawCounts {
  readonly signals: number;
  readonly stops: number;
  readonly lamps: number;
  readonly grown: number;
}

export interface TrafficLightRenderer {
  readonly group: Group;
  update(lights: readonly TrafficLightRenderState[]): void;
  getDrawCounts(): TrafficLightDrawCounts;
}

interface InstanceSlot {
  mesh: InstancedMesh;
}

export function countTrafficLights(lights: readonly TrafficLightRenderState[]): TrafficLightCounts {
  let signals = 0;
  let stops = 0;

  for (const light of lights) {
    if (light.kind === 'stop') {
      stops += 1;
    } else {
      signals += 1;
    }
  }

  return { signals, stops };
}

// heading is the direction the signal faces drivers (their approach heading + PI), matching T4 SignalHeadState.heading.
// After the yaw, lamp and stop faces look along local +X and the mast arm reaches over the lanes along local +Z
// from a pole on the right-hand kerb.
export function createTrafficLightRenderer(counts: TrafficLightCounts): TrafficLightRenderer {
  const group = new Group();
  group.name = 'traffic-lights';
  const structureMaterial = new MeshLambertMaterial({ vertexColors: true });
  const signalSlot = createSlot(group, buildSignalGeometry(), structureMaterial, 'traffic-signal', counts.signals);
  const stopSlot = createSlot(group, buildStopSignGeometry(), structureMaterial, 'stop-sign', counts.stops);
  const lampMaterial = new MeshBasicMaterial({ color: 0xffffff, toneMapped: false });
  const lampSlot = createSlot(group, new SphereGeometry(0.115, LAMP_WIDTH_SEGMENTS, LAMP_HEIGHT_SEGMENTS), lampMaterial, 'traffic-lamp', counts.signals);
  lampSlot.mesh.setColorAt(0, LAMP_RED);
  let grown = 0;
  let laidOutLights: readonly TrafficLightRenderState[] | null = null;
  let laidOutLength = -1;
  let signalIndices = new Int32Array(0);
  let shownPhases = new Uint8Array(0);
  let litLamps = 0;

  const position = new Vector3();
  const quaternion = new Quaternion();
  const scale = new Vector3(1, 1, 1);
  const poseMatrix = new Matrix4();
  const lampMatrix = new Matrix4();

  const ensureCapacity = (slot: InstanceSlot, needed: number): void => {
    if (needed <= slot.mesh.instanceMatrix.count) {
      return;
    }

    const capacity = Math.max(needed, slot.mesh.instanceMatrix.count * 2);
    console.warn(`${slot.mesh.name}: ${needed} instances needed but only ${slot.mesh.instanceMatrix.count} were allocated; growing to ${capacity}.`);
    replaceMesh(group, slot, capacity);
    grown += 1;
  };

  const layOut = (lights: readonly TrafficLightRenderState[]): void => {
    const needed = countTrafficLights(lights);
    ensureCapacity(signalSlot, needed.signals);
    ensureCapacity(stopSlot, needed.stops);
    ensureCapacity(lampSlot, needed.signals);
    signalIndices = new Int32Array(needed.signals);
    shownPhases = new Uint8Array(needed.signals).fill(PHASE_UNSET);
    let signalCount = 0;
    let stopCount = 0;

    lights.forEach((light, lightIndex) => {
      writePose(poseMatrix, position, quaternion, scale, light.x, light.y, light.heading);

      if (light.kind === 'stop') {
        stopSlot.mesh.setMatrixAt(stopCount, poseMatrix);
        stopCount += 1;

        return;
      }

      signalSlot.mesh.setMatrixAt(signalCount, poseMatrix);
      lampSlot.mesh.setMatrixAt(signalCount, HIDDEN_MATRIX);
      signalIndices[signalCount] = lightIndex;
      signalCount += 1;
    });

    publish(signalSlot.mesh, signalCount);
    publish(stopSlot.mesh, stopCount);
    publish(lampSlot.mesh, signalCount);
    litLamps = 0;
    laidOutLights = lights;
    laidOutLength = lights.length;
  };

  const refreshLamps = (lights: readonly TrafficLightRenderState[]): void => {
    const lampMesh = lampSlot.mesh;
    let changed = false;

    for (let signal = 0; signal < signalIndices.length; signal += 1) {
      const light = lights[signalIndices[signal] ?? -1];

      if (!light) {
        continue;
      }

      const phaseCode = phaseCodes[light.phase];

      if (shownPhases[signal] === phaseCode) {
        continue;
      }

      const wasLit = (shownPhases[signal] ?? PHASE_UNSET) < PHASE_OFF;
      shownPhases[signal] = phaseCode;
      changed = true;
      const placement = lampPlacement(light.phase);
      const color = lampColor(light.phase);

      if (!placement || !color) {
        lampMesh.setMatrixAt(signal, HIDDEN_MATRIX);
        litLamps -= wasLit ? 1 : 0;
        continue;
      }

      signalSlot.mesh.getMatrixAt(signal, poseMatrix);
      lampMatrix.multiplyMatrices(poseMatrix, placement);
      lampMesh.setMatrixAt(signal, lampMatrix);
      lampMesh.setColorAt(signal, color);
      litLamps += wasLit ? 0 : 1;
    }

    if (changed) {
      lampMesh.instanceMatrix.needsUpdate = true;

      if (lampMesh.instanceColor) {
        lampMesh.instanceColor.needsUpdate = true;
      }
    }
  };

  return {
    group,
    update(lights) {
      if (lights !== laidOutLights || lights.length !== laidOutLength) {
        layOut(lights);
      }

      refreshLamps(lights);
    },
    getDrawCounts() {
      return {
        signals: drawnInstances(signalSlot.mesh),
        stops: drawnInstances(stopSlot.mesh),
        lamps: drawnInstances(lampSlot.mesh) > 0 ? litLamps : 0,
        grown,
      };
    },
  };

  function drawnInstances(mesh: InstancedMesh): number {
    return mesh.visible ? Math.min(mesh.count, mesh.instanceMatrix.count) : 0;
  }
}

function createSlot(
  group: Group,
  geometry: BufferGeometry,
  material: MeshLambertMaterial | MeshBasicMaterial,
  name: string,
  capacity: number,
): InstanceSlot {
  geometry.computeBoundingSphere();
  const slot = { mesh: createInstances(geometry, material, name, capacity) };
  group.add(slot.mesh);

  return slot;
}

function replaceMesh(group: Group, slot: InstanceSlot, capacity: number): void {
  const previous = slot.mesh;
  const material = previous.material;

  if (Array.isArray(material) || !(material instanceof MeshLambertMaterial || material instanceof MeshBasicMaterial)) {
    throw new Error(`Unexpected material on ${previous.name}.`);
  }

  slot.mesh = createInstances(previous.geometry, material, previous.name, capacity);

  if (previous.instanceColor) {
    slot.mesh.setColorAt(0, LAMP_RED);
  }

  group.remove(previous);
  previous.dispose();
  group.add(slot.mesh);
}

function createInstances(geometry: BufferGeometry, material: MeshLambertMaterial | MeshBasicMaterial, name: string, capacity: number): InstancedMesh {
  const mesh = new InstancedMesh(geometry, material, Math.max(capacity, 1));
  mesh.name = name;
  mesh.frustumCulled = false;
  mesh.count = 0;
  mesh.visible = false;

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

function publish(mesh: InstancedMesh, used: number): void {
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
    const socket = new SphereGeometry(0.08, SOCKET_WIDTH_SEGMENTS, SOCKET_HEIGHT_SEGMENTS);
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
