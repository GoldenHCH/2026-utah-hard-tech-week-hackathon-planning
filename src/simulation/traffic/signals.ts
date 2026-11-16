import { clamp, poseWithOffset, sampleCenterline, wrapAngle } from './lanes';
import type { EdgeGeometry, NodeGeometry, RoadNetwork } from './lanes';
import type { SignalHeadState, SignalPhase } from './types';

export type ApproachKind = 'signals' | 'stop' | 'yield' | 'none';

export interface ApproachControl {
  kind: ApproachKind;
  stopDistance: number;
  rearStopLimit: number;
  phaseGroup: 0 | 1;
  endBoxRadius: number;
  startBoxRadius: number;
}

export interface SignalClock {
  nodeId: number;
  nodeIndex: number;
  cycle: number;
  offset: number;
  green0: number;
  green1: number;
  yellow: number;
  allRed: number;
  singlePhase: boolean;
}

export interface IntersectionRuntime {
  nodeId: number;
  nodeIndex: number;
  boxRadius: number;
  approachEdges: number[];
  clockIndex: number;
  npcOccupants: number[];
  externalOccupants: number[];
}

export interface MutableSignalHead extends SignalHeadState {
  edgeIndex: number;
  phaseGroup: 0 | 1;
  clockIndex: number;
}

export interface SignalSystem {
  controls: ApproachControl[];
  clocks: SignalClock[];
  intersections: IntersectionRuntime[];
  heads: MutableSignalHead[];
  signalNodes: { x: number; y: number }[];
}

interface IntersectionHint {
  nodeId: number;
  control: 'signals' | 'stop' | 'yield' | 'none';
  source?: string;
}

const majorHighways = new Set(['primary', 'secondary', 'tertiary']);
const defaultCycleSeconds = 75;
const defaultYellowSeconds = 3;
const allRedSeconds = 1;
const phaseHalfRadians = Math.PI / 4;
const frontBumperMetres = 3.5;

export function stopLineDistanceMetres(approachLength: number, crossingWidth: number): number {
  const setback = crossingWidth / 2 + 1.5;
  const preferred = approachLength - setback;
  const minimum = Math.min(0.8, Math.max(0.4, approachLength * 0.25));
  const maximum = Math.max(minimum, approachLength - 0.6);

  return Math.min(maximum, Math.max(minimum, preferred));
}

export function rearAxleHoldMetres(stopLine: number): number {
  const roomAhead = Math.max(0.25, stopLine - 0.25);
  const frontReach = Math.min(frontBumperMetres, roomAhead);

  return Math.max(0.2, stopLine - frontReach);
}

export function crossingWidthForApproach(
  edge: { index: number; oppositeIndex: number; width: number },
  touching: readonly { index: number; oppositeIndex: number; width: number }[],
): number {
  let widestOtherRoad = 0;
  let widestAnyOther = 0;

  for (const other of touching) {
    if (other.index === edge.index) {
      continue;
    }

    if (other.width > widestAnyOther) {
      widestAnyOther = other.width;
    }

    if (other.index !== edge.oppositeIndex && other.width > widestOtherRoad) {
      widestOtherRoad = other.width;
    }
  }

  if (widestOtherRoad > 0) {
    return widestOtherRoad;
  }

  if (widestAnyOther > 0) {
    return widestAnyOther;
  }

  return edge.width;
}

export function phaseAt(clock: SignalClock, group: 0 | 1, timeSeconds: number): SignalPhase {
  if (clock.singlePhase) {
    return group === 0 ? 'green' : 'red';
  }

  const local = positiveModulo(timeSeconds + clock.offset, clock.cycle);
  const yellowEnd0 = clock.green0 + clock.yellow;
  const redEnd0 = yellowEnd0 + clock.allRed;
  const greenEnd1 = redEnd0 + clock.green1;
  const yellowEnd1 = greenEnd1 + clock.yellow;

  if (group === 0) {
    if (local < clock.green0) {
      return 'green';
    }

    if (local < yellowEnd0) {
      return 'yellow';
    }

    return 'red';
  }

  if (local >= redEnd0 && local < greenEnd1) {
    return 'green';
  }

  if (local >= greenEnd1 && local < yellowEnd1) {
    return 'yellow';
  }

  return 'red';
}

export function buildSignalSystem(
  network: RoadNetwork,
  intersections: readonly IntersectionHint[] | undefined,
  cycleSeconds: number,
  yellowSeconds: number,
): SignalSystem {
  const hints = new Map<number, IntersectionHint['control']>();

  if (intersections) {
    for (const hint of intersections) {
      hints.set(hint.nodeId, hint.control);
    }
  }

  const cycle = Number.isFinite(cycleSeconds) && cycleSeconds > 0 ? cycleSeconds : defaultCycleSeconds;
  const yellow = Number.isFinite(yellowSeconds) && yellowSeconds >= 0 ? yellowSeconds : defaultYellowSeconds;
  const nodeModes = network.nodes.map((node) => resolveNodeMode(network, node, hints));
  const clocks: SignalClock[] = [];
  const clockIndexByNode = new Array<number>(network.nodes.length).fill(-1);

  for (const node of network.nodes) {
    if (nodeModes[node.index] !== 'signals') {
      continue;
    }

    const approaches = node.incoming
      .map((edgeIndex) => network.edges[edgeIndex])
      .filter((edge): edge is EdgeGeometry => edge !== undefined);
    const groups = phaseGroups(approaches);
    const clock = clockForNode(node, groups, cycle, yellow);
    clockIndexByNode[node.index] = clocks.length;
    clocks.push(clock);
  }

  const boxRadius = network.nodes.map((node) => (nodeModes[node.index] === 'none' ? 0 : boxRadiusFor(network, node)));
  const controls: ApproachControl[] = network.edges.map((edge) => {
    const destinationMode = nodeModes[edge.toIndex] ?? 'none';
    const hinted = hints.get(network.nodes[edge.toIndex]?.id ?? -1);
    const kind = approachKind(network, edge, destinationMode, hinted);
    const endRadius = boxRadius[edge.toIndex] ?? 0;
    const startRadius = boxRadius[edge.fromIndex] ?? 0;

    if (kind === 'none') {
      return {
        kind,
        stopDistance: Number.POSITIVE_INFINITY,
        rearStopLimit: Number.POSITIVE_INFINITY,
        phaseGroup: 0,
        endBoxRadius: endRadius,
        startBoxRadius: startRadius,
      };
    }

    const stopDistance = stopLineDistanceMetres(edge.length, crossingWidthOf(network, edge));
    const groups = phaseGroups(incomingEdges(network, edge.toIndex));
    const approachOrder = network.nodes[edge.toIndex]?.incoming.indexOf(edge.index) ?? 0;

    return {
      kind,
      stopDistance,
      rearStopLimit: rearAxleHoldMetres(stopDistance),
      phaseGroup: kind === 'signals' ? (groups[approachOrder] ?? 0) : 0,
      endBoxRadius: endRadius,
      startBoxRadius: startRadius,
    };
  });
  const intersectionsRuntime: IntersectionRuntime[] = network.nodes.map((node) => ({
    nodeId: node.id,
    nodeIndex: node.index,
    boxRadius: boxRadius[node.index] ?? 0,
    approachEdges: node.incoming.slice(),
    clockIndex: clockIndexByNode[node.index] ?? -1,
    npcOccupants: [],
    externalOccupants: [],
  }));
  const heads = buildHeads(network, controls, clockIndexByNode);
  const signalNodes = network.nodes
    .filter((node) => nodeModes[node.index] === 'signals')
    .map((node) => ({ x: node.x, y: node.y }));

  return { controls, clocks, intersections: intersectionsRuntime, heads, signalNodes };
}

export function readIntersectionHints(data: object): readonly IntersectionHint[] | undefined {
  const record = data as { intersections?: readonly IntersectionHint[] };

  if (!Array.isArray(record.intersections)) {
    return undefined;
  }

  return record.intersections;
}

function resolveNodeMode(
  network: RoadNetwork,
  node: NodeGeometry,
  hints: Map<number, IntersectionHint['control']>,
): ApproachKind {
  const hinted = hints.get(node.id);

  if (hinted) {
    if (node.incoming.length === 0) {
      return 'none';
    }

    return hinted;
  }

  if (node.incoming.length < 3) {
    return 'none';
  }

  const touching = touchingEdges(network, node);
  const allMajor = touching.length > 0 && touching.every((edge) => majorHighways.has(edge.highway));

  if (allMajor) {
    return 'signals';
  }

  return 'stop';
}

function approachKind(
  network: RoadNetwork,
  edge: EdgeGeometry,
  destinationMode: ApproachKind,
  hinted: ApproachKind | undefined,
): ApproachKind {
  if (hinted === 'signals' || hinted === 'stop' || hinted === 'yield' || hinted === 'none') {
    return hinted;
  }

  if (destinationMode === 'none' || destinationMode === 'signals' || destinationMode === 'yield') {
    return destinationMode;
  }

  const node = network.nodes[edge.toIndex];

  if (!node) {
    return 'none';
  }

  const touching = touchingEdges(network, node);
  const anyMajor = touching.some((other) => majorHighways.has(other.highway));

  if (!anyMajor) {
    return 'stop';
  }

  if (!majorHighways.has(edge.highway)) {
    return 'stop';
  }

  return 'none';
}

function boxRadiusFor(network: RoadNetwork, node: NodeGeometry): number {
  let radius = 0;

  for (const edgeIndex of node.incoming) {
    const edge = network.edges[edgeIndex];

    if (!edge) {
      continue;
    }

    radius = Math.max(radius, crossingWidthOf(network, edge) / 2 + 1.5);
  }

  return radius;
}

function crossingWidthOf(network: RoadNetwork, edge: EdgeGeometry): number {
  return crossingWidthForApproach(edge, touchingEdges(network, network.nodes[edge.toIndex]));
}

function touchingEdges(network: RoadNetwork, node: NodeGeometry | undefined): EdgeGeometry[] {
  if (!node) {
    return [];
  }

  const edges: EdgeGeometry[] = [];
  const seen = new Set<number>();

  for (const edgeIndex of [...node.incoming, ...node.outgoing]) {
    if (seen.has(edgeIndex)) {
      continue;
    }

    seen.add(edgeIndex);
    const edge = network.edges[edgeIndex];

    if (edge) {
      edges.push(edge);
    }
  }

  return edges;
}

function incomingEdges(network: RoadNetwork, nodeIndex: number): EdgeGeometry[] {
  const node = network.nodes[nodeIndex];

  if (!node) {
    return [];
  }

  return node.incoming.map((edgeIndex) => network.edges[edgeIndex]).filter((edge): edge is EdgeGeometry => edge !== undefined);
}

function phaseGroups(approaches: readonly EdgeGeometry[]): Array<0 | 1> {
  if (approaches.length === 0) {
    return [];
  }

  const axes = approaches.map((approach) => foldedAxis(approach.endHeading));
  let reference = axes[0] ?? 0;
  let widest = -1;

  for (const axis of axes) {
    let covered = 0;

    for (const other of axes) {
      if (axialGap(other, axis) <= phaseHalfRadians) {
        covered += 1;
      }
    }

    if (covered > widest) {
      widest = covered;
      reference = axis;
    }
  }

  return axes.map((axis): 0 | 1 => (axialGap(axis, reference) <= phaseHalfRadians ? 0 : 1));
}

function foldedAxis(heading: number): number {
  const wrapped = wrapAngle(heading);
  const positive = wrapped < 0 ? wrapped + Math.PI : wrapped;

  return positive >= Math.PI ? positive - Math.PI : positive;
}

function axialGap(left: number, right: number): number {
  const delta = Math.abs(left - right);

  return Math.min(delta, Math.PI - delta);
}

function clockForNode(node: NodeGeometry, groups: readonly (0 | 1)[], cycle: number, yellow: number): SignalClock {
  const hasSecondPhase = groups.some((group) => group === 1);
  const overhead = hasSecondPhase ? 2 * (yellow + allRedSeconds) : 0;
  const usable = Math.max(hasSecondPhase ? 4 : cycle, cycle - overhead);
  const green = hasSecondPhase ? usable / 2 : cycle;

  return {
    nodeId: node.id,
    nodeIndex: node.index,
    cycle: hasSecondPhase ? green * 2 + overhead : cycle,
    offset: (hashNode(node.id) % 100000) / 100000 * (hasSecondPhase ? green * 2 + overhead : cycle),
    green0: hasSecondPhase ? green : cycle,
    green1: hasSecondPhase ? green : 0,
    yellow: hasSecondPhase ? yellow : 0,
    allRed: hasSecondPhase ? allRedSeconds : 0,
    singlePhase: !hasSecondPhase,
  };
}

function buildHeads(
  network: RoadNetwork,
  controls: readonly ApproachControl[],
  clockIndexByNode: readonly number[],
): MutableSignalHead[] {
  const heads: MutableSignalHead[] = [];

  for (const edge of network.edges) {
    const control = controls[edge.index];

    if (!control || (control.kind !== 'signals' && control.kind !== 'stop')) {
      continue;
    }

    const distance = clamp(control.stopDistance, 0, Math.max(edge.length, 0));
    const center = sampleCenterline(edge, distance);
    const kerb = poseWithOffset(edge, distance, edge.width / 2);
    const node = network.nodes[edge.toIndex];
    const clockIndex = clockIndexByNode[edge.toIndex] ?? -1;

    heads.push({
      id: heads.length,
      nodeId: node?.id ?? edge.toNodeId,
      approachEdgeId: edge.id,
      x: kerb.x,
      y: kerb.y,
      heading: wrapAngle(center.heading + Math.PI),
      phase: control.kind === 'stop' ? 'off' : 'red',
      kind: control.kind === 'stop' ? 'stop' : 'signal',
      edgeIndex: edge.index,
      phaseGroup: control.phaseGroup,
      clockIndex,
    });
  }

  return heads;
}

function hashNode(nodeId: number): number {
  let value = nodeId >>> 0;
  value = Math.imul(value ^ (value >>> 16), 0x7feb352d);
  value = Math.imul(value ^ (value >>> 15), 0x846ca68b);

  return (value ^ (value >>> 16)) >>> 0;
}

function positiveModulo(value: number, modulo: number): number {
  if (modulo <= 1e-6) {
    return 0;
  }

  const wrapped = value % modulo;

  return wrapped < 0 ? wrapped + modulo : wrapped;
}
