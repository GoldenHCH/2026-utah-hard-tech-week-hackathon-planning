import { clamp, poseWithOffset, sampleCenterline, wrapAngle } from './lanes';
import type { EdgeGeometry, NodeGeometry, RoadNetwork } from './lanes';
import { buildJunctionGeometry, holdRearDistance, touchingEdgeIndices, undirectedRoadCount } from './junctions';
import type { JunctionGeometry } from './junctions';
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
  reserve: boolean;
  junction: boolean;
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
  junctions: JunctionGeometry;
}

interface IntersectionHint {
  nodeId: number;
  control: 'signals' | 'stop' | 'yield' | 'none';
  source?: string;
}

const majorHighways = new Set(['primary', 'secondary', 'tertiary']);
const highwayRank: Record<string, number> = { primary: 4, secondary: 3, tertiary: 2, unclassified: 1, residential: 0 };
const defaultCycleSeconds = 75;
const defaultYellowSeconds = 3;
const allRedSeconds = 1;
const phaseHalfRadians = Math.PI / 4;
const clusterEdgeMetres = 45;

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
  names?: readonly string[],
  prebuilt?: JunctionGeometry,
): SignalSystem {
  const hints = new Map<number, IntersectionHint['control']>();

  if (intersections) {
    for (const hint of intersections) {
      hints.set(hint.nodeId, hint.control);
    }
  }

  const junctions = prebuilt ?? buildJunctionGeometry(network);
  const cycle = Number.isFinite(cycleSeconds) && cycleSeconds > 0 ? cycleSeconds : defaultCycleSeconds;
  const yellow = Number.isFinite(yellowSeconds) && yellowSeconds >= 0 ? yellowSeconds : defaultYellowSeconds;
  const kinds = new Array<ApproachKind>(network.edges.length).fill('none');
  const signalised = new Array<boolean>(network.nodes.length).fill(false);

  for (const node of network.nodes) {
    const nodeKinds = resolveApproachKinds(network, node, hints.get(node.id), names);

    for (const [edgeIndex, kind] of nodeKinds) {
      kinds[edgeIndex] = kind;

      if (kind === 'signals') {
        signalised[node.index] = true;
      }
    }
  }

  const clocks: SignalClock[] = [];
  const clockIndexByNode = new Array<number>(network.nodes.length).fill(-1);
  const groupByEdge = new Array<0 | 1>(network.edges.length).fill(0);

  const clusters = signalClusters(network, signalised);
  const clusterOf = new Array<number>(network.nodes.length).fill(-1);
  clusters.forEach((cluster, order) => {
    for (const nodeIndex of cluster) {
      clusterOf[nodeIndex] = order;
    }
  });

  for (const edge of network.edges) {
    const cluster = clusterOf[edge.toIndex] ?? -1;

    if (cluster >= 0 && clusterOf[edge.fromIndex] === cluster && edge.length < clusterEdgeMetres && kinds[edge.index] === 'signals') {
      kinds[edge.index] = 'none';
    }
  }

  for (const cluster of clusters) {
    const root = network.nodes[cluster[0] ?? -1];

    if (!root) {
      continue;
    }

    const approaches = cluster.flatMap((nodeIndex) => incomingEdges(network, nodeIndex)).filter((edge) => kinds[edge.index] === 'signals');
    const groups = phaseGroups(approaches);
    approaches.forEach((approach, order) => {
      groupByEdge[approach.index] = groups[order] ?? 0;
    });

    for (const nodeIndex of cluster) {
      clockIndexByNode[nodeIndex] = clocks.length;
    }

    clocks.push(clockForNode(root, cycle, yellow));
  }

  const controls: ApproachControl[] = network.edges.map((edge) => {
    const kind = kinds[edge.index] ?? 'none';
    const endRadius = junctions.endZone[edge.index] ?? 0;
    const startRadius = junctions.startZone[edge.index] ?? 0;
    const reserved = junctions.reserve[edge.toIndex] === true;

    if (!reserved) {
      return {
        kind: 'none',
        stopDistance: Number.POSITIVE_INFINITY,
        rearStopLimit: Number.POSITIVE_INFINITY,
        phaseGroup: 0,
        endBoxRadius: endRadius,
        startBoxRadius: startRadius,
      };
    }

    const stopDistance = Math.max(0.3, edge.length - endRadius);

    return {
      kind,
      stopDistance,
      rearStopLimit: holdRearDistance(stopDistance),
      phaseGroup: kind === 'signals' ? (groupByEdge[edge.index] ?? 0) : 0,
      endBoxRadius: endRadius,
      startBoxRadius: startRadius,
    };
  });
  const intersectionsRuntime: IntersectionRuntime[] = network.nodes.map((node) => ({
    nodeId: node.id,
    nodeIndex: node.index,
    boxRadius: junctions.reserve[node.index] ? (junctions.boxRadius[node.index] ?? 0) : 0,
    approachEdges: node.incoming.slice(),
    clockIndex: clockIndexByNode[node.index] ?? -1,
    reserve: junctions.reserve[node.index] === true,
    junction: junctions.junction[node.index] === true,
  }));
  const heads = buildHeads(network, controls, clockIndexByNode);
  const signalNodes = network.nodes.filter((node) => signalised[node.index]).map((node) => ({ x: node.x, y: node.y }));

  return { controls, clocks, intersections: intersectionsRuntime, heads, signalNodes, junctions };
}

export function readIntersectionHints(data: object): readonly IntersectionHint[] | undefined {
  const record = data as { intersections?: readonly IntersectionHint[] };

  if (!Array.isArray(record.intersections)) {
    return undefined;
  }

  return record.intersections;
}

function resolveApproachKinds(
  network: RoadNetwork,
  node: NodeGeometry,
  hint: IntersectionHint['control'] | undefined,
  names: readonly string[] | undefined,
): Map<number, ApproachKind> {
  const result = new Map<number, ApproachKind>();
  const approaches = incomingEdges(network, node.index);
  const touching = touchingEdgeIndices(node)
    .map((edgeIndex) => network.edges[edgeIndex])
    .filter((edge): edge is EdgeGeometry => edge !== undefined);
  const setAll = (kind: ApproachKind): Map<number, ApproachKind> => {
    for (const approach of approaches) {
      result.set(approach.index, kind);
    }

    return result;
  };

  if (approaches.length === 0 || undirectedRoadCount(network, node) < 3 || !hasTwoRoads(touching, names)) {
    return setAll('none');
  }

  if (hint === 'signals' || hint === 'none') {
    return setAll(hint);
  }

  if (hint === 'stop' || hint === 'yield') {
    const ranks = touching.map((edge) => highwayRank[edge.highway] ?? 0);
    const top = Math.max(...ranks);
    const allEqual = ranks.every((rank) => rank === top);

    for (const approach of approaches) {
      const rank = highwayRank[approach.highway] ?? 0;
      result.set(approach.index, allEqual || rank < top ? hint : 'none');
    }

    return result;
  }

  if (touching.every((edge) => majorHighways.has(edge.highway))) {
    return setAll('signals');
  }

  const anyMajor = touching.some((edge) => majorHighways.has(edge.highway));

  for (const approach of approaches) {
    result.set(approach.index, anyMajor && majorHighways.has(approach.highway) ? 'none' : 'stop');
  }

  return result;
}

function hasTwoRoads(touching: readonly EdgeGeometry[], names: readonly string[] | undefined): boolean {
  if (!names) {
    return true;
  }

  const distinct = new Set<string>();

  for (const edge of touching) {
    const name = names[edge.index] ?? '';
    distinct.add(name === '' ? `#${edge.oppositeIndex < 0 ? edge.index : Math.min(edge.index, edge.oppositeIndex)}` : name);
  }

  return distinct.size >= 2;
}

function signalClusters(network: RoadNetwork, signalised: readonly boolean[]): number[][] {
  const parent = network.nodes.map((node) => node.index);
  const find = (index: number): number => {
    let current = index;

    while (parent[current] !== current) {
      current = parent[current] ?? current;
    }

    return current;
  };

  for (const edge of network.edges) {
    if (edge.length < clusterEdgeMetres && signalised[edge.fromIndex] && signalised[edge.toIndex]) {
      const first = find(edge.fromIndex);
      const second = find(edge.toIndex);

      if (first !== second) {
        parent[Math.max(first, second)] = Math.min(first, second);
      }
    }
  }

  const clusters = new Map<number, number[]>();

  for (const node of network.nodes) {
    if (!signalised[node.index]) {
      continue;
    }

    const root = find(node.index);
    const list = clusters.get(root);

    if (list) {
      list.push(node.index);
    } else {
      clusters.set(root, [node.index]);
    }
  }

  return [...clusters.values()];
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

function clockForNode(node: NodeGeometry, cycle: number, yellow: number): SignalClock {
  const overhead = 2 * (yellow + allRedSeconds);
  const green = Math.max(2, (cycle - overhead) / 2);
  const total = green * 2 + overhead;

  return {
    nodeId: node.id,
    nodeIndex: node.index,
    cycle: total,
    offset: ((hashNode(node.id) % 100000) / 100000) * total,
    green0: green,
    green1: green,
    yellow,
    allRed: allRedSeconds,
    singlePhase: false,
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
