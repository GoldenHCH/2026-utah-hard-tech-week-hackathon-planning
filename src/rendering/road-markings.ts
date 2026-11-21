import { Color } from 'three';
import type { BufferGeometry } from 'three';
import { buildRoadNetwork, poseWithOffset, projectOntoEdge, sampleCenterline } from '../simulation/traffic/lanes';
import type { EdgeGeometry, RoadNetwork } from '../simulation/traffic/lanes';
import { buildSignalSystem, readIntersectionHints } from '../simulation/traffic/signals';
import type { SignalSystem } from '../simulation/traffic/signals';
import type { HighwayType, WorldData } from '../simulation/types';
import { World } from '../simulation/world';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';
import { TriangleBuffers } from './triangle-buffers';
import type { IBufferRange } from './triangle-buffers';

export type RoadMarkingCategory = 'laneDashes' | 'centreLines' | 'stopBars';

type CentreMarkingRule = 'one-way' | 'double-yellow' | 'turn-lane' | 'unmarked' | 'narrow';

export interface IRoadMarkings {
  readonly geometry: BufferGeometry;
  readonly ranges: Readonly<Record<RoadMarkingCategory, IBufferRange>>;
  readonly triangleCount: number;
  readonly vertexCount: number;
}

interface IMarkingNetwork {
  readonly network: RoadNetwork;
  readonly signals: SignalSystem;
}

interface IInterval {
  start: number;
  end: number;
}

interface IMarkingZone {
  readonly roadKey: number;
  readonly centreX: number;
  readonly centreY: number;
  readonly reach: number;
  readonly contains: (x: number, y: number) => boolean;
}

interface ILaneLine {
  readonly category: 'laneDashes' | 'centreLines';
  readonly offset: number;
  readonly halfWidth: number;
  readonly color: Color;
  readonly broken: boolean;
}

export const ROAD_MARKINGS_MEASURE_NAME = 'veylo-road-markings';
const CENTRE_LINE_MINIMUM_ROAD_WIDTH_METRES = 6.1;
const TWO_LANE_CENTRE_LINE_HIGHWAYS: ReadonlySet<HighwayType> = new Set<HighwayType>(['tertiary', 'secondary', 'primary']);
const STOP_BAR_DEPTH_METRES = 0.4;

const LANE_MARKING_HEIGHT = 0.07;
const DASH_LENGTH_METRES = 3;
const DASH_PERIOD_METRES = 9;
const MINIMUM_DASH_METRES = 1;
const MINIMUM_SOLID_METRES = 0.2;
const WHITE_LINE_HALF_WIDTH = 0.08;
const YELLOW_LINE_WIDTH_METRES = 0.15;
const YELLOW_LINE_GAP_METRES = 0.15;
const YELLOW_PAIR_CENTRE_SPACING = (YELLOW_LINE_WIDTH_METRES + YELLOW_LINE_GAP_METRES) / 2;
const MINIMUM_MITER_DOT = 0.35;
const SIGNAL_CYCLE_SECONDS = 75;
const SIGNAL_YELLOW_SECONDS = 3;
const STATION_EPSILON_METRES = 1e-4;
const ZONE_CLEARANCE_STEP_METRES = 0.25;

const WHITE_MARKING_COLOR = new Color(0xc9c9bf);
const YELLOW_MARKING_COLOR = new Color(0xd9a821);

const markingNetworkByWorld = new WeakMap<WorldData, IMarkingNetwork>();

function markingNetworkFor(world: WorldData): IMarkingNetwork {
  const cached = markingNetworkByWorld.get(world);

  if (cached) {
    return cached;
  }

  const startMark = `${ROAD_MARKINGS_MEASURE_NAME}-start`;
  performance.mark(startMark);
  const network = buildRoadNetwork(new World(world));
  const signals = buildSignalSystem(
    network,
    readIntersectionHints(world),
    SIGNAL_CYCLE_SECONDS,
    SIGNAL_YELLOW_SECONDS,
    world.edges.map((edge) => edge.name),
  );
  performance.measure(ROAD_MARKINGS_MEASURE_NAME, startMark);
  performance.clearMarks(startMark);
  const built = { network, signals };
  markingNetworkByWorld.set(world, built);

  return built;
}

function centreMarkingRule(oneWay: boolean, laneCount: number, width: number, highway: HighwayType): CentreMarkingRule {
  if (oneWay) {
    return 'one-way';
  }

  if (width < CENTRE_LINE_MINIMUM_ROAD_WIDTH_METRES) {
    return 'narrow';
  }

  if (laneCount >= 4 && laneCount % 2 === 0) {
    return 'double-yellow';
  }

  if (laneCount >= 3) {
    return 'turn-lane';
  }

  if (laneCount === 2 && TWO_LANE_CENTRE_LINE_HIGHWAYS.has(highway)) {
    return 'double-yellow';
  }

  return 'unmarked';
}

function laneLinesFor(edge: EdgeGeometry): ILaneLine[] {
  const rule = centreMarkingRule(edge.oneWay, edge.laneCount, edge.width, edge.highway);

  if (rule === 'narrow' || edge.laneCount < 1) {
    return [];
  }

  const laneWidth = edge.width / edge.laneCount;
  const dividerOffset = (divider: number): number => -edge.width / 2 + divider * laneWidth;
  const turnLane = Math.floor(edge.laneCount / 2);
  const centreDividers = new Set<number>();
  const lines: ILaneLine[] = [];
  const yellow = (offset: number, broken: boolean): ILaneLine => ({
    category: 'centreLines',
    offset,
    halfWidth: YELLOW_LINE_WIDTH_METRES / 2,
    color: YELLOW_MARKING_COLOR,
    broken,
  });

  if (rule === 'double-yellow') {
    centreDividers.add(edge.laneCount / 2);
    lines.push(yellow(-YELLOW_PAIR_CENTRE_SPACING, false), yellow(YELLOW_PAIR_CENTRE_SPACING, false));
  } else if (rule === 'turn-lane') {
    centreDividers.add(turnLane).add(turnLane + 1);

    for (const side of [-1, 1]) {
      const boundary = (side * laneWidth) / 2;
      lines.push(yellow(boundary + side * YELLOW_PAIR_CENTRE_SPACING, false), yellow(boundary - side * YELLOW_PAIR_CENTRE_SPACING, true));
    }
  } else if (rule === 'unmarked') {
    centreDividers.add(edge.laneCount / 2);
  }

  for (let divider = 1; divider < edge.laneCount; divider++) {
    if (!centreDividers.has(divider)) {
      lines.push({ category: 'laneDashes', offset: dividerOffset(divider), halfWidth: WHITE_LINE_HALF_WIDTH, color: WHITE_MARKING_COLOR, broken: true });
    }
  }

  return lines;
}

function stopBarCovers(signals: SignalSystem, edge: EdgeGeometry): boolean {
  const kind = signals.controls[edge.index]?.kind;

  return kind === 'signals' || kind === 'stop';
}

function arrivalTrim(signals: SignalSystem, arriving: EdgeGeometry | undefined): number {
  if (!arriving) {
    return 0;
  }

  const control = signals.controls[arriving.index];

  if (!control) {
    return 0;
  }

  return Number.isFinite(control.stopDistance) ? arriving.length - control.stopDistance : control.endBoxRadius;
}

function nodeTrim(signals: SignalSystem, nodeIndex: number, arriving: EdgeGeometry | undefined, leaving: EdgeGeometry | undefined): number {
  const barTrim = arriving && stopBarCovers(signals, arriving) ? arrivalTrim(signals, arriving) : 0;

  if (signals.junctions.junction[nodeIndex] !== true) {
    return Math.max(0, barTrim);
  }

  const leavingTrim = leaving ? (signals.controls[leaving.index]?.startBoxRadius ?? 0) : 0;

  return Math.max(0, barTrim, arrivalTrim(signals, arriving), leavingTrim);
}

function roadEndTrim(network: RoadNetwork, signals: SignalSystem, road: EdgeGeometry, atStart: boolean): number {
  const opposite = network.edges[road.oppositeIndex];

  return atStart ? nodeTrim(signals, road.fromIndex, opposite, road) : nodeTrim(signals, road.toIndex, road, opposite);
}

function roadKey(edge: EdgeGeometry): number {
  return edge.oppositeIndex < 0 ? edge.index : Math.min(edge.index, edge.oppositeIndex);
}

function markingZones(network: RoadNetwork, signals: SignalSystem): IMarkingZone[] {
  const zones: IMarkingZone[] = [];

  for (const road of network.edges) {
    if (!isDrawnRoad(network, road)) {
      continue;
    }

    for (const atStart of [true, false]) {
      const node = network.nodes[atStart ? road.fromIndex : road.toIndex];
      const trim = roadEndTrim(network, signals, road, atStart);

      if (!node || signals.junctions.junction[node.index] !== true || trim <= 0) {
        continue;
      }

      zones.push({
        roadKey: roadKey(road),
        centreX: node.x,
        centreY: node.y,
        reach: Math.hypot(trim, road.width / 2),
        contains: (x, y) => {
          const projection = projectOntoEdge(road, x, y);
          const along = atStart ? projection.distance : road.length - projection.distance;
          const pastRoadEnd =
            (projection.distance <= 1e-6 || projection.distance >= road.length - 1e-6) && projection.lateral > Math.abs(projection.offset) + 1e-3;

          return !pastRoadEnd && along < trim && projection.lateral < road.width / 2;
        },
      });
    }
  }

  for (const crossing of signals.junctions.crossings) {
    for (const entry of crossing.entries) {
      const edge = network.edges[entry.edge];

      if (!edge) {
        continue;
      }

      zones.push({
        roadKey: roadKey(edge),
        centreX: crossing.x,
        centreY: crossing.y,
        reach: Math.hypot((entry.exit - entry.enter) / 2, edge.width / 2) + Math.abs((entry.exit + entry.enter) / 2 - projectOntoEdge(edge, crossing.x, crossing.y).distance),
        contains: (x, y) => {
          const projection = projectOntoEdge(edge, x, y);

          return projection.distance > entry.enter && projection.distance < entry.exit && projection.lateral < edge.width / 2;
        },
      });
    }
  }

  return zones;
}

function lineEndBlocked(edge: EdgeGeometry, distance: number, lineEdges: readonly number[], zones: readonly IMarkingZone[]): boolean {
  return lineEdges.some((offset) => {
    const point = poseWithOffset(edge, distance, offset);

    return zones.some((zone) => Math.hypot(point.x - zone.centreX, point.y - zone.centreY) <= zone.reach && zone.contains(point.x, point.y));
  });
}

function clearOfOtherZones(edge: EdgeGeometry, interval: IInterval, lines: readonly ILaneLine[], zones: readonly IMarkingZone[]): IInterval | null {
  const lineEdges = lines.flatMap((line) => [line.offset - line.halfWidth, line.offset + line.halfWidth]);
  let start = interval.start;
  let end = interval.end;

  while (start < end && lineEndBlocked(edge, start, lineEdges, zones)) {
    start += ZONE_CLEARANCE_STEP_METRES;
  }

  while (end > start && lineEndBlocked(edge, end, lineEdges, zones)) {
    end -= ZONE_CLEARANCE_STEP_METRES;
  }

  return end - start >= MINIMUM_SOLID_METRES ? { start, end } : null;
}

function zonesNear(edge: EdgeGeometry, zones: readonly IMarkingZone[]): IMarkingZone[] {
  const minimumX = Math.min(...edge.pointX);
  const maximumX = Math.max(...edge.pointX);
  const minimumY = Math.min(...edge.pointY);
  const maximumY = Math.max(...edge.pointY);
  const centreX = (minimumX + maximumX) / 2;
  const centreY = (minimumY + maximumY) / 2;
  const radius = Math.hypot(maximumX - minimumX, maximumY - minimumY) / 2 + edge.width / 2;
  const key = roadKey(edge);

  return zones.filter((zone) => zone.roadKey !== key && Math.hypot(zone.centreX - centreX, zone.centreY - centreY) <= zone.reach + radius);
}

function subtractInterval(intervals: IInterval[], cut: IInterval): IInterval[] {
  const remaining: IInterval[] = [];

  for (const interval of intervals) {
    if (cut.end <= interval.start || cut.start >= interval.end) {
      remaining.push(interval);
      continue;
    }

    if (cut.start > interval.start) {
      remaining.push({ start: interval.start, end: cut.start });
    }

    if (cut.end < interval.end) {
      remaining.push({ start: cut.end, end: interval.end });
    }
  }

  return remaining;
}

function paintedIntervals(
  network: RoadNetwork,
  signals: SignalSystem,
  edge: EdgeGeometry,
  lines: readonly ILaneLine[],
  zones: readonly IMarkingZone[],
): IInterval[] {
  const opposite = network.edges[edge.oppositeIndex];
  const startTrim = roadEndTrim(network, signals, edge, true);
  const endTrim = roadEndTrim(network, signals, edge, false);
  let intervals: IInterval[] = [{ start: startTrim, end: edge.length - endTrim }];

  for (const crossing of signals.junctions.crossings) {
    for (const entry of crossing.entries) {
      if (entry.edge === edge.index) {
        intervals = subtractInterval(intervals, { start: entry.enter, end: entry.exit });
      } else if (opposite && entry.edge === opposite.index) {
        intervals = subtractInterval(intervals, { start: opposite.length - entry.exit, end: opposite.length - entry.enter });
      }
    }
  }

  const nearby = zonesNear(edge, zones);

  return intervals
    .filter((interval) => interval.end - interval.start >= MINIMUM_SOLID_METRES)
    .map((interval) => clearOfOtherZones(edge, interval, lines, nearby))
    .filter((interval): interval is IInterval => interval !== null);
}

function segmentNormal(edge: EdgeGeometry, segmentEnd: number): [number, number] {
  const deltaX = (edge.pointX[segmentEnd] ?? 0) - (edge.pointX[segmentEnd - 1] ?? 0);
  const deltaY = (edge.pointY[segmentEnd] ?? 0) - (edge.pointY[segmentEnd - 1] ?? 0);
  const length = Math.hypot(deltaX, deltaY) || 1;

  return [deltaY / length, -deltaX / length];
}

function addStation(
  buffers: TriangleBuffers,
  x: number,
  y: number,
  normalX: number,
  normalY: number,
  innerOffset: number,
  outerOffset: number,
  color: Color,
): [number, number] {
  const inner = buffers.addVertex(
    sceneXFromWorld(x + normalX * innerOffset),
    LANE_MARKING_HEIGHT,
    sceneZFromWorld(y + normalY * innerOffset),
    color,
  );
  const outer = buffers.addVertex(
    sceneXFromWorld(x + normalX * outerOffset),
    LANE_MARKING_HEIGHT,
    sceneZFromWorld(y + normalY * outerOffset),
    color,
  );

  return [inner, outer];
}

function addEndStation(
  buffers: TriangleBuffers,
  edge: EdgeGeometry,
  distance: number,
  innerOffset: number,
  outerOffset: number,
  color: Color,
): [number, number] {
  const inside = Math.min(Math.max(distance, 0), edge.length);
  const center = sampleCenterline(edge, inside);
  const directionX = Math.cos(center.heading);
  const directionY = Math.sin(center.heading);
  const overshoot = distance - inside;

  return addStation(
    buffers,
    center.x + directionX * overshoot,
    center.y + directionY * overshoot,
    directionY,
    -directionX,
    innerOffset,
    outerOffset,
    color,
  );
}

function appendStrip(
  buffers: TriangleBuffers,
  edge: EdgeGeometry,
  startDistance: number,
  endDistance: number,
  innerOffset: number,
  outerOffset: number,
  color: Color,
): void {
  let [previousInner, previousOuter] = addEndStation(buffers, edge, startDistance, innerOffset, outerOffset, color);
  const connect = (inner: number, outer: number): void => {
    buffers.addUpFacingTriangle(previousInner, previousOuter, outer);
    buffers.addUpFacingTriangle(previousInner, outer, inner);
    previousInner = inner;
    previousOuter = outer;
  };

  for (let pointIndex = 1; pointIndex < edge.pointX.length - 1; pointIndex++) {
    const vertexDistance = edge.cumulative[pointIndex] ?? 0;

    if (vertexDistance <= startDistance + STATION_EPSILON_METRES) {
      continue;
    }

    if (vertexDistance >= endDistance - STATION_EPSILON_METRES) {
      break;
    }

    const incoming = segmentNormal(edge, pointIndex);
    const outgoing = segmentNormal(edge, pointIndex + 1);
    let miterX = incoming[0] + outgoing[0];
    let miterY = incoming[1] + outgoing[1];
    const miterLength = Math.hypot(miterX, miterY);

    if (miterLength < 1e-6) {
      miterX = outgoing[0];
      miterY = outgoing[1];
    } else {
      miterX /= miterLength;
      miterY /= miterLength;
    }

    const miterScale = 1 / Math.max(miterX * outgoing[0] + miterY * outgoing[1], MINIMUM_MITER_DOT);
    const [inner, outer] = addStation(
      buffers,
      edge.pointX[pointIndex] ?? 0,
      edge.pointY[pointIndex] ?? 0,
      miterX * miterScale,
      miterY * miterScale,
      innerOffset,
      outerOffset,
      color,
    );
    connect(inner, outer);
  }

  const [lastInner, lastOuter] = addEndStation(buffers, edge, endDistance, innerOffset, outerOffset, color);
  connect(lastInner, lastOuter);
}

function appendLine(buffers: TriangleBuffers, edge: EdgeGeometry, interval: IInterval, line: ILaneLine): void {
  const innerOffset = line.offset - line.halfWidth;
  const outerOffset = line.offset + line.halfWidth;

  if (!line.broken) {
    appendStrip(buffers, edge, interval.start, interval.end, innerOffset, outerOffset, line.color);

    return;
  }

  for (let dashStart = interval.start; dashStart < interval.end; dashStart += DASH_PERIOD_METRES) {
    const dashEnd = Math.min(dashStart + DASH_LENGTH_METRES, interval.end);

    if (dashEnd - dashStart >= MINIMUM_DASH_METRES) {
      appendStrip(buffers, edge, dashStart, dashEnd, innerOffset, outerOffset, line.color);
    }
  }
}

function stopBarInnerOffset(edge: EdgeGeometry): number {
  if (edge.oneWay) {
    return -edge.width / 2;
  }

  if (edge.laneCount < 2) {
    return 0;
  }

  return Math.ceil(edge.laneCount / 2) * (edge.width / edge.laneCount) - edge.width / 2;
}

function appendStopBar(buffers: TriangleBuffers, edge: EdgeGeometry, stopDistance: number): void {
  const nearEdge = Math.min(Math.max(stopDistance, 0), Math.max(edge.length, 0));
  appendStrip(buffers, edge, nearEdge, nearEdge + STOP_BAR_DEPTH_METRES, stopBarInnerOffset(edge), edge.width / 2, WHITE_MARKING_COLOR);
}

function isDrawnRoad(network: RoadNetwork, edge: EdgeGeometry): boolean {
  const opposite = network.edges[edge.oppositeIndex];

  return !opposite || edge.id < opposite.id;
}

export function buildRoadMarkings(world: WorldData): IRoadMarkings {
  const { network, signals } = markingNetworkFor(world);
  const laneDashes = new TriangleBuffers();
  const centreLines = new TriangleBuffers();
  const stopBars = new TriangleBuffers();
  const zones = markingZones(network, signals);

  for (const edge of network.edges) {
    if (!isDrawnRoad(network, edge) || edge.pointX.length < 2) {
      continue;
    }

    const lines = laneLinesFor(edge);

    if (lines.length === 0) {
      continue;
    }

    for (const interval of paintedIntervals(network, signals, edge, lines, zones)) {
      for (const line of lines) {
        appendLine(line.category === 'centreLines' ? centreLines : laneDashes, edge, interval, line);
      }
    }
  }

  for (const edge of network.edges) {
    const control = signals.controls[edge.index];

    if (control && stopBarCovers(signals, edge) && edge.pointX.length >= 2) {
      appendStopBar(stopBars, edge, control.stopDistance);
    }
  }

  const combined = new TriangleBuffers();
  const ranges: Record<RoadMarkingCategory, IBufferRange> = {
    laneDashes: combined.append(laneDashes),
    centreLines: combined.append(centreLines),
    stopBars: combined.append(stopBars),
  };

  return {
    geometry: combined.toGeometry(),
    ranges,
    triangleCount: combined.triangleCount,
    vertexCount: combined.vertexCount,
  };
}
