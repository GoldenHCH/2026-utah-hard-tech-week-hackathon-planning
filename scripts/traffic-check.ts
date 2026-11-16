import { readFileSync } from 'node:fs';
import { performance } from 'node:perf_hooks';
import { travelLaneOffsets } from '../src/autonomy/lanes';
import { buildRoadGraph } from '../src/integration/world-to-road-graph';
import { createTrafficSystem } from '../src/simulation/traffic/index';
import type { ExternalVehicle, NpcVehicleState, SignalHeadState, SignalPhase, TrafficSystem } from '../src/simulation/traffic/index';
import type { WorldData, WorldEdge } from '../src/simulation/types';
import { World } from '../src/simulation/world';

interface CheckResult {
  name: string;
  passed: boolean;
  details: string;
}

interface Sample {
  edgeId: number;
  distance: number;
  speed: number;
  x: number;
  y: number;
}

interface EdgeShape {
  edge: WorldEdge;
  xs: number[];
  ys: number[];
  cumulative: number[];
  length: number;
  offsets: number[];
}

interface RunStats {
  collisions: number;
  hardDecel: number;
  worstDecel: number;
  backward: number;
  poseJumps: number;
  laneSamples: number;
  laneChecked: number;
  worstLane: number;
  redEntries: number;
  redCrossings: number;
  unresolvedCrossings: number;
  wallSeconds: number;
  phaseBits: Map<number, number>;
  hash: string;
}

const simSeconds = 600;
const collisionMetres = 2;
const centreAheadMetres = 1.35;
const frontBumperMetres = 3.5;
const laneToleranceMetres = 0.3;
const laneCheckClearanceMetres = 15;
const hardDecelLimit = 9;
const maxSpeedMps = 13.5;
const maxAccelMps2 = 1.5;
const maxBrakeMps2 = 9;
const maxRespawns = 2;
const worldPath = new URL('../public/data/slc-world.json', import.meta.url);
const world = new World(JSON.parse(readFileSync(worldPath, 'utf8')) as WorldData);
const graph = buildRoadGraph(world);
const shapes = new Map<number, EdgeShape>();
const results: CheckResult[] = [];
const started = performance.now();

for (const roadEdge of graph.edges) {
  const edge = world.edgeById(Number(roadEdge.id));
  const xs = edge.points.map((point) => point[0]);
  const ys = edge.points.map((point) => point[1]);
  const cumulative = [0];

  for (let index = 1; index < xs.length; index += 1) {
    cumulative.push((cumulative[index - 1] ?? 0) + Math.hypot((xs[index] ?? 0) - (xs[index - 1] ?? 0), (ys[index] ?? 0) - (ys[index - 1] ?? 0)));
  }

  shapes.set(edge.id, { edge, xs, ys, cumulative, length: cumulative[cumulative.length - 1] ?? 0, offsets: travelLaneOffsets(roadEdge) });
}

function record(name: string, passed: boolean, details: string): void {
  results.push({ name, passed, details });
  console.log(`${passed ? 'PASS' : 'FAIL'}  ${name}  ${details}`);
}

function shapeOf(edgeId: number): EdgeShape {
  const shape = shapes.get(edgeId);

  if (!shape) {
    throw new Error(`unknown edge ${edgeId}`);
  }

  return shape;
}

function centreline(shape: EdgeShape, distance: number): { x: number; y: number; heading: number } {
  const clamped = Math.min(shape.length, Math.max(0, distance));

  for (let index = 1; index < shape.xs.length; index += 1) {
    const end = shape.cumulative[index] ?? 0;

    if (clamped > end && index < shape.xs.length - 1) {
      continue;
    }

    const start = shape.cumulative[index - 1] ?? 0;
    const x0 = shape.xs[index - 1] ?? 0;
    const y0 = shape.ys[index - 1] ?? 0;
    const x1 = shape.xs[index] ?? x0;
    const y1 = shape.ys[index] ?? y0;
    const fraction = end - start < 1e-9 ? 0 : (clamped - start) / (end - start);

    return { x: x0 + (x1 - x0) * fraction, y: y0 + (y1 - y0) * fraction, heading: Math.atan2(y1 - y0, x1 - x0) };
  }

  return { x: shape.xs[0] ?? 0, y: shape.ys[0] ?? 0, heading: 0 };
}

function lanePoint(shape: EdgeShape, distance: number, offset: number): { x: number; y: number; heading: number } {
  const centre = centreline(shape, distance);

  return { x: centre.x + Math.sin(centre.heading) * offset, y: centre.y - Math.cos(centre.heading) * offset, heading: centre.heading };
}

function project(shape: EdgeShape, x: number, y: number): number {
  let best = 0;
  let bestLateral = Number.POSITIVE_INFINITY;

  for (let index = 1; index < shape.xs.length; index += 1) {
    const x0 = shape.xs[index - 1] ?? 0;
    const y0 = shape.ys[index - 1] ?? 0;
    const dx = (shape.xs[index] ?? x0) - x0;
    const dy = (shape.ys[index] ?? y0) - y0;
    const span = dx * dx + dy * dy;
    const fraction = span < 1e-9 ? 0 : Math.min(1, Math.max(0, ((x - x0) * dx + (y - y0) * dy) / span));
    const lateral = Math.hypot(x - x0 - dx * fraction, y - y0 - dy * fraction);

    if (lateral < bestLateral) {
      bestLateral = lateral;
      best = (shape.cumulative[index - 1] ?? 0) + Math.sqrt(span) * fraction;
    }
  }

  return best;
}

function centreOf(vehicle: { x: number; y: number; heading: number }): { x: number; y: number } {
  return { x: vehicle.x + Math.cos(vehicle.heading) * centreAheadMetres, y: vehicle.y + Math.sin(vehicle.heading) * centreAheadMetres };
}

function stopLinesFrom(heads: readonly SignalHeadState[]): Map<number, { line: number; kind: SignalHeadState['kind']; headId: number }> {
  const lines = new Map<number, { line: number; kind: SignalHeadState['kind']; headId: number }>();

  for (const head of heads) {
    lines.set(head.approachEdgeId, { line: project(shapeOf(head.approachEdgeId), head.x, head.y), kind: head.kind, headId: head.id });
  }

  return lines;
}

function phaseTimeline(cycleSeconds: number): Map<number, SignalPhase[]> {
  const shadow = createTrafficSystem(world, { seed: 1, vehicleCount: 0, cycleSeconds });
  const timeline = new Map<number, SignalPhase[]>();

  for (let step = 0; step <= simSeconds * 10 + 25; step += 1) {
    for (const head of shadow.signals()) {
      if (head.kind === 'signal') {
        const list = timeline.get(head.id) ?? [];
        list.push(head.phase);
        timeline.set(head.id, list);
      }
    }

    shadow.step(0.1, []);
  }

  return timeline;
}

function phaseAtTime(timeline: Map<number, SignalPhase[]>, headId: number, seconds: number): SignalPhase {
  const list = timeline.get(headId);

  return list?.[Math.max(0, Math.round(seconds * 10))] ?? 'off';
}

function redThroughout(timeline: Map<number, SignalPhase[]>, headId: number, from: number, to: number): boolean {
  for (let tick = Math.floor(from * 10); tick <= Math.ceil(to * 10); tick += 1) {
    if (phaseAtTime(timeline, headId, tick / 10) !== 'red') {
      return false;
    }
  }

  return true;
}

function crossingWindow(ahead: number, behind: number, v0: number, v1: number, dt: number): { from: number; to: number } {
  const earliest = Math.max(ahead / maxSpeedMps, (-v0 + Math.sqrt(v0 * v0 + 2 * maxAccelMps2 * ahead)) / maxAccelMps2);
  const tail = Math.max(behind / maxSpeedMps, (-v1 + Math.sqrt(v1 * v1 + 2 * maxBrakeMps2 * behind)) / maxBrakeMps2);
  const latest = dt - tail;

  return earliest <= latest ? { from: earliest, to: latest } : { from: latest, to: earliest };
}

function redEntryFor(
  before: Sample,
  after: Sample,
  dt: number,
  t0: number,
  lines: Map<number, { line: number; kind: SignalHeadState['kind']; headId: number }>,
  timeline: Map<number, SignalPhase[]>,
  stats: { red: number; crossings: number; unresolved: number },
): void {
  const stop = lines.get(before.edgeId);

  if (!stop || stop.kind !== 'signal') {
    return;
  }

  const threshold = Math.max(0.3, stop.line - frontBumperMetres);

  if (before.distance >= threshold - 0.05) {
    return;
  }

  let total: number;

  if (after.edgeId === before.edgeId) {
    if (after.distance <= threshold + 0.05) {
      return;
    }

    total = after.distance - before.distance;
  } else {
    const shape = shapeOf(before.edgeId);
    const next = world.edgeById(after.edgeId);

    if (next.from !== shape.edge.to) {
      stats.unresolved += 1;

      return;
    }

    total = shape.length - before.distance + after.distance;
  }

  stats.crossings += 1;
  const ahead = threshold - before.distance;
  const window = crossingWindow(ahead, Math.max(0, total - ahead), before.speed, after.speed, dt);

  if (redThroughout(timeline, stop.headId, t0 + window.from, t0 + window.to)) {
    stats.red += 1;
  }
}

function sample(vehicle: NpcVehicleState): Sample {
  return { edgeId: vehicle.edgeId, distance: vehicle.distanceAlongEdge, speed: vehicle.speed, x: vehicle.x, y: vehicle.y };
}

function countCollisions(vehicles: readonly NpcVehicleState[], externals: readonly ExternalVehicle[]): { npc: number; external: number; ids: number[] } {
  const centres = vehicles.map(centreOf);
  let npc = 0;
  let external = 0;
  const ids: number[] = [];

  for (let left = 0; left < centres.length; left += 1) {
    const a = centres[left];

    if (!a) {
      continue;
    }

    for (let right = left + 1; right < centres.length; right += 1) {
      const b = centres[right];

      if (b && Math.abs(a.x - b.x) < collisionMetres && Math.abs(a.y - b.y) < collisionMetres && Math.hypot(a.x - b.x, a.y - b.y) < collisionMetres) {
        npc += 1;
      }
    }

    for (const taxi of externals) {
      const c = centreOf(taxi);

      if (Math.hypot(a.x - c.x, a.y - c.y) < collisionMetres) {
        external += 1;
        ids.push(vehicles[left]?.id ?? -1);
      }
    }
  }

  return { npc, external, ids };
}

function laneError(vehicle: NpcVehicleState): number | null {
  const shape = shapeOf(vehicle.edgeId);

  if (vehicle.distanceAlongEdge < laneCheckClearanceMetres || vehicle.distanceAlongEdge > shape.length - laneCheckClearanceMetres) {
    return null;
  }

  const offset = shape.offsets[vehicle.laneIndex];

  if (offset === undefined) {
    return Number.POSITIVE_INFINITY;
  }

  const expected = lanePoint(shape, vehicle.distanceAlongEdge, offset);

  return Math.hypot(vehicle.x - expected.x, vehicle.y - expected.y);
}

function referenceJump(before: Sample, after: Sample, laneIndex: number): number {
  if (before.edgeId !== after.edgeId) {
    return 0;
  }

  const shape = shapeOf(after.edgeId);
  const offset = shape.offsets[laneIndex] ?? 0;
  const start = lanePoint(shape, before.distance, offset);
  const end = lanePoint(shape, after.distance, offset);

  return Math.max(0, Math.hypot(end.x - start.x, end.y - start.y) - Math.abs(after.distance - before.distance));
}

function hashState(system: TrafficSystem): string {
  let hash = 2166136261;

  for (const vehicle of system.vehicles()) {
    for (const value of [vehicle.x, vehicle.y, vehicle.speed, vehicle.edgeId, vehicle.laneIndex, vehicle.distanceAlongEdge]) {
      const text = value.toFixed(9);

      for (let index = 0; index < text.length; index += 1) {
        hash = Math.imul(hash ^ text.charCodeAt(index), 16777619) >>> 0;
      }
    }
  }

  return hash.toString(16);
}

function runFleet(dt: number, vehicleCount: number, timeline: Map<number, SignalPhase[]>): RunStats {
  const system = createTrafficSystem(world, { seed: 1, vehicleCount });
  const lines = stopLinesFrom(system.signals());
  const steps = Math.round(simSeconds / dt);
  const red = { red: 0, crossings: 0, unresolved: 0 };
  const stats: RunStats = {
    collisions: 0,
    hardDecel: 0,
    worstDecel: 0,
    backward: 0,
    poseJumps: 0,
    laneSamples: 0,
    laneChecked: 0,
    worstLane: 0,
    redEntries: 0,
    redCrossings: 0,
    unresolvedCrossings: 0,
    wallSeconds: 0,
    phaseBits: new Map<number, number>(),
    hash: '',
  };
  let previous = system.vehicles().map(sample);

  for (let step = 0; step < steps; step += 1) {
    for (const head of system.signals()) {
      if (head.kind === 'signal') {
        const bit = head.phase === 'red' ? 1 : head.phase === 'yellow' ? 2 : head.phase === 'green' ? 4 : 0;
        stats.phaseBits.set(head.id, (stats.phaseBits.get(head.id) ?? 0) | bit);
      }
    }

    const clock = performance.now();
    system.step(dt, []);
    stats.wallSeconds += (performance.now() - clock) / 1000;
    const vehicles = system.vehicles();
    stats.collisions += countCollisions(vehicles, []).npc;

    vehicles.forEach((vehicle, index) => {
      const before = previous[index];

      if (!before) {
        return;
      }

      const after = sample(vehicle);
      const jump = Math.hypot(after.x - before.x, after.y - before.y);
      const respawned = jump > Math.max(before.speed, after.speed) * dt * 1.6 + 1.5 + referenceJump(before, after, vehicle.laneIndex);

      if (respawned) {
        stats.poseJumps += 1;

        return;
      }

      const decel = (before.speed - after.speed) / dt;
      stats.worstDecel = Math.max(stats.worstDecel, decel);

      if (decel > hardDecelLimit) {
        stats.hardDecel += 1;
      }

      if (after.edgeId === before.edgeId && after.distance < before.distance - 0.01) {
        stats.backward += 1;
      }

      redEntryFor(before, after, dt, step * dt, lines, timeline, red);
      const error = laneError(vehicle);
      stats.laneSamples += 1;

      if (error !== null) {
        stats.laneChecked += 1;
        stats.worstLane = Math.max(stats.worstLane, error);
      }
    });
    previous = vehicles.map(sample);
  }

  stats.redEntries = red.red;
  stats.redCrossings = red.crossings;
  stats.unresolvedCrossings = red.unresolved;
  stats.hash = hashState(system);
  const metrics = system.metrics();
  const label = `dt ${dt.toFixed(1)}`;
  const cycled = [...stats.phaseBits.values()].filter((bits) => bits === 7).length;
  record(`${label} all-pairs collisions`, stats.collisions === 0, `${stats.collisions} centre pairs under ${collisionMetres} m over ${steps} steps`);
  record(
    `${label} lane centre vs autonomy`,
    stats.worstLane <= laneToleranceMetres && stats.laneChecked > stats.laneSamples * 0.35,
    `worst ${stats.worstLane.toFixed(3)} m over ${stats.laneChecked}/${stats.laneSamples} samples ${laneCheckClearanceMetres} m clear of edge ends`,
  );
  record(`${label} pose continuity`, stats.poseJumps <= metrics.stuckRespawnCount + metrics.deadEndRespawnCount, `${stats.poseJumps} jumps, ${metrics.stuckRespawnCount + metrics.deadEndRespawnCount} respawns`);
  record(`${label} hard braking`, stats.hardDecel === 0, `${stats.hardDecel} steps over ${hardDecelLimit} m/s^2, worst ${stats.worstDecel.toFixed(2)} m/s^2, ${metrics.emergencyBrakeCount} flagged emergencies`);
  record(`${label} backward jumps`, stats.backward === 0, `${stats.backward}`);
  record(`${label} red-light entries`, stats.redEntries === 0 && stats.redCrossings > 100, `${stats.redEntries} of ${stats.redCrossings} stop-line crossings (${stats.unresolvedCrossings} multi-edge skipped)`);
  record(`${label} stuck respawns`, metrics.stuckRespawnCount <= maxRespawns, `${metrics.stuckRespawnCount} stuck, ${metrics.deadEndRespawnCount} dead-end`);
  record(`${label} wall time`, stats.wallSeconds < 5, `${stats.wallSeconds.toFixed(2)} s for ${simSeconds} s with ${vehicleCount} cars`);
  record(`${label} signal cycling`, cycled === stats.phaseBits.size && cycled > 0, `${cycled}/${stats.phaseBits.size} heads showed red, yellow and green`);

  return stats;
}

function checkContract(): void {
  const system = createTrafficSystem(world, { seed: 1, vehicleCount: 120 });
  const vehicles = system.vehicles();
  const signalNodes = new Map<number, { x: number; y: number }>();

  for (const head of system.signals()) {
    if (head.kind === 'signal') {
      const node = world.nodeById(head.nodeId);
      signalNodes.set(node.id, { x: node.x, y: node.y });
    }
  }

  let nearest = Number.POSITIVE_INFINITY;

  for (const vehicle of vehicles) {
    for (const node of signalNodes.values()) {
      nearest = Math.min(nearest, Math.hypot(vehicle.x - node.x, vehicle.y - node.y));
    }
  }

  const byLane = new Map<string, number[]>();

  for (const vehicle of vehicles) {
    const key = `${vehicle.edgeId}:${vehicle.laneIndex}`;
    byLane.set(key, [...(byLane.get(key) ?? []), vehicle.distanceAlongEdge]);
  }

  let tight = 0;

  for (const list of byLane.values()) {
    list.sort((first, second) => first - second);

    for (let index = 1; index < list.length; index += 1) {
      if ((list[index] ?? 0) - (list[index - 1] ?? 0) < 15) {
        tight += 1;
      }
    }
  }

  const badBody = vehicles.filter((vehicle) => vehicle.bodyType < 0 || vehicle.bodyType > 5 || vehicle.colorIndex < 0 || vehicle.colorIndex > 11).length;
  const first = system.vehicles()[0];
  system.step(0.5, []);
  const later = system.vehicles()[0];
  const frozen = first !== undefined && Object.isFrozen(first) && Object.isFrozen(system.vehicles());
  const detached = first !== later && first?.distanceAlongEdge !== undefined;

  record('fleet size', vehicles.length === 120, `${vehicles.length} vehicles`);
  record('spawn clearance', nearest >= 60, `${nearest.toFixed(1)} m from the nearest signalised node`);
  record('spawn gaps', tight === 0, `${tight} same-lane pairs under 15 m`);
  record('body contract', badBody === 0, `${badBody} out of range`);
  record('readonly snapshots', frozen && detached, `frozen ${frozen}, detached from later steps ${detached}`);
  record(
    'signal and stop heads',
    system.signals().some((head) => head.kind === 'signal') && system.signals().some((head) => head.kind === 'stop'),
    `${system.signals().filter((head) => head.kind === 'signal').length} signal, ${system.signals().filter((head) => head.kind === 'stop').length} stop`,
  );
}

function checkDeterminism(firstHash: string): void {
  const second = createTrafficSystem(world, { seed: 1, vehicleCount: 120 });

  for (let step = 0; step < simSeconds * 10; step += 1) {
    second.step(0.1, []);
  }

  const resetSystem = createTrafficSystem(world, { seed: 5, vehicleCount: 120 });
  resetSystem.step(20, []);
  resetSystem.reset(1);
  const fresh = createTrafficSystem(world, { seed: 1, vehicleCount: 120 });
  record('deterministic 600 s', hashState(second) === firstHash, `${firstHash} vs ${hashState(second)}`);
  record('reset equals fresh', hashState(resetSystem) === hashState(fresh), `${hashState(resetSystem)} vs ${hashState(fresh)}`);
}

function checkQueriesDoNotMutate(): void {
  const quiet = createTrafficSystem(world, { seed: 3, vehicleCount: 120 });
  const busy = createTrafficSystem(world, { seed: 3, vehicleCount: 120 });
  const edgeIds = graph.edges.slice(0, 60).map((edge) => Number(edge.id));

  for (let step = 0; step < 600; step += 1) {
    quiet.step(0.1, []);
    busy.step(0.1, []);

    for (const edgeId of edgeIds) {
      busy.lookAhead({ edgeIds: [edgeId], edgeId, distanceAlongEdge: 1, laneOffsetMeters: shapeOf(edgeId).offsets[0] ?? 0, horizonMeters: 80 });
    }

    busy.vehicles();
    busy.signals();
  }

  record('queries do not mutate', hashState(quiet) === hashState(busy), `${hashState(quiet)} vs ${hashState(busy)}`);
}

function checkLeadAccuracy(): void {
  const system = createTrafficSystem(world, { seed: 1, vehicleCount: 140 });
  let checks = 0;
  let misses = 0;

  for (let step = 0; step < 3000; step += 1) {
    system.step(0.1, []);

    if (step % 100 !== 0) {
      continue;
    }

    const byLane = new Map<string, NpcVehicleState[]>();

    for (const vehicle of system.vehicles()) {
      const key = `${vehicle.edgeId}:${vehicle.laneIndex}`;
      byLane.set(key, [...(byLane.get(key) ?? []), vehicle]);
    }

    for (const group of byLane.values()) {
      group.sort((first, second) => first.distanceAlongEdge - second.distanceAlongEdge);
      const follower = group[0];
      const leader = group[1];

      if (!follower || !leader || leader.distanceAlongEdge - follower.distanceAlongEdge > 60 || laneError(follower) === null || laneError(leader) === null) {
        continue;
      }

      const gap = leader.distanceAlongEdge - follower.distanceAlongEdge;
      const result = system.lookAhead({
        edgeIds: [follower.edgeId],
        edgeId: follower.edgeId,
        distanceAlongEdge: follower.distanceAlongEdge,
        laneOffsetMeters: shapeOf(follower.edgeId).offsets[follower.laneIndex] ?? 0,
        horizonMeters: gap + 15,
      });
      checks += 1;

      if (!result.leadVehicle || Math.abs(result.leadVehicle.distance - gap) > 0.5 || Math.abs(result.leadVehicle.speed - leader.speed) > 0.3) {
        misses += 1;
      }
    }
  }

  record('look-ahead lead (rear axle to rear axle)', checks >= 20 && misses === 0, `${misses} misses of ${checks}`);
}

function twoWayStopApproaches(system: TrafficSystem): { edgeId: number; line: number }[] {
  const heads = system.signals();
  const headed = new Set(heads.map((head) => head.approachEdgeId));
  const found: { edgeId: number; line: number }[] = [];
  const seenNodes = new Set<number>();

  for (const head of heads) {
    if (head.kind !== 'stop' || seenNodes.has(head.nodeId)) {
      continue;
    }

    const priority = world.incomingEdges(head.nodeId).some((edge) => !headed.has(edge.id));
    const shape = shapeOf(head.approachEdgeId);
    const line = project(shape, head.x, head.y);

    if (priority && shape.length > line + 4) {
      found.push({ edgeId: head.approachEdgeId, line });
      seenNodes.add(head.nodeId);
    }
  }

  return found;
}

function checkParkedRobotaxis(): void {
  const system = createTrafficSystem(world, { seed: 1, vehicleCount: 140 });
  const parked: ExternalVehicle[] = twoWayStopApproaches(system)
    .slice(0, 18)
    .map((approach) => {
      const shape = shapeOf(approach.edgeId);
      const pose = lanePoint(shape, Math.min(shape.length - 0.1, approach.line + 3), shape.offsets[0] ?? 0);

      return { id: `parked-${approach.edgeId}`, x: pose.x, y: pose.y, heading: pose.heading, speed: 0, length: 4.5, width: 1.8 };
    });
  const passed = new Set<number>();
  let samples = 0;

  for (let step = 0; step < simSeconds * 10; step += 1) {
    system.step(0.1, parked);
    const hits = countCollisions(system.vehicles(), parked);
    samples += hits.external;
    hits.ids.forEach((id) => passed.add(id));
  }

  record(
    'parked robotaxis at two-way stops',
    parked.length >= 15 && samples === 0,
    `${parked.length} parked, ${samples} centre samples under ${collisionMetres} m, ${passed.size} NPCs through; ${system.metrics().stuckRespawnCount} blocked NPCs respawned`,
  );
}

interface TaxiRoute {
  edgeIds: number[];
  signals: number;
  stops: number;
}

function buildTaxiRoute(system: TrafficSystem): TaxiRoute {
  const heads = system.signals();
  const kindByEdge = new Map(heads.map((head) => [head.approachEdgeId, head.kind]));
  let rngState = 12345;
  const random = (): number => {
    rngState = (Math.imul(rngState, 1103515245) + 12345) >>> 0;

    return rngState / 4294967296;
  };
  let best: TaxiRoute = { edgeIds: [], signals: 0, stops: 0 };

  for (let attempt = 0; attempt < 200; attempt += 1) {
    const signalEdges = heads.filter((head) => head.kind === 'signal');
    const start = signalEdges[Math.floor(random() * signalEdges.length)];

    if (!start) {
      continue;
    }

    const route = [start.approachEdgeId];
    let signals = 0;
    let stops = 0;
    let length = 0;

    while (length < 3500 && route.length < 400) {
      const current = world.edgeById(route[route.length - 1] ?? 0);
      const kind = kindByEdge.get(current.id);
      signals += kind === 'signal' ? 1 : 0;
      stops += kind === 'stop' ? 1 : 0;
      length += current.length;
      const options = world.outgoingEdges(current.to).filter((edge) => edge.id !== current.oppositeEdgeId);

      if (options.length === 0) {
        break;
      }

      const preferred = options.filter((edge) => kindByEdge.has(edge.id));
      const pool = preferred.length > 0 && random() < 0.6 ? preferred : options;
      const next = pool[Math.floor(random() * pool.length)];

      if (!next) {
        break;
      }

      route.push(next.id);
    }

    const score = signals + 3 * Math.min(stops, 3);

    if (score > best.signals + 3 * Math.min(best.stops, 3)) {
      best = { edgeIds: route, signals, stops };
    }
  }

  return best;
}

function checkMovingRobotaxi(dt: number, timeline: Map<number, SignalPhase[]>): void {
  const system = createTrafficSystem(world, { seed: 2, vehicleCount: 140 });
  const route = buildTaxiRoute(system);
  const lines = stopLinesFrom(system.signals());
  const kerb = route.edgeIds.map((edgeId) => {
    const offsets = shapeOf(edgeId).offsets;

    return offsets[offsets.length - 1] ?? 0;
  });
  const blend = (index: number): number => Math.min(6, shapeOf(route.edgeIds[index] ?? 0).length * 0.45);
  const taxiPose = (index: number, distance: number): { x: number; y: number; heading: number } => {
    const shape = shapeOf(route.edgeIds[index] ?? 0);
    const offset = kerb[index] ?? 0;
    const endBlend = index + 1 < route.edgeIds.length ? blend(index) : 0;
    const startBlend = index > 0 ? blend(index) : 0;

    if (endBlend > 0 && distance > shape.length - endBlend) {
      const nextShape = shapeOf(route.edgeIds[index + 1] ?? 0);
      const nextBlend = blend(index + 1);

      return bezier(lanePoint(shape, shape.length - endBlend, offset), lanePoint(nextShape, nextBlend, kerb[index + 1] ?? 0), (distance - shape.length + endBlend) / (endBlend + nextBlend));
    }

    if (startBlend > 0 && distance < startBlend) {
      const previousShape = shapeOf(route.edgeIds[index - 1] ?? 0);
      const previousBlend = blend(index - 1);
      const previousEnd = Math.min(previousBlend, previousShape.length * 0.45);

      return bezier(lanePoint(previousShape, previousShape.length - previousEnd, kerb[index - 1] ?? 0), lanePoint(shape, startBlend, offset), (previousEnd + distance) / (previousEnd + startBlend));
    }

    return lanePoint(shape, distance, offset);
  };
  let index = 0;
  let distance = 5;
  let speed = 0;
  let collisions = 0;
  let stopApproaches = 0;
  let realStops = 0;
  let rolledStops = 0;
  let clearedAfterStop = 0;
  let signalPassages = 0;
  let redPassages = 0;
  let yields = 0;
  let travelled = 0;
  let stalledFor = 0;
  let worstStall = 0;
  let laps = 0;
  let sawStopSign = false;
  let dwellAtLine = 0;
  const hitIds = new Set<number>();

  for (let step = 0; step < Math.round(simSeconds / dt); step += 1) {
    const edgeId = route.edgeIds[index] ?? 0;
    const shape = shapeOf(edgeId);
    const pose = taxiPose(index, distance);
    const taxi: ExternalVehicle = { id: 'robotaxi', x: pose.x, y: pose.y, heading: pose.heading, speed, length: 4.5, width: 1.8 };
    system.step(dt, [taxi]);
    const hits = countCollisions(system.vehicles(), [taxi]);
    collisions += hits.external;
    hits.ids.forEach((id) => hitIds.add(id));
    const view = system.lookAhead({ edgeIds: route.edgeIds.slice(index), edgeId, distanceAlongEdge: distance, laneOffsetMeters: kerb[index] ?? 0, horizonMeters: 90 });
    const stop = lines.get(edgeId);

    if (view.stopReason === 'stop-sign' && stop?.kind === 'stop') {
      sawStopSign = true;
    }

    if (view.stopReason === 'yield') {
      yields += 1;
    }

    let acceleration = Math.min(1.5, (12 - speed) / 2);
    const mustStop =
      view.stopReason === 'red' ||
      view.stopReason === 'stop-sign' ||
      view.stopReason === 'yield' ||
      (view.stopReason === 'yellow' && view.stopLineDistance !== null && speed * speed > 0 && (speed * speed) / (2 * Math.max(0.1, view.stopLineDistance - frontBumperMetres)) < 4);

    if (mustStop && view.stopLineDistance !== null) {
      const gap = view.stopLineDistance - frontBumperMetres - 0.3;
      acceleration = Math.min(acceleration, gap <= 0.05 ? -speed / dt : speed > Math.sqrt(3 * gap) ? -(speed * speed) / (2 * gap) : (Math.sqrt(3 * gap) - speed) / 1);
    }

    if (view.leadVehicle) {
      const netGap = Math.max(0.3, view.leadVehicle.distance - 4.5);
      const desired = 2 + Math.max(0, speed * 1.5 + (speed * (speed - view.leadVehicle.speed)) / (2 * Math.sqrt(3)));
      acceleration = Math.min(acceleration, 1.5 * (1 - (speed / 12) ** 4 - (desired / netGap) ** 2));
    }

    const heading = taxiPose(index, Math.min(shape.length, distance + 8)).heading;

    if (Math.abs(Math.atan2(Math.sin(heading - pose.heading), Math.cos(heading - pose.heading))) > 0.4) {
      acceleration = Math.min(acceleration, (6 - speed) / 1.5);
    }

    acceleration = Math.max(-7, Math.min(1.5, acceleration));
    const newSpeed = Math.max(0, speed + acceleration * dt);
    const moved = ((speed + newSpeed) / 2) * dt;
    const before: Sample = { edgeId, distance, speed, x: pose.x, y: pose.y };

    if (stop?.kind === 'stop') {
      const rear = stop.line - frontBumperMetres;
      const nearLine = distance >= rear - 2.5 && distance <= stop.line + 0.5 && speed < 0.2;
      dwellAtLine = nearLine ? dwellAtLine + dt : distance < rear - 2.5 ? 0 : dwellAtLine;
    }

    speed = newSpeed;
    distance += moved;
    travelled += moved;
    stalledFor = speed < 0.2 ? stalledFor + dt : 0;
    worstStall = Math.max(worstStall, stalledFor);

    if (stop && distance >= stop.line - frontBumperMetres && before.distance < stop.line - frontBumperMetres) {
      if (stop.kind === 'stop') {
        stopApproaches += 1;

        if (dwellAtLine >= 1) {
          realStops += 1;
        } else {
          rolledStops += 1;
        }

        const stillHeld = view.stopReason === 'stop-sign' && (view.stopLineDistance ?? Number.POSITIVE_INFINITY) <= stop.line - before.distance + 1;

        if (dwellAtLine >= 1 && !stillHeld) {
          clearedAfterStop += 1;
        }
      } else {
        signalPassages += 1;
      }
    }

    while (distance >= shape.length) {
      const red = { red: 0, crossings: 0, unresolved: 0 };

      if (index + 1 >= route.edgeIds.length) {
        index = 0;
        distance = 5;
        speed = 0;
        laps += 1;
        break;
      }

      distance -= shape.length;
      index += 1;
      dwellAtLine = 0;
      redEntryFor(before, { edgeId: route.edgeIds[index] ?? 0, distance, speed, x: 0, y: 0 }, dt, step * dt, lines, timeline, red);
      redPassages += red.red;
      break;
    }

    if (stop?.kind === 'signal' && distance < shape.length) {
      const red = { red: 0, crossings: 0, unresolved: 0 };
      redEntryFor(before, { edgeId, distance, speed, x: 0, y: 0 }, dt, step * dt, lines, timeline, red);
      redPassages += red.red;
    }

  }

  const label = `moving robotaxi dt ${dt.toFixed(1)}`;
  record(`${label} collisions`, collisions === 0, `${collisions} centre samples under ${collisionMetres} m (${hitIds.size} NPCs), ${(travelled / 1000).toFixed(2)} km driven, ${laps} laps`);
  record(`${label} signals obeyed`, signalPassages >= 3 && redPassages === 0, `${signalPassages} signal stop lines passed, ${redPassages} on red, ${yields} yield samples`);
  record(
    `${label} stop signs`,
    !sawStopSign || (stopApproaches > 0 && rolledStops === 0 && clearedAfterStop === realStops),
    `${stopApproaches} stop lines passed, ${realStops} after a real stop, ${rolledStops} rolled, ${clearedAfterStop} cleared by look-ahead`,
  );
  record(`${label} keeps moving`, worstStall < 120 && travelled > 1500, `longest stall ${worstStall.toFixed(1)} s`);
}

function bezier(start: { x: number; y: number; heading: number }, end: { x: number; y: number; heading: number }, fraction: number): { x: number; y: number; heading: number } {
  const u = Math.min(1, Math.max(0, fraction));
  const v = 1 - u;
  const reach = Math.hypot(end.x - start.x, end.y - start.y) * 0.45;
  const c0x = start.x + Math.cos(start.heading) * reach;
  const c0y = start.y + Math.sin(start.heading) * reach;
  const c1x = end.x - Math.cos(end.heading) * reach;
  const c1y = end.y - Math.sin(end.heading) * reach;
  const x = v * v * v * start.x + 3 * v * v * u * c0x + 3 * v * u * u * c1x + u * u * u * end.x;
  const y = v * v * v * start.y + 3 * v * v * u * c0y + 3 * v * u * u * c1y + u * u * u * end.y;
  const dx = 3 * v * v * (c0x - start.x) + 6 * v * u * (c1x - c0x) + 3 * u * u * (end.x - c1x);
  const dy = 3 * v * v * (c0y - start.y) + 6 * v * u * (c1y - c0y) + 3 * u * u * (end.y - c1y);

  return { x, y, heading: Math.hypot(dx, dy) > 1e-9 ? Math.atan2(dy, dx) : start.heading };
}

function checkIntersectionHints(): void {
  const data = world.data;
  const rank: Record<string, number> = { primary: 4, secondary: 3, tertiary: 2, unclassified: 1, residential: 0 };
  const roadsAt = (nodeId: number): WorldEdge[] => [...world.incomingEdges(nodeId), ...world.outgoingEdges(nodeId)];
  const roadCount = (nodeId: number): number => new Set(roadsAt(nodeId).map((edge) => Math.min(edge.id, edge.oppositeEdgeId ?? edge.id))).size;
  const mixed = data.nodes.filter((node) => {
    const ranks = roadsAt(node.id).map((edge) => rank[edge.highway] ?? 0);
    const names = new Set(roadsAt(node.id).map((edge) => edge.name));

    return roadCount(node.id) >= 3 && names.size >= 2 && Math.max(...ranks) >= 3 && Math.min(...ranks) <= 1;
  });
  const straight = data.nodes.filter((node) => roadCount(node.id) === 2).slice(0, 20);
  const hinted = new World({
    ...data,
    intersections: [
      ...mixed.map((node) => ({ nodeId: node.id, control: 'stop' as const, source: 'check' })),
      ...straight.map((node) => ({ nodeId: node.id, control: 'signals' as const, source: 'check' })),
    ],
  } as WorldData);
  const system = createTrafficSystem(hinted, { seed: 1, vehicleCount: 0 });
  const heads = system.signals();
  const mixedIds = new Set(mixed.map((node) => node.id));
  const straightIds = new Set(straight.map((node) => node.id));
  let majorStops = 0;
  let minorStops = 0;
  let straightHeads = 0;

  for (const head of heads) {
    if (straightIds.has(head.nodeId)) {
      straightHeads += 1;
    }

    if (head.kind === 'stop' && mixedIds.has(head.nodeId)) {
      const approach = hinted.edgeById(head.approachEdgeId);
      const top = Math.max(...roadsAt(head.nodeId).map((edge) => rank[edge.highway] ?? 0));

      if ((rank[approach.highway] ?? 0) >= top) {
        majorStops += 1;
      } else {
        minorStops += 1;
      }
    }
  }

  record('T1 stop hints split by rank', mixed.length > 0 && majorStops === 0 && minorStops > 0, `${mixed.length} hinted nodes, ${minorStops} minor stop heads, ${majorStops} on the top-ranked road`);
  record('T1 hints need a junction', straightHeads === 0, `${straight.length} two-road nodes hinted as signals, ${straightHeads} heads`);
}

checkContract();
checkIntersectionHints();
const timeline = phaseTimeline(75);
const fine = runFleet(0.1, 120, timeline);
runFleet(2, 120, timeline);
checkDeterminism(fine.hash);
checkQueriesDoNotMutate();
checkLeadAccuracy();
checkParkedRobotaxis();
checkMovingRobotaxi(0.1, timeline);
checkMovingRobotaxi(0.5, timeline);

const totalSeconds = (performance.now() - started) / 1000;
record('total runtime', totalSeconds < 30, `${totalSeconds.toFixed(1)} s`);
const failed = results.filter((result) => !result.passed);

if (failed.length > 0) {
  console.error(`${failed.length} traffic checks failed`);
  process.exit(1);
}

console.log(`${results.length} traffic checks passed`);
