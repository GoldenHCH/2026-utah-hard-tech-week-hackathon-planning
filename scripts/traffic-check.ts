import { readFileSync } from 'node:fs';
import { performance } from 'node:perf_hooks';
import { crossingWidthForApproach, stopLineDistanceMetres } from '../src/simulation/traffic/signals';
import { createTrafficSystem } from '../src/simulation/traffic/index';
import type { NpcVehicleState, SignalHeadState, TrafficSystem } from '../src/simulation/traffic/index';
import type { Point, WorldData, WorldEdge } from '../src/simulation/types';
import { World } from '../src/simulation/world';

interface CheckResult {
  name: string;
  passed: boolean;
  details: string;
}

interface VehicleStamp {
  edgeId: number;
  distance: number;
}

const simSeconds = 600;
const fineStepSeconds = 0.1;
const coarseStepSeconds = 2;
const laneToleranceMetres = 0.3;
const overlapMetres = 3.5;
const maxRespawns = 2;
const fineWallSeconds = 3;
const worldPath = new URL('../public/data/slc-world.json', import.meta.url);

const world = new World(JSON.parse(readFileSync(worldPath, 'utf8')) as WorldData);
const results: CheckResult[] = [];

function record(name: string, passed: boolean, details: string): void {
  results.push({ name, passed, details });
  console.log(`${passed ? 'PASS' : 'FAIL'}  ${name}  ${details}`);
}

function travelOffsets(edge: WorldEdge): number[] {
  if (edge.lanes < 1 || edge.width <= 0) {
    return [edge.oppositeEdgeId === undefined ? 0 : 1.75];
  }

  const laneWidth = edge.width / edge.lanes;
  const firstTravelLane = edge.oppositeEdgeId === undefined ? 0 : Math.ceil(edge.lanes / 2);
  const offsets: number[] = [];

  for (let lane = firstTravelLane; lane < edge.lanes; lane += 1) {
    offsets.push(-edge.width / 2 + laneWidth * (lane + 0.5));
  }

  return offsets.length > 0 ? offsets : [edge.width / 4];
}

function polylineLength(points: readonly Point[]): number {
  let length = 0;

  for (let index = 1; index < points.length; index += 1) {
    const start = points[index - 1];
    const end = points[index];

    if (start && end) {
      length += Math.hypot(end[0] - start[0], end[1] - start[1]);
    }
  }

  return length;
}

function lanePose(edge: WorldEdge, distance: number, laneIndex: number): { x: number; y: number } | undefined {
  const offsets = travelOffsets(edge);
  const offset = offsets[laneIndex];

  if (offset === undefined || edge.points.length === 0) {
    return undefined;
  }

  const length = polylineLength(edge.points);
  const clamped = Math.min(length, Math.max(0, distance));
  let travelled = 0;

  for (let index = 1; index < edge.points.length; index += 1) {
    const start = edge.points[index - 1];
    const end = edge.points[index];

    if (!start || !end) {
      continue;
    }

    const span = Math.hypot(end[0] - start[0], end[1] - start[1]);

    if (travelled + span + 1e-6 < clamped && index < edge.points.length - 1) {
      travelled += span;
      continue;
    }

    const fraction = span < 1e-6 ? 0 : (clamped - travelled) / span;
    const heading = Math.atan2(end[1] - start[1], end[0] - start[0]);
    const x = start[0] + (end[0] - start[0]) * fraction;
    const y = start[1] + (end[1] - start[1]) * fraction;

    return {
      x: x + Math.sin(heading) * offset,
      y: y - Math.cos(heading) * offset,
    };
  }

  const last = edge.points[edge.points.length - 1];

  if (!last) {
    return undefined;
  }

  return { x: last[0], y: last[1] };
}

function edgesTouching(edge: WorldEdge): { index: number; oppositeIndex: number; width: number }[] {
  const touching: { index: number; oppositeIndex: number; width: number }[] = [];
  const seen = new Set<number>();

  for (const other of [...world.incomingEdges(edge.to), ...world.outgoingEdges(edge.to)]) {
    if (seen.has(other.id)) {
      continue;
    }

    seen.add(other.id);
    touching.push({ index: other.id, oppositeIndex: other.oppositeEdgeId ?? -1, width: other.width });
  }

  return touching;
}

function signalStopLines(signals: readonly SignalHeadState[]): Map<number, number> {
  const lines = new Map<number, number>();

  for (const head of signals) {
    if (head.kind !== 'signal' || lines.has(head.approachEdgeId)) {
      continue;
    }

    const edge = world.edgeById(head.approachEdgeId);
    const crossing = crossingWidthForApproach(
      { index: edge.id, oppositeIndex: edge.oppositeEdgeId ?? -1, width: edge.width },
      edgesTouching(edge),
    );
    lines.set(edge.id, stopLineDistanceMetres(polylineLength(edge.points), crossing));
  }

  return lines;
}

function nearestSignalMetres(system: TrafficSystem): number {
  const nodes = new Map<number, { x: number; y: number }>();

  for (const head of system.signals()) {
    if (head.kind !== 'signal' || nodes.has(head.nodeId)) {
      continue;
    }

    const node = world.nodeById(head.nodeId);
    nodes.set(node.id, { x: node.x, y: node.y });
  }

  let nearest = Number.POSITIVE_INFINITY;

  for (const vehicle of system.vehicles()) {
    for (const node of nodes.values()) {
      nearest = Math.min(nearest, Math.hypot(vehicle.x - node.x, vehicle.y - node.y));
    }
  }

  return nearest;
}

function sameLaneGapsUnder(vehicles: readonly NpcVehicleState[], gapMetres: number): number {
  const groups = new Map<string, number[]>();

  for (const vehicle of vehicles) {
    const key = `${vehicle.edgeId}:${vehicle.laneIndex}`;
    const group = groups.get(key);

    if (group) {
      group.push(vehicle.distanceAlongEdge);
    } else {
      groups.set(key, [vehicle.distanceAlongEdge]);
    }
  }

  let tight = 0;

  for (const distances of groups.values()) {
    distances.sort((first, second) => first - second);

    for (let index = 1; index < distances.length; index += 1) {
      const previous = distances[index - 1] ?? 0;
      const current = distances[index] ?? previous;

      if (current - previous < gapMetres) {
        tight += 1;
      }
    }
  }

  return tight;
}

function sameLaneOverlaps(vehicles: readonly NpcVehicleState[]): number {
  const groups = new Map<string, NpcVehicleState[]>();

  for (const vehicle of vehicles) {
    const key = `${vehicle.edgeId}:${vehicle.laneIndex}`;
    const group = groups.get(key);

    if (group) {
      group.push(vehicle);
    } else {
      groups.set(key, [vehicle]);
    }
  }

  let overlaps = 0;

  for (const group of groups.values()) {
    for (let left = 0; left < group.length; left += 1) {
      const first = group[left];

      if (!first) {
        continue;
      }

      for (let right = left + 1; right < group.length; right += 1) {
        const second = group[right];

        if (second && Math.hypot(first.x - second.x, first.y - second.y) < overlapMetres) {
          overlaps += 1;
        }
      }
    }
  }

  return overlaps;
}

function maxLaneError(vehicles: readonly NpcVehicleState[]): number {
  let worst = 0;

  for (const vehicle of vehicles) {
    const edge = world.edgeById(vehicle.edgeId);
    const expected = lanePose(edge, vehicle.distanceAlongEdge, vehicle.laneIndex);

    if (!expected || !Number.isFinite(vehicle.x) || !Number.isFinite(vehicle.y) || vehicle.speed < 0) {
      return Number.POSITIVE_INFINITY;
    }

    worst = Math.max(worst, Math.hypot(vehicle.x - expected.x, vehicle.y - expected.y));
  }

  return worst;
}

function checkContract(system: TrafficSystem): void {
  const vehicles = system.vehicles();
  const signals = system.signals();
  const badBody = vehicles.filter((vehicle) => vehicle.bodyType < 0 || vehicle.bodyType > 5 || vehicle.colorIndex < 0 || vehicle.colorIndex > 11);
  const signalClearance = nearestSignalMetres(system);
  const tightSpawns = sameLaneGapsUnder(vehicles, 15);

  record('fleet size', vehicles.length === 120, `${vehicles.length} vehicles`);
  record('spawn clearance', signalClearance >= 60, `${signalClearance.toFixed(1)} m from a signal`);
  record('spawn gaps', tightSpawns === 0, `${tightSpawns} pairs under 15 m`);
  record('body contract', badBody.length === 0, `${badBody.length} out of range`);
  record('signal heads', signals.some((head) => head.kind === 'signal'), `${signals.filter((head) => head.kind === 'signal').length} signal heads`);
  record('stop heads', signals.some((head) => head.kind === 'stop'), `${signals.filter((head) => head.kind === 'stop').length} stop heads`);
  record(
    'stop-line formula',
    Math.abs(stopLineDistanceMetres(100, 14) - 91.5) < 1e-6,
    `100 m approach across 14 m is ${stopLineDistanceMetres(100, 14).toFixed(2)} m`,
  );
}

function checkDeterminism(): void {
  const first = createTrafficSystem(world, { seed: 1, vehicleCount: 120 });
  const second = createTrafficSystem(world, { seed: 1, vehicleCount: 120 });
  const firstVehicles = first.vehicles();
  const secondVehicles = second.vehicles();
  let mismatches = 0;

  for (let index = 0; index < firstVehicles.length; index += 1) {
    const left = firstVehicles[index];
    const right = secondVehicles[index];

    if (!left || !right || left.x !== right.x || left.y !== right.y || left.edgeId !== right.edgeId || left.laneIndex !== right.laneIndex) {
      mismatches += 1;
    }
  }

  first.step(1, []);
  second.step(1, []);

  for (let index = 0; index < first.vehicles().length; index += 1) {
    const left = first.vehicles()[index];
    const right = second.vehicles()[index];

    if (!left || !right || left.x !== right.x || left.speed !== right.speed || left.edgeId !== right.edgeId) {
      mismatches += 1;
    }
  }

  first.reset(1);
  const resetVehicles = first.vehicles();
  const fresh = createTrafficSystem(world, { seed: 1, vehicleCount: 120 }).vehicles();

  for (let index = 0; index < resetVehicles.length; index += 1) {
    const left = resetVehicles[index];
    const right = fresh[index];

    if (!left || !right || left.x !== right.x || left.edgeId !== right.edgeId) {
      mismatches += 1;
    }
  }

  record('deterministic seed', mismatches === 0, `${mismatches} mismatches`);
}

function checkLookAhead(): void {
  const system = createTrafficSystem(world, { seed: 1, vehicleCount: 40 });
  const stopHead = system.signals().find((head) => head.kind === 'stop');

  if (!stopHead) {
    record('look-ahead stop memory', false, 'no stop head');

    return;
  }

  const edge = world.edgeById(stopHead.approachEdgeId);
  const offsets = travelOffsets(edge);
  const offset = offsets[0] ?? 0;
  const crossing = crossingWidthForApproach(
    { index: edge.id, oppositeIndex: edge.oppositeEdgeId ?? -1, width: edge.width },
    edgesTouching(edge),
  );
  const stopDistance = stopLineDistanceMetres(polylineLength(edge.points), crossing);
  const pose = lanePose(edge, Math.max(0.2, stopDistance - 1), 0);

  if (!pose) {
    record('look-ahead stop memory', false, 'could not place the querier');

    return;
  }

  const heading = Math.atan2(pose.y - (lanePose(edge, Math.max(0, stopDistance - 2), 0)?.y ?? pose.y), pose.x - (lanePose(edge, Math.max(0, stopDistance - 2), 0)?.x ?? pose.x));
  const external = { id: 'taxi', x: pose.x, y: pose.y, heading, speed: 0, length: 4.5, width: 1.8 };
  system.step(0.1, [external]);
  const before = system.lookAhead({
    edgeIds: [edge.id],
    edgeId: edge.id,
    distanceAlongEdge: Math.max(0.2, stopDistance - 1),
    laneOffsetMeters: offset,
    horizonMeters: 40,
  });
  system.step(1.2, [external]);
  const after = system.lookAhead({
    edgeIds: [edge.id],
    edgeId: edge.id,
    distanceAlongEdge: Math.max(0.2, stopDistance - 1),
    laneOffsetMeters: offset,
    horizonMeters: 40,
  });
  record(
    'look-ahead stop memory',
    before.stopReason === 'stop-sign' && after.stopReason !== 'stop-sign',
    `before ${before.stopReason ?? 'clear'} after ${after.stopReason ?? 'clear'}`,
  );
}

function runScenario(dt: number, wallLimitSeconds: number, sampleRedEntries: boolean): void {
  const system = createTrafficSystem(world, { seed: 1, vehicleCount: 120 });
  const stopLines = signalStopLines(system.signals());
  const steps = Math.round(simSeconds / dt);
  let stepMs = 0;
  let worstLane = 0;
  let sampledOverlaps = 0;
  let sampledReds = 0;
  let sawRed = 0;
  let sawGreen = 0;
  let sawYellow = 0;
  const phaseBits = new Map<number, number>();
  let previous = new Map<number, VehicleStamp>();
  let leadChecks = 0;
  let leadMisses = 0;

  for (let step = 0; step < steps; step += 1) {
    const phasesBefore = new Map<number, SignalHeadState['phase']>();

    for (const head of system.signals()) {
      if (head.kind === 'signal') {
        phasesBefore.set(head.approachEdgeId, head.phase);
        phaseBits.set(head.id, (phaseBits.get(head.id) ?? 0) | (head.phase === 'red' ? 1 : head.phase === 'yellow' ? 2 : head.phase === 'green' ? 4 : 0));
      }
    }

    const started = performance.now();
    system.step(dt, []);
    stepMs += performance.now() - started;
    const vehicles = system.vehicles();
    worstLane = Math.max(worstLane, maxLaneError(vehicles));
    sampledOverlaps += sameLaneOverlaps(vehicles);

    if (sampleRedEntries) {
      for (const vehicle of vehicles) {
        const stamp = previous.get(vehicle.id);
        const stop = stopLines.get(vehicle.edgeId);
        const phase = stamp ? phasesBefore.get(stamp.edgeId) : undefined;

        if (stamp && stop !== undefined && phase === 'red' && stamp.edgeId === vehicle.edgeId && stamp.distance < stop - 0.05 && vehicle.distanceAlongEdge >= stop - 0.02) {
          sampledReds += 1;
        }
      }
    }

    if (leadChecks === 0) {
      const probe = probeLead(system, vehicles);

      if (probe !== undefined) {
        leadChecks += 1;
        if (!probe) {
          leadMisses += 1;
        }
      }
    }

    previous = new Map(vehicles.map((vehicle) => [vehicle.id, { edgeId: vehicle.edgeId, distance: vehicle.distanceAlongEdge }]));
  }

  for (const bits of phaseBits.values()) {
    if ((bits & 1) !== 0) {
      sawRed += 1;
    }

    if ((bits & 2) !== 0) {
      sawYellow += 1;
    }

    if ((bits & 4) !== 0) {
      sawGreen += 1;
    }
  }

  const metrics = system.metrics();
  const wallSeconds = stepMs / 1000;
  const label = `dt ${dt.toFixed(1)}`;
  record(`${label} lane error`, worstLane <= laneToleranceMetres, `${worstLane.toFixed(4)} m`);
  record(`${label} sampled overlaps`, sampledOverlaps === 0, `${sampledOverlaps}`);
  record(`${label} internal overlaps`, metrics.sameLaneOverlapCount === 0, `${metrics.sameLaneOverlapCount}`);
  record(`${label} internal red entries`, metrics.redLightEntryCount === 0, `${metrics.redLightEntryCount}`);

  if (sampleRedEntries) {
    record(`${label} sampled red entries`, sampledReds === 0, `${sampledReds}`);
  }

  record(`${label} stuck respawns`, metrics.stuckRespawnCount <= maxRespawns, `${metrics.stuckRespawnCount}`);
  record(`${label} wall time`, wallSeconds < wallLimitSeconds, `${wallSeconds.toFixed(3)} s`);
  record(
    `${label} signal cycle`,
    sawGreen > 0 && sawRed === sawGreen && sawYellow === sawGreen,
    `red heads ${sawRed}, green heads ${sawGreen}, yellow heads ${sawYellow}`,
  );
  record(`${label} look-ahead lead`, leadMisses === 0, leadChecks === 0 ? 'no following pair' : `${leadMisses} misses`);
}

function probeLead(system: TrafficSystem, vehicles: readonly NpcVehicleState[]): boolean | undefined {
  const byLane = new Map<string, NpcVehicleState[]>();

  for (const vehicle of vehicles) {
    const key = `${vehicle.edgeId}:${vehicle.laneIndex}`;
    const group = byLane.get(key);

    if (group) {
      group.push(vehicle);
    } else {
      byLane.set(key, [vehicle]);
    }
  }

  for (const group of byLane.values()) {
    group.sort((first, second) => first.distanceAlongEdge - second.distanceAlongEdge);

    for (let index = 0; index < group.length - 1; index += 1) {
      const follower = group[index];
      const leader = group[index + 1];

      if (!follower || !leader) {
        continue;
      }

      const gap = leader.distanceAlongEdge - follower.distanceAlongEdge;

      if (gap < 8 || gap > 70) {
        continue;
      }

      const edge = world.edgeById(follower.edgeId);
      const offset = travelOffsets(edge)[follower.laneIndex];

      if (offset === undefined) {
        return false;
      }

      const result = system.lookAhead({
        edgeIds: [follower.edgeId],
        edgeId: follower.edgeId,
        distanceAlongEdge: follower.distanceAlongEdge,
        laneOffsetMeters: offset,
        horizonMeters: gap + 15,
      });

      if (!result.leadVehicle) {
        return false;
      }

      return Math.abs(result.leadVehicle.distance - gap) < 1.25 && Math.abs(result.leadVehicle.speed - leader.speed) < 0.05;
    }
  }

  return undefined;
}

checkContract(createTrafficSystem(world, { seed: 1, vehicleCount: 120 }));
checkDeterminism();
checkLookAhead();
runScenario(fineStepSeconds, fineWallSeconds, true);
runScenario(coarseStepSeconds, 6, false);

const failed = results.filter((result) => !result.passed);

if (failed.length > 0) {
  console.error(`${failed.length} traffic checks failed`);
  process.exit(1);
}

console.log(`${results.length} traffic checks passed`);
