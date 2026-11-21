import { readFileSync } from 'node:fs';
import { InstancedMesh, Matrix4, Mesh, Vector3 } from 'three';
import type { BufferGeometry } from 'three';
import { RideSimulation } from '../src/integration/ride-simulation';
import { sceneXFromWorld, sceneZFromWorld } from '../src/rendering/coordinates';
import { buildRoadMarkings, ROAD_MARKINGS_MEASURE_NAME } from '../src/rendering/road-markings';
import { createRoadNetwork } from '../src/rendering/roads';
import type { IBufferRange } from '../src/rendering/triangle-buffers';
import { createTrafficLightStates, syncTrafficLightStates } from '../src/rendering/traffic-light-states';
import { countTrafficLights, createTrafficLightRenderer } from '../src/rendering/traffic-lights';
import type { TrafficLightRenderer } from '../src/rendering/traffic-lights';
import { blendProgress, createNpcPoseBlender, NPC_TRAFFIC_STEP_SECONDS, shortestTurn } from '../src/rendering/vehicles/pose-blend';
import type { NpcVehicleRenderState, TrafficLightRenderState } from '../src/rendering/vehicles/types';
import { buildRoadNetwork, poseWithOffset, projectOntoEdge, sampleCenterline } from '../src/simulation/traffic/lanes';
import type { EdgeGeometry } from '../src/simulation/traffic/lanes';
import { buildSignalSystem, readIntersectionHints } from '../src/simulation/traffic/signals';
import type { WorldData } from '../src/simulation/types';
import { World } from '../src/simulation/world';

interface ICheckRow {
  name: string;
  passed: boolean;
  details: string;
}

const trafficSeed = 7;
const vehicleCounts = [80, 140] as const;
const poseToleranceMeters = 0.001;
const cadenceWarmupFrames = 30;
const cadenceFrames = 60;
const frameSeconds = 1 / 60;
const stepProbeSeconds = 0.005;
const respawnJumpMeters = 30;
const worldPath = new URL('../public/data/slc-world.json', import.meta.url);
const world = new World(JSON.parse(readFileSync(worldPath, 'utf8')) as WorldData);
const rows: ICheckRow[] = [];

function record(name: string, passed: boolean, details: string): void {
  rows.push({ name, passed, details });
}

function meshNamed(renderer: TrafficLightRenderer, name: string): InstancedMesh | null {
  const mesh = renderer.group.children.find((child) => child.name === name);

  return mesh instanceof InstancedMesh ? mesh : null;
}

function misplacedInstances(mesh: InstancedMesh | null, lights: readonly TrafficLightRenderState[]): number {
  if (!mesh) {
    return lights.length;
  }

  const matrix = new Matrix4();
  const translation = new Vector3();
  let misplaced = 0;

  lights.forEach((light, index) => {
    if (index >= mesh.count) {
      misplaced += 1;

      return;
    }

    mesh.getMatrixAt(index, matrix);
    translation.setFromMatrixPosition(matrix);
    const offset = Math.hypot(translation.x - sceneXFromWorld(light.x), translation.z - sceneZFromWorld(light.y));

    if (offset > poseToleranceMeters) {
      misplaced += 1;
    }
  });

  return misplaced;
}

function litCount(lights: readonly TrafficLightRenderState[]): number {
  return lights.filter((light) => light.kind !== 'stop' && light.phase !== 'off').length;
}

function checkTrafficLights(vehicleCount: number): void {
  const simulation = new RideSimulation(world, { traffic: { seed: trafficSeed, vehicleCount } });
  const traffic = simulation.getTraffic();

  if (!traffic) {
    record(`lights ${vehicleCount} NPCs`, false, 'no traffic system');

    return;
  }

  const states = createTrafficLightStates(traffic.signals());
  const signals = states.filter((light) => light.kind !== 'stop');
  const stops = states.filter((light) => light.kind === 'stop');
  const renderer = createTrafficLightRenderer(countTrafficLights(states));
  renderer.update(syncTrafficLightStates(traffic.signals(), states));
  let drawn = renderer.getDrawCounts();
  record(`signal heads drawn, ${vehicleCount} NPCs`, drawn.signals === signals.length, `${drawn.signals} drawn of ${signals.length} in data`);
  record(`stop signs drawn, ${vehicleCount} NPCs`, drawn.stops === stops.length, `${drawn.stops} drawn of ${stops.length} in data`);
  record(`lit lamps, ${vehicleCount} NPCs`, drawn.lamps === litCount(states), `${drawn.lamps} lit of ${litCount(states)} non-off signal heads`);
  const misplacedSignals = misplacedInstances(meshNamed(renderer, 'traffic-signal'), signals);
  const misplacedStops = misplacedInstances(meshNamed(renderer, 'stop-sign'), stops);
  record(`light poses, ${vehicleCount} NPCs`, misplacedSignals === 0 && misplacedStops === 0, `${misplacedSignals} signal and ${misplacedStops} stop instances off their head position`);
  const phasesBefore = states.map((light) => light.phase).join();

  for (let second = 0; second < 40; second += 1) {
    simulation.advance(1);
  }

  renderer.update(syncTrafficLightStates(traffic.signals(), states));
  drawn = renderer.getDrawCounts();
  const phasesChanged = states.map((light) => light.phase).join() !== phasesBefore;
  record(
    `lamps follow phases, ${vehicleCount} NPCs`,
    phasesChanged && drawn.lamps === litCount(states) && drawn.signals === signals.length && drawn.stops === stops.length && drawn.grown === 0,
    `phases changed: ${phasesChanged}, ${drawn.lamps} lit of ${litCount(states)}, grown ${drawn.grown}`,
  );
}

function checkCapacityGuard(): void {
  const simulation = new RideSimulation(world, { traffic: { seed: trafficSeed, vehicleCount: vehicleCounts[0] } });
  const traffic = simulation.getTraffic();

  if (!traffic) {
    record('capacity guard', false, 'no traffic system');

    return;
  }

  const states = createTrafficLightStates(traffic.signals());
  const expected = countTrafficLights(states);
  const renderer = createTrafficLightRenderer({ signals: 1, stops: 1 });
  const originalWarn = console.warn;
  let warnings = 0;
  console.warn = (): void => {
    warnings += 1;
  };
  renderer.update(states);
  console.warn = originalWarn;
  const drawn = renderer.getDrawCounts();
  record(
    'capacity guard grows instead of dropping',
    drawn.signals === expected.signals && drawn.stops === expected.stops && drawn.grown > 0 && warnings > 0,
    `undersized renderer drew ${drawn.signals}/${expected.signals} signals and ${drawn.stops}/${expected.stops} stops after ${drawn.grown} growths, ${warnings} warnings`,
  );
}

function vehicle(id: number, x: number, y: number, heading: number): NpcVehicleRenderState {
  return { id, x, y, heading, bodyType: 0, colorIndex: 0 };
}

function near(value: number | undefined, expected: number, tolerance = 1e-9): boolean {
  return value !== undefined && Math.abs(value - expected) <= tolerance;
}

function checkBlendHelper(): void {
  const step = NPC_TRAFFIC_STEP_SECONDS;
  const blender = createNpcPoseBlender();
  const start = 1000;
  const first = [vehicle(0, 0, 0, 3.1), vehicle(1, 0, 0, 0), vehicle(2, 10, 10, 1)];
  const second = [vehicle(0, 1, 0, -3.1), vehicle(1, 500, 0, 0), vehicle(3, 20, 20, 2)];
  blender.blend(first, 0, start);
  const blended = blender.blend(second, 0.5, start + step + 0.5 * step);
  const moving = blended.find((state) => state.id === 0);
  const respawned = blended.find((state) => state.id === 1);
  const appeared = blended.find((state) => state.id === 3);
  const expectedHeading = 3.1 + shortestTurn(3.1, -3.1) * 0.5;
  record('blend midpoint', near(moving?.x, 0.5) && near(moving?.y, 0), `x ${moving?.x}, y ${moving?.y} (expected 0.5, 0)`);
  record(
    'blend heading wrap',
    near(moving?.heading, expectedHeading) && Math.abs(expectedHeading) > 3,
    `heading ${moving?.heading?.toFixed(4)} between 3.1 and -3.1 (expected ${expectedHeading.toFixed(4)}, not 0)`,
  );
  record('blend respawn snap', near(respawned?.x, 500), `respawned car at x ${respawned?.x} (expected 500, not 250)`);
  record(
    'blend appear and disappear',
    near(appeared?.x, 20) && blended.length === second.length && !blended.some((state) => state.id === 2),
    `new car at x ${appeared?.x}, ${blended.length} cars out, departed car drawn: ${blended.some((state) => state.id === 2)}`,
  );
  const again = blender.blend(second, 0.75, start + step + 0.75 * step);
  record('blend reuses output', again === blended && again[0] === blended[0] && near(again.find((state) => state.id === 0)?.x, 0.75), `same array: ${again === blended}, x ${again.find((state) => state.id === 0)?.x}`);
  record('blend multi-step progress', near(blendProgress(3, 0.5), 2.5 / 3) && blendProgress(1, 0.25) === 0.25 && blendProgress(0, 0.25) === 1, `k=3 f=0.5 -> ${blendProgress(3, 0.5).toFixed(4)}`);
}

function checkStepLength(): void {
  const simulation = new RideSimulation(world, { timeScale: 1, traffic: { seed: trafficSeed, vehicleCount: vehicleCounts[0] } });
  const traffic = simulation.getTraffic();

  if (!traffic) {
    record('traffic step length', false, 'no traffic system');

    return;
  }

  let last = traffic.vehicles();
  const changeTimes: number[] = [];

  for (let tick = 0; tick < 400; tick += 1) {
    simulation.advance(stepProbeSeconds);
    const current = traffic.vehicles();

    if (current !== last) {
      changeTimes.push(simulation.getSnapshot().window.nowSeconds);
      last = current;
    }
  }

  const intervals = changeTimes.slice(1).map((time, index) => time - (changeTimes[index] ?? time));
  const worst = intervals.reduce((largest, interval) => Math.max(largest, Math.abs(interval - NPC_TRAFFIC_STEP_SECONDS)), 0);
  record(
    'traffic step length matches blender',
    intervals.length > 10 && worst < 0.021,
    `${intervals.length} steps, worst |interval - ${NPC_TRAFFIC_STEP_SECONDS}| = ${worst.toFixed(4)} s`,
  );
}

function checkCadence(timeScale: 1 | 5 | 20): void {
  const simulation = new RideSimulation(world, { timeScale, traffic: { seed: trafficSeed, vehicleCount: vehicleCounts[0] } });
  const traffic = simulation.getTraffic();

  if (!traffic) {
    record(`cadence ${timeScale}x`, false, 'no traffic system');

    return;
  }

  const blender = createNpcPoseBlender();
  const previous = new Float64Array(traffic.vehicles().length * 3);
  let changedFrames = 0;
  let largestJump = 0;
  let snaps = 0;

  for (let frame = 0; frame < cadenceWarmupFrames + cadenceFrames; frame += 1) {
    simulation.advance(frameSeconds);
    const blended = blender.blend(traffic.vehicles(), simulation.getTrafficStepFraction(), simulation.getSnapshot().window.nowSeconds);
    let changed = false;

    blended.forEach((state, index) => {
      const offset = index * 3;
      const jump = Math.hypot(state.x - (previous[offset] ?? 0), state.y - (previous[offset + 1] ?? 0));

      if (state.x !== previous[offset] || state.y !== previous[offset + 1] || state.heading !== previous[offset + 2]) {
        changed = true;
      }

      if (frame >= cadenceWarmupFrames && jump > respawnJumpMeters) {
        snaps += 1;
      } else if (frame >= cadenceWarmupFrames) {
        largestJump = Math.max(largestJump, jump);
      }

      previous[offset] = state.x;
      previous[offset + 1] = state.y;
      previous[offset + 2] = state.heading;
    });

    if (frame >= cadenceWarmupFrames && changed) {
      changedFrames += 1;
    }
  }

  const jumpLimit = 13.5 * timeScale * frameSeconds * 1.5 + 0.05;
  record(
    `NPC render cadence ${timeScale}x`,
    changedFrames === cadenceFrames && largestJump <= jumpLimit,
    `poses change on ${changedFrames}/${cadenceFrames} frames at 60 fps, largest per-frame move ${largestJump.toFixed(3)} m (limit ${jumpLimit.toFixed(2)} m), ${snaps} respawn snaps`,
  );
}

const markingBaselineTriangles = 33046;
const markingBaselineVertices = 66092;
const markingGridMetres = 8;
const markingToleranceMetres = 0.01;
const stripeToleranceMetres = 0.03;
const yellowPairSpacingMetres = 0.15;
const yellowStripeWidthMetres = 0.15;
const centreLineMinimumWidthMetres = 6.1;
const centreLineTwoLaneHighways = new Set(['tertiary', 'secondary', 'primary']);
const headCornerToleranceMetres = 0.1;
const barSpanToleranceMetres = 0.05;
const sectionFractions = [0.25, 0.5, 0.75] as const;
const clearanceProbeMetres = 0.3;
const clearanceStepMetres = 0.25;

type ExpectedCentreRule = 'one-way' | 'double 4+ lanes' | 'double 2-lane major' | 'turn lane' | 'unmarked 2-lane local' | 'narrow' | 'unmarked other';

interface IMarkingArrays {
  positions: ArrayLike<number>;
  colors: ArrayLike<number>;
  indices: ArrayLike<number>;
}

interface IStripe {
  centre: number;
  width: number;
  overlapped: boolean;
}

interface IMarkingZone {
  label: string;
  roadKey: number;
  centreX: number;
  centreY: number;
  reach: number;
  inside: (x: number, y: number, tolerance: number) => boolean;
}

interface IPaintedInterval {
  start: number;
  end: number;
}

function markingArrays(geometry: BufferGeometry): IMarkingArrays {
  return {
    positions: geometry.getAttribute('position').array,
    colors: geometry.getAttribute('color').array,
    indices: geometry.getIndex()?.array ?? [],
  };
}

function vertexWorldX(arrays: IMarkingArrays, vertex: number): number {
  return arrays.positions[vertex * 3] ?? 0;
}

function vertexWorldY(arrays: IMarkingArrays, vertex: number): number {
  return -(arrays.positions[vertex * 3 + 2] ?? 0);
}

function isYellowVertex(arrays: IMarkingArrays, vertex: number): boolean {
  const red = arrays.colors[vertex * 3] ?? 0;
  const blue = arrays.colors[vertex * 3 + 2] ?? 0;

  return red > 0.5 && blue < red * 0.5;
}

function gridCellKey(x: number, y: number): string {
  return `${Math.floor(x / markingGridMetres)},${Math.floor(y / markingGridMetres)}`;
}

function addToGrid(grid: Map<string, number[]>, key: string, item: number): void {
  const bucket = grid.get(key);

  if (bucket) {
    bucket.push(item);
  } else {
    grid.set(key, [item]);
  }
}

function gridItemsNear(grid: Map<string, number[]>, x: number, y: number, radius: number): number[] {
  const found = new Set<number>();
  const minimumCellX = Math.floor((x - radius) / markingGridMetres);
  const maximumCellX = Math.floor((x + radius) / markingGridMetres);
  const minimumCellY = Math.floor((y - radius) / markingGridMetres);
  const maximumCellY = Math.floor((y + radius) / markingGridMetres);

  for (let cellX = minimumCellX; cellX <= maximumCellX; cellX += 1) {
    for (let cellY = minimumCellY; cellY <= maximumCellY; cellY += 1) {
      for (const item of grid.get(`${cellX},${cellY}`) ?? []) {
        found.add(item);
      }
    }
  }

  return [...found];
}

function expectedCentreRule(edge: EdgeGeometry): ExpectedCentreRule {
  if (edge.oneWay) {
    return 'one-way';
  }

  if (edge.width < centreLineMinimumWidthMetres) {
    return 'narrow';
  }

  if (edge.laneCount >= 4 && edge.laneCount % 2 === 0) {
    return 'double 4+ lanes';
  }

  if (edge.laneCount >= 3) {
    return 'turn lane';
  }

  if (edge.laneCount === 2) {
    return centreLineTwoLaneHighways.has(edge.highway) ? 'double 2-lane major' : 'unmarked 2-lane local';
  }

  return 'unmarked other';
}

function stripesAcross(arrays: IMarkingArrays, triangleGrid: Map<string, number[]>, edge: EdgeGeometry, distance: number): IStripe[] {
  const centre = sampleCenterline(edge, distance);
  const normalX = Math.sin(centre.heading);
  const normalY = -Math.cos(centre.heading);
  const reach = edge.width / 2;
  const spans: [number, number][] = [];

  for (const triangle of gridItemsNear(triangleGrid, centre.x, centre.y, reach + 1)) {
    let lower = -reach;
    let upper = reach;

    for (let corner = 0; corner < 3 && lower < upper; corner += 1) {
      const first = arrays.indices[triangle * 3 + corner] ?? 0;
      const second = arrays.indices[triangle * 3 + ((corner + 1) % 3)] ?? 0;
      const third = arrays.indices[triangle * 3 + ((corner + 2) % 3)] ?? 0;
      const edgeX = vertexWorldX(arrays, second) - vertexWorldX(arrays, first);
      const edgeY = vertexWorldY(arrays, second) - vertexWorldY(arrays, first);
      const side = (pointX: number, pointY: number): number =>
        edgeX * (pointY - vertexWorldY(arrays, first)) - edgeY * (pointX - vertexWorldX(arrays, first));
      const orientation = Math.sign(side(vertexWorldX(arrays, third), vertexWorldY(arrays, third))) || 1;
      const constant = side(centre.x, centre.y) * orientation;
      const slope = (edgeX * normalY - edgeY * normalX) * orientation;

      if (Math.abs(slope) < 1e-12) {
        if (constant < 0) {
          upper = lower;
        }

        continue;
      }

      const root = -constant / slope;

      if (slope > 0) {
        lower = Math.max(lower, root);
      } else {
        upper = Math.min(upper, root);
      }
    }

    if (upper - lower > 1e-4) {
      spans.push([lower, upper]);
    }
  }

  spans.sort((first, second) => first[0] - second[0]);
  const stripes: IStripe[] = [];
  let current: [number, number] | null = null;
  let overlapped = false;

  for (const span of spans) {
    if (current && span[0] <= current[1] + 0.02) {
      overlapped = overlapped || span[0] < current[1] - 0.01;
      current[1] = Math.max(current[1], span[1]);
      continue;
    }

    if (current) {
      stripes.push({ centre: (current[0] + current[1]) / 2, width: current[1] - current[0], overlapped });
    }

    current = [span[0], span[1]];
    overlapped = false;
  }

  if (current) {
    stripes.push({ centre: (current[0] + current[1]) / 2, width: current[1] - current[0], overlapped });
  }

  return stripes;
}

function stripeAt(stripes: readonly IStripe[], centre: number): boolean {
  return stripes.some(
    (stripe) => Math.abs(stripe.centre - centre) <= stripeToleranceMetres && Math.abs(stripe.width - yellowStripeWidthMetres) <= stripeToleranceMetres,
  );
}

function sectionMatchesRule(rule: ExpectedCentreRule, edge: EdgeGeometry, stripes: readonly IStripe[]): boolean {
  if (stripes.some((stripe) => stripe.overlapped)) {
    return false;
  }

  if (rule === 'double 4+ lanes' || rule === 'double 2-lane major') {
    return stripes.length === 2 && stripeAt(stripes, -yellowPairSpacingMetres) && stripeAt(stripes, yellowPairSpacingMetres);
  }

  if (rule === 'turn lane') {
    const halfLane = edge.width / edge.laneCount / 2;
    const solids = [-(halfLane + yellowPairSpacingMetres), halfLane + yellowPairSpacingMetres];
    const brokens = [-(halfLane - yellowPairSpacingMetres), halfLane - yellowPairSpacingMetres];
    const allowed = [...solids, ...brokens];

    return solids.every((offset) => stripeAt(stripes, offset)) && stripes.every((stripe) => allowed.some((offset) => stripeAt([stripe], offset)));
  }

  return stripes.length === 0;
}

function checkRoadMarkings(): void {
  const group = createRoadNetwork(world.data);
  const meshes = group.children.filter((child): child is Mesh => child instanceof Mesh);
  const markingMeshes = meshes.filter((mesh) => mesh.name === 'lane-markings');
  const surfaceCount = meshes.filter((mesh) => mesh.name.startsWith('road-surface-')).length;
  const markingMesh = markingMeshes[0];

  if (!markingMesh) {
    record('marking budget', false, 'no lane-markings mesh in the road group');

    return;
  }

  const arrays = markingArrays(markingMesh.geometry);
  const built = buildRoadMarkings(world.data);
  const builtArrays = markingArrays(built.geometry);
  const sameGeometry =
    builtArrays.positions.length === arrays.positions.length &&
    builtArrays.indices.length === arrays.indices.length &&
    Array.from(builtArrays.positions).every((value, index) => value === arrays.positions[index]) &&
    Array.from(builtArrays.indices).every((value, index) => value === arrays.indices[index]);
  const ranges = built.ranges;
  const triangleCount = arrays.indices.length / 3;
  const vertexCount = arrays.positions.length / 3;
  const rangesCover = ranges.laneDashes.indexCount + ranges.centreLines.indexCount + ranges.stopBars.indexCount === arrays.indices.length;
  const buildMeasure = performance.getEntriesByName(ROAD_MARKINGS_MEASURE_NAME)[0];
  record(
    'marking budget',
    markingMeshes.length === 1 && meshes.length === surfaceCount + 1 && triangleCount <= markingBaselineTriangles && sameGeometry && rangesCover,
    `lane-markings ${triangleCount} triangles / ${vertexCount} vertices (baseline ${markingBaselineTriangles} / ${markingBaselineVertices}), ` +
      `${meshes.length} meshes in the road group (${surfaceCount} surfaces + ${markingMeshes.length} lane-markings), ` +
      `dashes ${ranges.laneDashes.indexCount / 3} / yellow ${ranges.centreLines.indexCount / 3} / stop bars ${ranges.stopBars.indexCount / 3} triangles, ` +
      `mesh matches builder: ${sameGeometry}, junction geometry ${buildMeasure ? buildMeasure.duration.toFixed(0) : '?'} ms`,
  );

  const network = buildRoadNetwork(world);
  const signals = buildSignalSystem(network, readIntersectionHints(world.data), 75, 3, world.data.edges.map((edge) => edge.name));
  const roads = network.edges.filter((edge) => {
    const opposite = network.edges[edge.oppositeIndex];

    return !opposite || edge.id < opposite.id;
  });
  const endTrim = (road: EdgeGeometry, atStart: boolean): number => {
    const nodeIndex = atStart ? road.fromIndex : road.toIndex;

    if (signals.junctions.junction[nodeIndex] !== true) {
      return 0;
    }

    const opposite = network.edges[road.oppositeIndex];
    const arriving = atStart ? opposite : road;
    const leaving = atStart ? road : opposite;
    const arrivingControl = arriving ? signals.controls[arriving.index] : undefined;
    const leavingControl = leaving ? signals.controls[leaving.index] : undefined;
    let arrivingTrim = 0;

    if (arriving && arrivingControl) {
      arrivingTrim = Number.isFinite(arrivingControl.stopDistance) ? arriving.length - arrivingControl.stopDistance : arrivingControl.endBoxRadius;
    }

    return Math.max(0, arrivingTrim, leavingControl?.startBoxRadius ?? 0);
  };

  const roadKeyOf = (edge: EdgeGeometry): number => (edge.oppositeIndex < 0 ? edge.index : Math.min(edge.index, edge.oppositeIndex));
  const zones: IMarkingZone[] = [];

  for (const road of roads) {
    for (const atStart of [true, false]) {
      const trim = endTrim(road, atStart);
      const node = network.nodes[atStart ? road.fromIndex : road.toIndex];

      if (trim <= 0 || !node) {
        continue;
      }

      zones.push({
        label: `edge ${road.id} junction node ${node.id}`,
        roadKey: roadKeyOf(road),
        centreX: node.x,
        centreY: node.y,
        reach: Math.hypot(trim, road.width / 2),
        inside: (x, y, tolerance) => {
          const projection = projectOntoEdge(road, x, y);
          const along = atStart ? projection.distance : road.length - projection.distance;
          const beyondEnd =
            (projection.distance <= 1e-6 || projection.distance >= road.length - 1e-6) && projection.lateral > Math.abs(projection.offset) + 1e-3;

          return !beyondEnd && along < trim - tolerance && projection.lateral < road.width / 2 - tolerance;
        },
      });
    }
  }

  const junctionZoneCount = zones.length;

  for (const crossing of signals.junctions.crossings) {
    for (const entry of crossing.entries) {
      const edge = network.edges[entry.edge];

      if (!edge) {
        continue;
      }

      const centre = projectOntoEdge(edge, crossing.x, crossing.y).distance;
      zones.push({
        label: `edge ${edge.id} crossing`,
        roadKey: roadKeyOf(edge),
        centreX: crossing.x,
        centreY: crossing.y,
        reach: Math.hypot(Math.max(entry.exit - centre, centre - entry.enter), edge.width / 2),
        inside: (x, y, tolerance) => {
          const projection = projectOntoEdge(edge, x, y);

          return projection.distance > entry.enter + tolerance && projection.distance < entry.exit - tolerance && projection.lateral < edge.width / 2 - tolerance;
        },
      });
    }
  }

  const clearedInterval = (road: EdgeGeometry, interval: IPaintedInterval): IPaintedInterval => {
    const key = roadKeyOf(road);
    const laneWidth = road.width / Math.max(road.laneCount, 1);
    const probes: number[] = [];

    for (let divider = 1; divider < road.laneCount; divider += 1) {
      probes.push(-road.width / 2 + divider * laneWidth - clearanceProbeMetres, -road.width / 2 + divider * laneWidth + clearanceProbeMetres);
    }

    const blocked = (distance: number): boolean =>
      probes.some((offset) => {
        const point = poseWithOffset(road, distance, offset);

        return zones.some(
          (zone) => zone.roadKey !== key && Math.hypot(point.x - zone.centreX, point.y - zone.centreY) <= zone.reach && zone.inside(point.x, point.y, 0),
        );
      });
    let start = interval.start;
    let end = interval.end;

    while (start < end && blocked(start)) {
      start += clearanceStepMetres;
    }

    while (end > start && blocked(end)) {
      end -= clearanceStepMetres;
    }

    return { start, end };
  };

  const lineRanges: IBufferRange[] = [ranges.laneDashes, ranges.centreLines];
  const lineVertexGrid = new Map<string, number[]>();
  let lineVertexCount = 0;

  for (const range of lineRanges) {
    for (let vertex = range.firstVertex; vertex < range.firstVertex + range.vertexCount; vertex += 1) {
      addToGrid(lineVertexGrid, gridCellKey(vertexWorldX(arrays, vertex), vertexWorldY(arrays, vertex)), vertex);
      lineVertexCount += 1;
    }
  }

  const violators = new Set<number>();
  const violationSamples: string[] = [];
  const noteViolation = (vertex: number, where: string): void => {
    if (!violators.has(vertex) && violationSamples.length < 3) {
      violationSamples.push(`${where} at (${vertexWorldX(arrays, vertex).toFixed(1)}, ${vertexWorldY(arrays, vertex).toFixed(1)})`);
    }

    violators.add(vertex);
  };

  for (const zone of zones) {
    for (const vertex of gridItemsNear(lineVertexGrid, zone.centreX, zone.centreY, zone.reach + 1)) {
      if (zone.inside(vertexWorldX(arrays, vertex), vertexWorldY(arrays, vertex), markingToleranceMetres)) {
        noteViolation(vertex, zone.label);
      }
    }
  }

  record(
    'no markings inside junctions',
    lineVertexCount > 0 && violators.size === 0,
    `${lineVertexCount} lane/centre-line vertices tested against ${junctionZoneCount} junction ends and ${zones.length - junctionZoneCount} crossing intervals, ${violators.size} violations${violationSamples.length > 0 ? `: ${violationSamples.join('; ')}` : ''}`,
  );

  const yellowTriangleGrid = new Map<string, number[]>();

  for (let triangle = 0; triangle < triangleCount; triangle += 1) {
    const corners = [0, 1, 2].map((corner) => arrays.indices[triangle * 3 + corner] ?? 0);

    if (!corners.every((vertex) => isYellowVertex(arrays, vertex))) {
      continue;
    }

    const xs = corners.map((vertex) => vertexWorldX(arrays, vertex));
    const ys = corners.map((vertex) => vertexWorldY(arrays, vertex));
    const keys = new Set<string>();

    for (let cellX = Math.floor(Math.min(...xs) / markingGridMetres); cellX <= Math.floor(Math.max(...xs) / markingGridMetres); cellX += 1) {
      for (let cellY = Math.floor(Math.min(...ys) / markingGridMetres); cellY <= Math.floor(Math.max(...ys) / markingGridMetres); cellY += 1) {
        keys.add(`${cellX},${cellY}`);
      }
    }

    for (const key of keys) {
      addToGrid(yellowTriangleGrid, key, triangle);
    }
  }

  const passedByRule = new Map<ExpectedCentreRule, number>();
  const failedByRule = new Map<ExpectedCentreRule, number>();
  const centreFailures: string[] = [];
  let skippedRoads = 0;

  for (const road of roads) {
    const opposite = network.edges[road.oppositeIndex];
    let painted: IPaintedInterval[] = [{ start: endTrim(road, true), end: road.length - endTrim(road, false) }];

    for (const crossing of signals.junctions.crossings) {
      for (const entry of crossing.entries) {
        let cut: IPaintedInterval | null = null;

        if (entry.edge === road.index) {
          cut = { start: entry.enter, end: entry.exit };
        } else if (opposite && entry.edge === opposite.index) {
          cut = { start: opposite.length - entry.exit, end: opposite.length - entry.enter };
        }

        if (cut) {
          const by = cut;
          painted = painted.flatMap((interval) =>
            by.end <= interval.start || by.start >= interval.end
              ? [interval]
              : [
                  { start: interval.start, end: Math.min(interval.end, by.start) },
                  { start: Math.max(interval.start, by.end), end: interval.end },
                ],
          );
        }
      }
    }

    const longest = painted
      .filter((interval) => interval.end - interval.start >= 0.2)
      .map((interval) => clearedInterval(road, interval))
      .reduce<IPaintedInterval | null>(
      (best, interval) => (interval.end - interval.start >= 2 && (!best || interval.end - interval.start > best.end - best.start) ? interval : best),
      null,
    );

    if (!longest) {
      skippedRoads += 1;
      continue;
    }

    const rule = expectedCentreRule(road);
    const failingSection = sectionFractions.find((fraction) => {
      const stripes = stripesAcross(arrays, yellowTriangleGrid, road, longest.start + (longest.end - longest.start) * fraction);

      return !sectionMatchesRule(rule, road, stripes);
    });

    if (failingSection === undefined) {
      passedByRule.set(rule, (passedByRule.get(rule) ?? 0) + 1);
    } else {
      failedByRule.set(rule, (failedByRule.get(rule) ?? 0) + 1);

      if (centreFailures.length < 3) {
        const stripes = stripesAcross(arrays, yellowTriangleGrid, road, longest.start + (longest.end - longest.start) * failingSection);
        centreFailures.push(`edge ${road.id} (${rule}, ${road.laneCount} lanes, ${road.width} m) at ${failingSection * 100}%: stripes [${stripes.map((stripe) => `${stripe.centre.toFixed(2)}/${stripe.width.toFixed(2)}${stripe.overlapped ? ' doubled' : ''}`).join(', ')}]`);
      }
    }
  }

  const ruleSummary = [...new Set([...passedByRule.keys(), ...failedByRule.keys()])]
    .map((rule) => `${rule} ${passedByRule.get(rule) ?? 0}${failedByRule.has(rule) ? ` (${failedByRule.get(rule)} failed)` : ''}`)
    .join(', ');
  const centreFailureCount = [...failedByRule.values()].reduce((sum, count) => sum + count, 0);
  record(
    'centre lines follow the rule',
    centreFailureCount === 0 && passedByRule.size > 0,
    `${ruleSummary}; ${skippedRoads} roads without a 2 m painted interval${centreFailures.length > 0 ? `; ${centreFailures.join('; ')}` : ''}`,
  );

  const simulation = new RideSimulation(world, { traffic: { seed: trafficSeed, vehicleCount: vehicleCounts[0] } });
  const traffic = simulation.getTraffic();

  if (!traffic) {
    record('stop bars at stop lines', false, 'no traffic system');

    return;
  }

  const heads = traffic.signals();
  const barRange = ranges.stopBars;
  const barParent = new Map<number, number>();
  const findBar = (vertex: number): number => {
    let root = vertex;

    while ((barParent.get(root) ?? root) !== root) {
      root = barParent.get(root) ?? root;
    }

    return root;
  };

  for (let vertex = barRange.firstVertex; vertex < barRange.firstVertex + barRange.vertexCount; vertex += 1) {
    barParent.set(vertex, vertex);
  }

  for (let index = barRange.firstIndex; index < barRange.firstIndex + barRange.indexCount; index += 3) {
    const first = findBar(arrays.indices[index] ?? 0);

    for (const corner of [1, 2]) {
      const other = findBar(arrays.indices[index + corner] ?? 0);

      if (other !== first) {
        barParent.set(other, first);
      }
    }
  }

  const barVertices = new Map<number, number[]>();
  const barVertexGrid = new Map<string, number[]>();

  for (let vertex = barRange.firstVertex; vertex < barRange.firstVertex + barRange.vertexCount; vertex += 1) {
    const bar = findBar(vertex);
    barVertices.set(bar, [...(barVertices.get(bar) ?? []), vertex]);
    addToGrid(barVertexGrid, gridCellKey(vertexWorldX(arrays, vertex), vertexWorldY(arrays, vertex)), vertex);
  }

  let badHeads = 0;
  let worstCorner = 0;
  let worstSpan = 0;
  const barFailures: string[] = [];

  for (const head of heads) {
    const edge = world.data.edges.find((candidate) => candidate.id === head.approachEdgeId);
    const nearby = gridItemsNear(barVertexGrid, head.x, head.y, headCornerToleranceMetres).filter(
      (vertex) => Math.hypot(vertexWorldX(arrays, vertex) - head.x, vertexWorldY(arrays, vertex) - head.y) <= headCornerToleranceMetres,
    );
    const matchedBars = [...new Set(nearby.map((vertex) => findBar(vertex)))];
    const matchedBar = matchedBars[0];

    if (!edge || matchedBars.length !== 1 || matchedBar === undefined) {
      badHeads += 1;

      if (barFailures.length < 3) {
        barFailures.push(`head ${head.id} on edge ${head.approachEdgeId}: ${matchedBars.length} bars at its corner`);
      }

      continue;
    }

    const corner = nearby.reduce((best, vertex) =>
      Math.hypot(vertexWorldX(arrays, vertex) - head.x, vertexWorldY(arrays, vertex) - head.y) <
      Math.hypot(vertexWorldX(arrays, best) - head.x, vertexWorldY(arrays, best) - head.y)
        ? vertex
        : best,
    );
    const cornerX = vertexWorldX(arrays, corner);
    const cornerY = vertexWorldY(arrays, corner);
    const travelHeading = head.heading - Math.PI;
    const alongX = Math.cos(travelHeading);
    const alongY = Math.sin(travelHeading);
    const laneWidth = edge.width / Math.max(edge.lanes, 1);
    let expectedSpan = edge.width / 2;

    if (edge.oppositeEdgeId === undefined) {
      expectedSpan = edge.width;
    } else if (edge.lanes >= 2) {
      expectedSpan = Math.floor(edge.lanes / 2) * laneWidth;
    }

    let span = 0;
    let wrongSide = false;

    for (const vertex of barVertices.get(matchedBar) ?? []) {
      const deltaX = vertexWorldX(arrays, vertex) - cornerX;
      const deltaY = vertexWorldY(arrays, vertex) - cornerY;
      const along = deltaX * alongX + deltaY * alongY;
      const right = deltaX * alongY - deltaY * alongX;

      if (along < -markingToleranceMetres || right > markingToleranceMetres) {
        wrongSide = true;
      }

      if (Math.abs(along) < 0.05) {
        span = Math.max(span, -right);
      }
    }

    const cornerError = Math.hypot(cornerX - head.x, cornerY - head.y);
    worstCorner = Math.max(worstCorner, cornerError);
    worstSpan = Math.max(worstSpan, Math.abs(span - expectedSpan));

    if (wrongSide || Math.abs(span - expectedSpan) > barSpanToleranceMetres) {
      badHeads += 1;

      if (barFailures.length < 3) {
        barFailures.push(`head ${head.id} on edge ${edge.id}: span ${span.toFixed(2)} m vs ${expectedSpan.toFixed(2)} m, wrong side ${wrongSide}`);
      }
    }
  }

  record(
    'stop bars at stop lines',
    badHeads === 0 && barVertices.size === heads.length && heads.length > 0,
    `${barVertices.size} bars for ${heads.length} heads, ${badHeads} heads without a matching bar, worst corner offset ${worstCorner.toFixed(3)} m, worst span error ${worstSpan.toFixed(3)} m${barFailures.length > 0 ? `; ${barFailures.join('; ')}` : ''}`,
  );
}

for (const vehicleCount of vehicleCounts) {
  checkTrafficLights(vehicleCount);
}

checkCapacityGuard();
checkBlendHelper();
checkStepLength();
checkCadence(1);
checkCadence(5);
checkCadence(20);
checkRoadMarkings();

const nameWidth = Math.max(...rows.map((row) => row.name.length));

for (const row of rows) {
  console.log(`${row.name.padEnd(nameWidth)}  ${row.passed ? 'PASS  ' : 'FAIL  '}  ${row.details}`);
}

const failed = rows.filter((row) => !row.passed);

if (failed.length > 0) {
  console.error(`${failed.length} of ${rows.length} render checks failed`);
  process.exit(1);
}

console.log(`${rows.length} render checks passed`);
