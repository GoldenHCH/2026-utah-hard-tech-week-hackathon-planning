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
const edgeSampleStepMetres = 0.25;
const stripeToleranceMetres = 0.03;
const yellowPairSpacingMetres = 0.15;
const yellowStripeWidthMetres = 0.15;
const whiteStripeWidthMetres = 0.16;
const dashLengthMetres = 3;
const dashPeriodMetres = 9;
const minimumDashMetres = 1;
const minimumSolidMetres = 0.2;
const centreLineMinimumWidthMetres = 6.1;
const centreLineTwoLaneHighways = new Set(['tertiary', 'secondary', 'primary']);
const headCornerToleranceMetres = 0.1;
const barSpanToleranceMetres = 0.05;
const barDepthMetres = 0.4;
const barDepthToleranceMetres = 0.02;
const minimumTriangleAreaSquareMetres = 1e-6;
const lineOffsetToleranceMetres = 0.02;
const endLossToleranceMetres = 0.02;
const stationStepMetres = 0.25;
const noLineSectionFractions = [0.25, 0.5, 0.75] as const;
const sectionOverhangMetres = 0.5;
const foreignToleranceMetres = 0.05;

type ExpectedCentreRule = 'one-way' | 'double 4+ lanes' | 'double 2-lane major' | 'turn lane' | 'unmarked 2-lane local' | 'narrow' | 'unmarked other';

type MarkingColour = 'yellow' | 'white' | 'other';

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

interface IExpectedLine {
  offset: number;
  width: number;
  colour: 'yellow' | 'white';
  broken: boolean;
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

interface IEndLoss {
  edgeId: number;
  metres: number;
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

function vertexColour(arrays: IMarkingArrays, vertex: number): MarkingColour {
  const red = arrays.colors[vertex * 3] ?? 0;
  const green = arrays.colors[vertex * 3 + 1] ?? 0;
  const blue = arrays.colors[vertex * 3 + 2] ?? 0;

  if (red > 0.5 && blue < red * 0.5) {
    return 'yellow';
  }

  if (red > 0.5 && Math.abs(red - green) < 0.05 && Math.abs(red - blue) < 0.1) {
    return 'white';
  }

  return 'other';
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

function addToGridAround(grid: Map<string, number[]>, x: number, y: number, radius: number, item: number): void {
  for (let cellX = Math.floor((x - radius) / markingGridMetres); cellX <= Math.floor((x + radius) / markingGridMetres); cellX += 1) {
    for (let cellY = Math.floor((y - radius) / markingGridMetres); cellY <= Math.floor((y + radius) / markingGridMetres); cellY += 1) {
      const key = `${cellX},${cellY}`;
      const bucket = grid.get(key);

      if (!bucket) {
        grid.set(key, [item]);
      } else if (bucket[bucket.length - 1] !== item) {
        bucket.push(item);
      }
    }
  }
}

function gridItemsNear(grid: Map<string, number[]>, x: number, y: number, radius: number): number[] {
  const found = new Set<number>();

  for (let cellX = Math.floor((x - radius) / markingGridMetres); cellX <= Math.floor((x + radius) / markingGridMetres); cellX += 1) {
    for (let cellY = Math.floor((y - radius) / markingGridMetres); cellY <= Math.floor((y + radius) / markingGridMetres); cellY += 1) {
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

function expectedLines(edge: EdgeGeometry): IExpectedLine[] {
  const rule = expectedCentreRule(edge);

  if (rule === 'narrow' || rule === 'unmarked 2-lane local' || rule === 'unmarked other') {
    return [];
  }

  const laneWidth = edge.width / edge.laneCount;
  const lines: IExpectedLine[] = [];
  const centreDividers = new Set<number>();

  if (rule === 'double 4+ lanes' || rule === 'double 2-lane major') {
    centreDividers.add(edge.laneCount / 2);
    lines.push(
      { offset: -yellowPairSpacingMetres, width: yellowStripeWidthMetres, colour: 'yellow', broken: false },
      { offset: yellowPairSpacingMetres, width: yellowStripeWidthMetres, colour: 'yellow', broken: false },
    );
  }

  if (rule === 'turn lane') {
    const turnLane = Math.floor(edge.laneCount / 2);
    centreDividers.add(turnLane).add(turnLane + 1);

    for (const side of [-1, 1]) {
      lines.push(
        { offset: side * (laneWidth / 2 + yellowPairSpacingMetres), width: yellowStripeWidthMetres, colour: 'yellow', broken: false },
        { offset: side * (laneWidth / 2 - yellowPairSpacingMetres), width: yellowStripeWidthMetres, colour: 'yellow', broken: true },
      );
    }
  }

  for (let divider = 1; divider < edge.laneCount; divider += 1) {
    if (!centreDividers.has(divider)) {
      lines.push({ offset: -edge.width / 2 + divider * laneWidth, width: whiteStripeWidthMetres, colour: 'white', broken: true });
    }
  }

  return lines;
}

function stripesAcross(arrays: IMarkingArrays, triangleGrid: Map<string, number[]>, edge: EdgeGeometry, distance: number): IStripe[] {
  const centre = sampleCenterline(edge, distance);
  const normalX = Math.sin(centre.heading);
  const normalY = -Math.cos(centre.heading);
  const reach = edge.width / 2 + sectionOverhangMetres;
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

function stripeMatches(stripe: IStripe, line: IExpectedLine): boolean {
  return Math.abs(stripe.centre - line.offset) <= stripeToleranceMetres && Math.abs(stripe.width - line.width) <= stripeToleranceMetres;
}

function stripesMatchExactly(stripes: readonly IStripe[], lines: readonly IExpectedLine[]): boolean {
  return (
    stripes.length === lines.length &&
    !stripes.some((stripe) => stripe.overlapped) &&
    lines.every((line) => stripes.some((stripe) => stripeMatches(stripe, line)))
  );
}

function stripesWithin(stripes: readonly IStripe[], required: readonly IExpectedLine[], allowed: readonly IExpectedLine[]): boolean {
  return (
    !stripes.some((stripe) => stripe.overlapped) &&
    required.every((line) => stripes.some((stripe) => stripeMatches(stripe, line))) &&
    stripes.every((stripe) => allowed.some((line) => stripeMatches(stripe, line)))
  );
}

function describeStripes(stripes: readonly IStripe[]): string {
  return `[${stripes.map((stripe) => `${stripe.centre.toFixed(2)}/${stripe.width.toFixed(2)}${stripe.overlapped ? ' doubled' : ''}`).join(', ')}]`;
}

function checkRoadMarkings(): void {
  const built = buildRoadMarkings(world.data);
  const group = createRoadNetwork(world.data, built);
  const meshes = group.children.filter((child): child is Mesh => child instanceof Mesh);
  const markingMeshes = meshes.filter((mesh) => mesh.name === 'lane-markings');
  const surfaceCount = meshes.filter((mesh) => mesh.name.startsWith('road-surface-')).length;
  const markingMesh = markingMeshes[0];

  if (!markingMesh) {
    record('marking budget', false, 'no lane-markings mesh in the road group');

    return;
  }

  const arrays = markingArrays(markingMesh.geometry);
  const sameGeometry = markingMesh.geometry === built.geometry;
  const ranges = built.ranges;
  const triangleCount = arrays.indices.length / 3;
  const vertexCount = arrays.positions.length / 3;
  const rangesCover = ranges.laneDashes.indexCount + ranges.centreLines.indexCount + ranges.stopBars.indexCount === arrays.indices.length;
  const buildMeasures = performance.getEntriesByName(ROAD_MARKINGS_MEASURE_NAME);
  const buildMeasure = buildMeasures[buildMeasures.length - 1];
  record(
    'marking budget',
    markingMeshes.length === 1 && meshes.length === surfaceCount + 1 && triangleCount <= markingBaselineTriangles && sameGeometry && rangesCover && buildMeasures.length === 1,
    `lane-markings ${triangleCount} triangles / ${vertexCount} vertices (baseline ${markingBaselineTriangles} / ${markingBaselineVertices}), ` +
      `${meshes.length} meshes in the road group (${surfaceCount} surfaces + ${markingMeshes.length} lane-markings), ` +
      `dashes ${ranges.laneDashes.indexCount / 3} / yellow ${ranges.centreLines.indexCount / 3} / stop bars ${ranges.stopBars.indexCount / 3} triangles, ` +
      `mesh uses the builder's geometry: ${sameGeometry}, ${buildMeasures.length} build, whole marking build ${buildMeasure ? buildMeasure.duration.toFixed(0) : '?'} ms`,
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

  const zoneGrid = new Map<string, number[]>();
  zones.forEach((zone, index) => addToGridAround(zoneGrid, zone.centreX, zone.centreY, zone.reach, index));
  const zoneContaining = (x: number, y: number, tolerance: number, excludedRoadKey: number): IMarkingZone | null => {
    for (const index of zoneGrid.get(gridCellKey(x, y)) ?? []) {
      const zone = zones[index];

      if (zone && zone.roadKey !== excludedRoadKey && Math.hypot(x - zone.centreX, y - zone.centreY) <= zone.reach && zone.inside(x, y, tolerance)) {
        return zone;
      }
    }

    return null;
  };

  const lineRanges: IBufferRange[] = [ranges.laneDashes, ranges.centreLines];
  const vertexViolators = new Set<number>();
  const violationSamples: string[] = [];
  let lineVertexCount = 0;
  let edgeSampleCount = 0;
  let edgeSampleViolations = 0;

  for (const range of lineRanges) {
    for (let vertex = range.firstVertex; vertex < range.firstVertex + range.vertexCount; vertex += 1) {
      lineVertexCount += 1;
      const zone = zoneContaining(vertexWorldX(arrays, vertex), vertexWorldY(arrays, vertex), markingToleranceMetres, -1);

      if (zone) {
        vertexViolators.add(vertex);

        if (violationSamples.length < 3) {
          violationSamples.push(`vertex in ${zone.label} at (${vertexWorldX(arrays, vertex).toFixed(1)}, ${vertexWorldY(arrays, vertex).toFixed(1)})`);
        }
      }
    }

    for (let index = range.firstIndex; index < range.firstIndex + range.indexCount; index += 3) {
      for (let corner = 0; corner < 3; corner += 1) {
        const from = arrays.indices[index + corner] ?? 0;
        const to = arrays.indices[index + ((corner + 1) % 3)] ?? 0;
        const fromX = vertexWorldX(arrays, from);
        const fromY = vertexWorldY(arrays, from);
        const toX = vertexWorldX(arrays, to);
        const toY = vertexWorldY(arrays, to);
        const steps = Math.max(1, Math.ceil(Math.hypot(toX - fromX, toY - fromY) / edgeSampleStepMetres));

        for (let step = 0; step <= steps; step += 1) {
          const sampleX = fromX + ((toX - fromX) * step) / steps;
          const sampleY = fromY + ((toY - fromY) * step) / steps;
          edgeSampleCount += 1;
          const zone = zoneContaining(sampleX, sampleY, markingToleranceMetres, -1);

          if (zone) {
            edgeSampleViolations += 1;

            if (violationSamples.length < 3) {
              violationSamples.push(`triangle edge in ${zone.label} at (${sampleX.toFixed(1)}, ${sampleY.toFixed(1)})`);
            }
          }
        }
      }
    }
  }

  record(
    'no markings inside junctions',
    lineVertexCount > 0 && vertexViolators.size === 0 && edgeSampleViolations === 0,
    `${lineVertexCount} lane/centre-line vertices and ${edgeSampleCount} triangle-edge samples (every ${edgeSampleStepMetres} m) tested against ${junctionZoneCount} junction ends and ${zones.length - junctionZoneCount} crossing intervals, ` +
      `${vertexViolators.size} vertex and ${edgeSampleViolations} edge-sample violations${violationSamples.length > 0 ? `: ${violationSamples.join('; ')}` : ''}`,
  );

  const linesByRoad = new Map<EdgeGeometry, IExpectedLine[]>(roads.map((road) => [road, expectedLines(road)]));
  const baseIntervals = (road: EdgeGeometry): IPaintedInterval[] => {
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

    return painted.filter((interval) => interval.end - interval.start > 0);
  };

  const roadGrid = new Map<string, number[]>();
  roads.forEach((road, roadIndex) => {
    for (let distance = 0; distance <= road.length + 4; distance += 4) {
      const point = sampleCenterline(road, Math.min(distance, road.length));
      addToGridAround(roadGrid, point.x, point.y, road.width / 2 + 4, roadIndex);
    }
  });
  const paintedAlongs = new Map<EdgeGeometry, number[]>();

  for (const range of lineRanges) {
    for (let index = range.firstIndex; index < range.firstIndex + range.indexCount; index += 3) {
      const corners = [0, 1, 2].map((corner) => arrays.indices[index + corner] ?? 0);
      const centroidX = corners.reduce((sum, vertex) => sum + vertexWorldX(arrays, vertex), 0) / 3;
      const centroidY = corners.reduce((sum, vertex) => sum + vertexWorldY(arrays, vertex), 0) / 3;

      for (const roadIndex of new Set(roadGrid.get(gridCellKey(centroidX, centroidY)) ?? [])) {
        const road = roads[roadIndex];
        const lines = road ? (linesByRoad.get(road) ?? []) : [];

        if (!road || lines.length === 0) {
          continue;
        }

        const projection = projectOntoEdge(road, centroidX, centroidY);
        const interior = projection.distance > 1e-6 && projection.distance < road.length - 1e-6;
        const onPerpendicular = Math.abs(projection.lateral - Math.abs(projection.offset)) < 0.05;
        const onLine = lines.some((line) => Math.abs(projection.offset - line.offset) <= line.width / 2 + lineOffsetToleranceMetres);

        if (!interior || !onPerpendicular || !onLine) {
          continue;
        }

        const alongs = paintedAlongs.get(road) ?? [];
        paintedAlongs.set(road, alongs);

        for (const vertex of corners) {
          alongs.push(projectOntoEdge(road, vertexWorldX(arrays, vertex), vertexWorldY(arrays, vertex)).distance);
        }
      }
    }
  }

  const blockedAt = (road: EdgeGeometry, distance: number): boolean =>
    (linesByRoad.get(road) ?? []).some((line) =>
      [line.offset - line.width / 2, line.offset + line.width / 2].some((edgeOffset) => {
        const point = poseWithOffset(road, distance, edgeOffset);

        return zoneContaining(point.x, point.y, 0, roadKeyOf(road)) !== null;
      }),
    );
  const measuredIntervals = new Map<EdgeGeometry, IPaintedInterval[]>();
  const endLosses: IEndLoss[] = [];
  const lossSamples: string[] = [];
  let unexplainedLosses = 0;
  let extensions = 0;
  let checkedEnds = 0;
  let blockedStations = 0;

  for (const road of roads) {
    const lines = linesByRoad.get(road) ?? [];

    if (lines.length === 0) {
      continue;
    }

    const hasSolid = lines.some((line) => !line.broken);
    const minimumPaint = hasSolid ? minimumSolidMetres : minimumDashMetres;
    const alongs = paintedAlongs.get(road) ?? [];
    const measured: IPaintedInterval[] = [];
    const firstClearStation = (from: number, limit: number, direction: 1 | -1): number => {
      let station = from;

      while ((direction > 0 ? station < limit : station > limit) && blockedAt(road, station)) {
        blockedStations += 1;
        station += direction * stationStepMetres;
      }

      return station;
    };
    const noteMismatch = (where: string, painted: number, expected: number): void => {
      unexplainedLosses += 1;

      if (lossSamples.length < 3) {
        lossSamples.push(
          `edge ${road.id} ${where} painted to ${painted.toFixed(2)} m but the first station clear of other roads is ${expected.toFixed(2)} m` +
            `${painted > expected ? ' (clear paint removed)' : ' (paint inside a blocked stretch)'}`,
        );
      }
    };
    const noteLoss = (metres: number): void => {
      if (metres > endLossToleranceMetres) {
        endLosses.push({ edgeId: road.id, metres });
      }
    };

    for (const base of baseIntervals(road)) {
      if (base.end - base.start < minimumPaint) {
        continue;
      }

      checkedEnds += 2;
      const clearStart = firstClearStation(base.start, base.end, 1);
      const clearEnd = firstClearStation(base.end, clearStart, -1);
      const inside = alongs.filter((along) => along >= base.start - 0.5 && along <= base.end + 0.5);

      if (clearEnd - clearStart < minimumPaint) {
        noteLoss(base.end - base.start);

        if (inside.length > 0) {
          noteMismatch('whole interval', Math.min(...inside), clearStart);
        }

        continue;
      }

      if (inside.length === 0) {
        noteMismatch('whole interval', base.end, clearStart);
        continue;
      }

      const paintedStart = Math.min(...inside);
      const paintedEnd = Math.max(...inside);
      measured.push({ start: paintedStart, end: paintedEnd });

      if (paintedStart < base.start - endLossToleranceMetres || paintedEnd > base.end + endLossToleranceMetres) {
        extensions += 1;
        lossSamples.push(`edge ${road.id} painted [${paintedStart.toFixed(2)}, ${paintedEnd.toFixed(2)}] beyond its base [${base.start.toFixed(2)}, ${base.end.toFixed(2)}]`);
      }

      noteLoss(paintedStart - base.start);

      if (Math.abs(paintedStart - clearStart) > endLossToleranceMetres) {
        noteMismatch('start', paintedStart, clearStart);
      }

      if (hasSolid) {
        noteLoss(base.end - paintedEnd);

        if (Math.abs(paintedEnd - clearEnd) > endLossToleranceMetres) {
          noteMismatch('end', paintedEnd, clearEnd);
        }

        continue;
      }

      const lastDashStart = paintedStart + dashPeriodMetres * Math.floor((paintedEnd - paintedStart + endLossToleranceMetres) / dashPeriodMetres);
      const patternEndsAtClearStation =
        clearEnd - lastDashStart >= minimumDashMetres - endLossToleranceMetres &&
        clearEnd < lastDashStart + dashPeriodMetres + minimumDashMetres + endLossToleranceMetres &&
        Math.abs(paintedEnd - Math.min(lastDashStart + dashLengthMetres, clearEnd)) <= endLossToleranceMetres;
      noteLoss(base.end - clearEnd);

      if (!patternEndsAtClearStation) {
        noteMismatch('end', paintedEnd, clearEnd);
      }
    }

    measuredIntervals.set(road, measured);
  }

  const worstLoss = endLosses.reduce<IEndLoss | null>((worst, loss) => (!worst || loss.metres > worst.metres ? loss : worst), null);
  record(
    'no unexplained marking loss',
    unexplainedLosses === 0 && extensions === 0 && checkedEnds > 0,
    `${checkedEnds} interval ends measured from the mesh against the trim formula plus crossing cuts, ${endLosses.length} shortened by ` +
      `${endLosses.reduce((sum, loss) => sum + loss.metres, 0).toFixed(1)} m in total, worst ${worstLoss ? `${worstLoss.metres.toFixed(2)} m on edge ${worstLoss.edgeId}` : 'none'}, ` +
      `${blockedStations} removed ${stationStepMetres} m stations each inside another road's junction zone or crossing interval, ` +
      `${unexplainedLosses} ends not at the first clear station, ${extensions} painted beyond the base` +
      `${lossSamples.length > 0 ? `; ${lossSamples.slice(0, 3).join('; ')}` : ''}`,
  );

  const yellowTriangleGrid = new Map<string, number[]>();
  const whiteTriangleGrid = new Map<string, number[]>();

  for (let triangle = 0; triangle < triangleCount; triangle += 1) {
    const corners = [0, 1, 2].map((corner) => arrays.indices[triangle * 3 + corner] ?? 0);
    const colours = new Set(corners.map((vertex) => vertexColour(arrays, vertex)));
    const target = colours.size === 1 && colours.has('yellow') ? yellowTriangleGrid : colours.size === 1 && colours.has('white') ? whiteTriangleGrid : null;

    if (!target) {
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
      addToGrid(target, key, triangle);
    }
  }

  const foreignStripes = new Set<string>();
  const foreignOwner = (road: EdgeGeometry, x: number, y: number, colour: 'yellow' | 'white'): string | null => {
    const key = roadKeyOf(road);

    for (const otherIndex of new Set(roadGrid.get(gridCellKey(x, y)) ?? [])) {
      const other = roads[otherIndex];

      if (!other || roadKeyOf(other) === key) {
        continue;
      }

      const projection = projectOntoEdge(other, x, y);

      if (projection.lateral > other.width / 2 + foreignToleranceMetres || Math.abs(projection.lateral - Math.abs(projection.offset)) > foreignToleranceMetres) {
        continue;
      }

      const ownLine = (linesByRoad.get(other) ?? []).some(
        (line) => line.colour === colour && Math.abs(projection.offset - line.offset) <= line.width / 2 + foreignToleranceMetres,
      );

      if (ownLine) {
        return `edge ${other.id} line`;
      }

      if (colour !== 'white') {
        continue;
      }

      const opposite = network.edges[other.oppositeIndex];

      for (const approach of [other, opposite]) {
        const control = approach ? signals.controls[approach.index] : undefined;

        if (!approach || !control || (control.kind !== 'signals' && control.kind !== 'stop')) {
          continue;
        }

        const along = approach === other ? projection.distance : approach.length - projection.distance;
        const offset = approach === other ? projection.offset : -projection.offset;
        const innerOffset = approach.oneWay ? -approach.width / 2 : approach.laneCount < 2 ? 0 : Math.ceil(approach.laneCount / 2) * (approach.width / approach.laneCount) - approach.width / 2;

        if (
          along >= control.stopDistance - foreignToleranceMetres &&
          along <= control.stopDistance + barDepthMetres + foreignToleranceMetres &&
          offset >= innerOffset - foreignToleranceMetres &&
          offset <= approach.width / 2 + foreignToleranceMetres
        ) {
          return `edge ${approach.id} stop bar`;
        }
      }
    }

    return null;
  };
  const passedByRule = new Map<ExpectedCentreRule, number>();
  const failedByRule = new Map<ExpectedCentreRule, number>();
  const centreFailures: string[] = [];
  let skippedRoads = 0;
  let dashStations = 0;
  let gapStations = 0;

  for (const road of roads) {
    const rule = expectedCentreRule(road);
    const lines = linesByRoad.get(road) ?? [];
    const failures: string[] = [];
    const ownStripes = (stripes: readonly IStripe[], colour: 'yellow' | 'white', distance: number): IStripe[] =>
      stripes.filter((stripe) => {
        if (Math.abs(stripe.centre) > road.width / 2) {
          return false;
        }

        const point = poseWithOffset(road, distance, stripe.centre);
        const owner = foreignOwner(road, point.x, point.y, colour);

        if (owner !== null) {
          foreignStripes.add(`${road.id}>${owner}`);

          return false;
        }

        return true;
      });
    const section = (distance: number): { yellow: IStripe[]; white: IStripe[] } => ({
      yellow: ownStripes(stripesAcross(arrays, yellowTriangleGrid, road, distance), 'yellow', distance),
      white: ownStripes(stripesAcross(arrays, whiteTriangleGrid, road, distance), 'white', distance),
    });

    if (lines.length === 0) {
      const longestBase = baseIntervals(road).reduce<IPaintedInterval | null>(
        (best, interval) => (interval.end - interval.start >= 2 && (!best || interval.end - interval.start > best.end - best.start) ? interval : best),
        null,
      );

      if (!longestBase) {
        skippedRoads += 1;
        continue;
      }

      for (const fraction of noLineSectionFractions) {
        const stripes = section(longestBase.start + (longestBase.end - longestBase.start) * fraction);

        if (stripes.yellow.length > 0 || stripes.white.length > 0) {
          failures.push(`at ${fraction * 100}% yellow ${describeStripes(stripes.yellow)} white ${describeStripes(stripes.white)}`);
        }
      }
    } else {
      const longest = (measuredIntervals.get(road) ?? []).reduce<IPaintedInterval | null>(
        (best, interval) => (interval.end - interval.start >= 2 && (!best || interval.end - interval.start > best.end - best.start) ? interval : best),
        null,
      );

      if (!longest) {
        skippedRoads += 1;
        continue;
      }

      const yellowLines = lines.filter((line) => line.colour === 'yellow');
      const whiteLines = lines.filter((line) => line.colour === 'white');
      const solidYellow = yellowLines.filter((line) => !line.broken);
      const length = longest.end - longest.start;
      const dashStation = longest.start + Math.min(dashLengthMetres / 2, length / 2);
      const atDash = section(dashStation);
      dashStations += 1;

      if (!stripesMatchExactly(atDash.yellow, yellowLines) || !stripesMatchExactly(atDash.white, whiteLines)) {
        failures.push(`dash station yellow ${describeStripes(atDash.yellow)} white ${describeStripes(atDash.white)}`);
      }

      if (length >= dashLengthMetres + (dashPeriodMetres - dashLengthMetres) / 2 + minimumDashMetres) {
        const atGap = section(longest.start + (dashLengthMetres + dashPeriodMetres) / 2);
        gapStations += 1;

        if (!stripesMatchExactly(atGap.yellow, solidYellow) || atGap.white.length > 0) {
          failures.push(`gap station yellow ${describeStripes(atGap.yellow)} white ${describeStripes(atGap.white)}`);
        }
      }

      const atMiddle = section(longest.start + length / 2);

      if (!stripesWithin(atMiddle.yellow, solidYellow, yellowLines) || !stripesWithin(atMiddle.white, [], whiteLines)) {
        failures.push(`middle yellow ${describeStripes(atMiddle.yellow)} white ${describeStripes(atMiddle.white)}`);
      }
    }

    if (failures.length === 0) {
      passedByRule.set(rule, (passedByRule.get(rule) ?? 0) + 1);
    } else {
      failedByRule.set(rule, (failedByRule.get(rule) ?? 0) + 1);

      if (centreFailures.length < 3) {
        centreFailures.push(`edge ${road.id} (${rule}, ${road.laneCount} lanes, ${road.width} m): ${failures.join('; ')}`);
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
    `${ruleSummary}; ${dashStations} dash and ${gapStations} gap stations; ${foreignStripes.size} stripes from overlapping roads set aside; ${skippedRoads} roads without a 2 m painted interval${centreFailures.length > 0 ? `; ${centreFailures.join('; ')}` : ''}`,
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

  let flatBarTriangles = 0;

  for (let index = barRange.firstIndex; index < barRange.firstIndex + barRange.indexCount; index += 3) {
    const corners = [0, 1, 2].map((corner) => arrays.indices[index + corner] ?? 0);
    const [firstCorner, secondCorner, thirdCorner] = corners;

    if (firstCorner === undefined || secondCorner === undefined || thirdCorner === undefined) {
      continue;
    }

    const towardSecondX = vertexWorldX(arrays, secondCorner) - vertexWorldX(arrays, firstCorner);
    const towardSecondY = vertexWorldY(arrays, secondCorner) - vertexWorldY(arrays, firstCorner);
    const towardThirdX = vertexWorldX(arrays, thirdCorner) - vertexWorldX(arrays, firstCorner);
    const towardThirdY = vertexWorldY(arrays, thirdCorner) - vertexWorldY(arrays, firstCorner);

    if (Math.abs(towardSecondX * towardThirdY - towardSecondY * towardThirdX) / 2 < minimumTriangleAreaSquareMetres) {
      flatBarTriangles += 1;
    }

    const root = findBar(firstCorner);

    for (const corner of [secondCorner, thirdCorner]) {
      const other = findBar(corner);

      if (other !== root) {
        barParent.set(other, root);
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

  const bentBars = [...barVertices.values()].filter((vertices) => vertices.length > 4).length;
  let badHeads = 0;
  let worstCorner = 0;
  let worstSpan = 0;
  let worstDepth = 0;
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
    const barCorners = barVertices.get(matchedBar) ?? [];

    for (const vertex of barCorners) {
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

    const approach = network.edges[network.edgeIndexById.get(edge.id) ?? -1];
    const control = approach ? signals.controls[approach.index] : undefined;
    let depthError = Number.POSITIVE_INFINITY;

    if (approach && control) {
      const stopLine = Math.min(Math.max(control.stopDistance, 0), approach.length);
      const innerOffset = approach.oneWay
        ? -approach.width / 2
        : approach.laneCount < 2
          ? 0
          : Math.ceil(approach.laneCount / 2) * (approach.width / approach.laneCount) - approach.width / 2;
      const expectedCorners = [stopLine, stopLine + barDepthMetres].flatMap((distance) =>
        [innerOffset, approach.width / 2].map((offset) => poseWithOffset(approach, distance, offset)),
      );
      depthError = Math.max(
        ...expectedCorners.map((expected) =>
          Math.min(...barCorners.map((vertex) => Math.hypot(vertexWorldX(arrays, vertex) - expected.x, vertexWorldY(arrays, vertex) - expected.y))),
        ),
      );
    }

    const cornerError = Math.hypot(cornerX - head.x, cornerY - head.y);
    worstCorner = Math.max(worstCorner, cornerError);
    worstSpan = Math.max(worstSpan, Math.abs(span - expectedSpan));
    worstDepth = Math.max(worstDepth, depthError);

    if (wrongSide || Math.abs(span - expectedSpan) > barSpanToleranceMetres || depthError > barDepthToleranceMetres) {
      badHeads += 1;

      if (barFailures.length < 3) {
        barFailures.push(
          `head ${head.id} on edge ${edge.id}: span ${span.toFixed(2)} m vs ${expectedSpan.toFixed(2)} m, corners ${depthError.toFixed(3)} m from the ${barDepthMetres} m deep bar on the stop line, before the stop line or across the kerb ${wrongSide}`,
        );
      }
    }
  }

  record(
    'stop bars at stop lines',
    badHeads === 0 && barVertices.size === heads.length && heads.length > 0 && flatBarTriangles === 0,
    `${barVertices.size} bars for ${heads.length} heads (${bentBars} bent over a polyline vertex), ${badHeads} heads without a matching bar, ` +
      `worst corner offset ${worstCorner.toFixed(3)} m, worst span error ${worstSpan.toFixed(3)} m, worst corner error of the ${barDepthMetres} m deep bar from stop line to far edge ${worstDepth.toFixed(3)} m, ` +
      `${flatBarTriangles} triangles under ${minimumTriangleAreaSquareMetres} m²${barFailures.length > 0 ? `; ${barFailures.join('; ')}` : ''}`,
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
