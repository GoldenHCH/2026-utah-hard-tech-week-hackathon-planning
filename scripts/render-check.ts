import { readFileSync } from 'node:fs';
import { InstancedMesh, Matrix4, Vector3 } from 'three';
import { RideSimulation } from '../src/integration/ride-simulation';
import { sceneXFromWorld, sceneZFromWorld } from '../src/rendering/coordinates';
import { createTrafficLightStates, syncTrafficLightStates } from '../src/rendering/traffic-light-states';
import { countTrafficLights, createTrafficLightRenderer } from '../src/rendering/traffic-lights';
import type { TrafficLightRenderer } from '../src/rendering/traffic-lights';
import { blendProgress, createNpcPoseBlender, NPC_TRAFFIC_STEP_SECONDS, shortestTurn } from '../src/rendering/vehicles/pose-blend';
import type { NpcVehicleRenderState, TrafficLightRenderState } from '../src/rendering/vehicles/types';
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

for (const vehicleCount of vehicleCounts) {
  checkTrafficLights(vehicleCount);
}

checkCapacityGuard();
checkBlendHelper();
checkStepLength();
checkCadence(1);
checkCadence(5);
checkCadence(20);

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
