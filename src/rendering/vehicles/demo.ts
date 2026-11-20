import {
  ACESFilmicToneMapping,
  Color,
  DirectionalLight,
  Fog,
  Group,
  HemisphereLight,
  InstancedMesh,
  Mesh,
  MeshLambertMaterial,
  PerspectiveCamera,
  PlaneGeometry,
  Scene,
  WebGLRenderer,
} from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { sceneXFromWorld, sceneZFromWorld } from '../coordinates';
import { countTrafficLights, createTrafficLightRenderer } from '../traffic-lights';
import { VEHICLE_BODY_COUNT } from './catalog';
import { createVehicleFleetRenderer } from './fleet';
import type { NpcVehicleRenderState, TrafficLightPhase, TrafficLightRenderState } from './types';

const DEMO_CAR_COUNT = 60;
const DEMO_SIGNAL_COUNT = 20;
const DEMO_APPROACH_HEADING = 0.38;
const SIGNAL_FACING = DEMO_APPROACH_HEADING + Math.PI;
const SIGNAL_PHASES: readonly TrafficLightPhase[] = ['red', 'green', 'yellow', 'green', 'off', 'red', 'green', 'yellow'];

export interface FleetDemoHandle {
  readonly dispose: () => void;
}

export function fleetDemoRequested(search?: string): boolean {
  const query = search ?? (typeof window === 'undefined' ? '' : window.location.search);

  return new URLSearchParams(query).get('fleetDemo') === '1';
}

export function mountFleetDemoIfRequested(container?: HTMLElement): FleetDemoHandle | undefined {
  if (!fleetDemoRequested() || typeof document === 'undefined') {
    return undefined;
  }

  return mountVehicleFleetDemo(container ?? document.body);
}

export function mountVehicleFleetDemo(container: HTMLElement): FleetDemoHandle {
  const host = document.createElement('div');
  host.style.cssText = 'position:fixed;inset:0;overflow:hidden;background:#bfd6ea;';
  container.appendChild(host);

  const badge = document.createElement('div');
  badge.style.cssText = [
    'position:absolute',
    'left:16px',
    'top:16px',
    'padding:10px 14px',
    'border-radius:12px',
    'background:rgba(15,23,32,0.84)',
    'color:#f8fafc',
    'font:600 14px/1.4 ui-sans-serif,system-ui,sans-serif',
    'letter-spacing:0.01em',
    'z-index:2',
    'pointer-events:none',
  ].join(';');
  badge.textContent = 'Loading vehicles…';
  host.appendChild(badge);

  const renderer = new WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.toneMapping = ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  renderer.domElement.style.display = 'block';
  renderer.domElement.style.width = '100%';
  renderer.domElement.style.height = '100%';
  host.appendChild(renderer.domElement);

  const scene = new Scene();
  scene.background = new Color(0xbfd6ea);
  scene.fog = new Fog(0xbfd6ea, 70, 240);
  scene.add(new HemisphereLight(0xe4f0ff, 0x6d6656, 1.5));
  const sun = new DirectionalLight(0xfff0dc, 2.2);
  sun.position.set(-30, 48, 22);
  scene.add(sun);

  const cars = createDemoCars();
  const lights = createDemoLights();
  const fleet = createVehicleFleetRenderer();
  const signals = createTrafficLightRenderer(countTrafficLights(lights));
  scene.add(fleet.group, signals.group);

  const ground = new Mesh(new PlaneGeometry(220, 160), new MeshLambertMaterial({ color: 0x6a7064 }));
  ground.rotation.x = -Math.PI / 2;
  ground.position.set(sceneXFromWorld(36), -0.04, sceneZFromWorld(0));
  ground.name = 'fleet-demo-ground';
  scene.add(ground);

  const camera = new PerspectiveCamera(42, 1, 0.2, 500);
  camera.position.set(sceneXFromWorld(-12), 14, sceneZFromWorld(-20));
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(sceneXFromWorld(32), 1.3, sceneZFromWorld(0));
  controls.enableDamping = true;
  controls.maxPolarAngle = Math.PI / 2 - 0.04;
  controls.update();

  const resize = (): void => {
    const width = Math.max(host.clientWidth, 1);
    const height = Math.max(host.clientHeight, 1);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    renderer.setSize(width, height, false);
  };
  resize();
  const resizeObserver = new ResizeObserver(resize);
  resizeObserver.observe(host);

  let disposed = false;
  let frame = 0;
  let vehiclesReady = false;
  let publishedDraws = -1;

  void fleet.ready
    .then(() => {
      vehiclesReady = true;
    })
    .catch((error: unknown) => {
      console.error(error);
      badge.textContent = 'Vehicle models failed to load.';
      host.dataset.ready = 'error';
    });

  const tick = (): void => {
    if (disposed) {
      return;
    }

    frame = requestAnimationFrame(tick);
    controls.update();
    fleet.update(cars);
    signals.update(lights);
    renderer.render(scene, camera);
    const draws = countInstancedDraws(fleet.group) + countInstancedDraws(signals.group);

    if (draws !== publishedDraws) {
      publishedDraws = draws;
      host.dataset.draws = String(draws);
      badge.textContent = `${DEMO_CAR_COUNT} cars · ${DEMO_SIGNAL_COUNT} signals · ${draws} draw calls`;
    }

    if (vehiclesReady && host.dataset.ready !== 'true') {
      host.dataset.ready = 'true';
    }
  };
  tick();

  return {
    dispose() {
      if (disposed) {
        return;
      }

      disposed = true;
      cancelAnimationFrame(frame);
      resizeObserver.disconnect();
      controls.dispose();
      disposeObject(fleet.group);
      disposeObject(signals.group);
      ground.geometry.dispose();
      const groundMaterial = ground.material;

      if (!Array.isArray(groundMaterial)) {
        groundMaterial.dispose();
      }

      renderer.dispose();
      host.remove();
    },
  };
}

function createDemoCars(): NpcVehicleRenderState[] {
  const cars: NpcVehicleRenderState[] = [];
  const columns = DEMO_CAR_COUNT / VEHICLE_BODY_COUNT;

  for (let row = 0; row < VEHICLE_BODY_COUNT; row += 1) {
    for (let column = 0; column < columns; column += 1) {
      cars.push({
        id: row * columns + column,
        x: 18 + column * 7.2,
        y: (row - (VEHICLE_BODY_COUNT - 1) / 2) * 8.4,
        heading: Math.PI + 0.38 + (column - (columns - 1) / 2) * 0.045,
        bodyType: row,
        colorIndex: column + row * 3,
      });
    }
  }

  return cars;
}

function createDemoLights(): TrafficLightRenderState[] {
  const lights: TrafficLightRenderState[] = [];

  for (let index = 0; index < DEMO_SIGNAL_COUNT; index += 1) {
    const stop = index % 5 === 4;
    const y = (index - (DEMO_SIGNAL_COUNT - 1) / 2) * 4.8;

    if (stop) {
      lights.push({
        id: index,
        x: 7.5,
        y,
        heading: SIGNAL_FACING,
        phase: 'off',
        kind: 'stop',
      });
      continue;
    }

    lights.push({
      id: index,
      x: 3.2,
      y,
      heading: SIGNAL_FACING,
      phase: SIGNAL_PHASES[index % SIGNAL_PHASES.length] ?? 'red',
    });
  }

  return lights;
}

function countInstancedDraws(group: Group): number {
  let draws = 0;
  group.traverse((child) => {
    if (child instanceof InstancedMesh && child.visible && child.count > 0) {
      draws += 1;
    }
  });

  return draws;
}

function disposeObject(root: Group): void {
  root.traverse((child) => {
    if (!(child instanceof Mesh)) {
      return;
    }

    child.geometry.dispose();
    const materials = Array.isArray(child.material) ? child.material : [child.material];

    for (const material of materials) {
      material.dispose();
    }
  });
}
