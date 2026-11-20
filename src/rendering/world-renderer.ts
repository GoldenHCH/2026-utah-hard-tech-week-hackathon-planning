import type { CarState, Point, WorldData } from '../simulation/types';
import { CameraRig } from './cameras';
import type { CameraMode } from './cameras';
import { createBuildingMesh } from './buildings';
import { applyCarStateToMesh, createCarMesh, setCarHaloVisible } from './car';
import { createGraphOverlay } from './graph-overlay';
import type { Hud } from './hud';
import { targetFramesPerSecond } from './device-profile';
import { createLandmarkLabels, keepLandmarkLabelsInView } from './landmarks';
import { createRideOverlay } from './ride-overlay';
import type { RideOverlay } from './ride-overlay';
import { attachGroundPicker } from './ground-picker';
import { createRoadNetwork } from './roads';
import { createSceneContext } from './scene';
import { countTrafficLights, createTrafficLightRenderer } from './traffic-lights';
import { createVehicleFleetRenderer } from './vehicles/fleet';
import type { NpcVehicleRenderState, TrafficLightRenderState } from './vehicles/types';

const KEY_TO_CAMERA_MODE: Record<string, CameraMode> = {
  Digit1: 'orbit',
  Digit2: 'chase',
  Digit3: 'topdown',
  Numpad1: 'orbit',
  Numpad2: 'chase',
  Numpad3: 'topdown',
};

const MAXIMUM_FRAME_DELTA_SECONDS = 0.1;
const FRAME_INTERVAL_TOLERANCE_MILLISECONDS = 1;
const NO_NPC_VEHICLES: readonly NpcVehicleRenderState[] = [];
const NO_TRAFFIC_LIGHTS: readonly TrafficLightRenderState[] = [];

export interface WorldRendererOptions {
  readonly world: WorldData;
  readonly carState: CarState;
  readonly hud: Hud;
  readonly getNpcVehicles?: () => readonly NpcVehicleRenderState[];
  readonly getTrafficLights?: () => readonly TrafficLightRenderState[];
  readonly onGroundTap?: (point: Point) => void;
  readonly onFrame?: (deltaSeconds: number) => void;
}

export interface RenderFrameStats {
  readonly drawCalls: number;
  readonly triangles: number;
  readonly trafficUpdateMilliseconds: number;
  readonly renderMilliseconds: number;
}

export interface WorldRendererHandle {
  readonly overlay: RideOverlay;
  getFrameStats(): RenderFrameStats;
  setCameraMode(mode: CameraMode): void;
  getCameraMode(): CameraMode;
}

export function startWorldRenderer({
  world,
  carState,
  hud,
  getNpcVehicles,
  getTrafficLights,
  onGroundTap,
  onFrame,
}: WorldRendererOptions): WorldRendererHandle {
  const container = hud.sceneRoot;
  const { renderer, labelRenderer, scene } = createSceneContext(container, world.bounds);

  scene.add(createRoadNetwork(world));
  scene.add(createBuildingMesh(world.buildings));
  scene.add(createLandmarkLabels(world.landmarks));

  const carMesh = createCarMesh();
  applyCarStateToMesh(carMesh, carState);
  scene.add(carMesh);

  const fleet = createVehicleFleetRenderer();
  const trafficLights = createTrafficLightRenderer(countTrafficLights(getTrafficLights?.() ?? NO_TRAFFIC_LIGHTS));
  scene.add(fleet.group, trafficLights.group);
  void fleet.ready.catch((error: unknown) => {
    console.error('NPC fleet failed to load.', error);
  });

  if (!getNpcVehicles) {
    void fleet.ready.then(() => fleet.update(NO_NPC_VEHICLES));
  }

  if (!getTrafficLights) {
    trafficLights.update(NO_TRAFFIC_LIGHTS);
  }

  hud.setNpcCount(0);

  const graphOverlay = createGraphOverlay(world);
  scene.add(graphOverlay);

  const overlay = createRideOverlay();
  scene.add(overlay.group);

  const cameraRig = new CameraRig(renderer.domElement, world.bounds, carState);

  const setCameraMode = (mode: CameraMode): void => {
    cameraRig.setMode(mode);
    setCarHaloVisible(carMesh, mode !== 'chase');
    hud.setCameraMode(mode);
  };
  const toggleGraphOverlay = (): void => {
    graphOverlay.visible = !graphOverlay.visible;
    hud.setGraphVisible(graphOverlay.visible);
  };

  hud.setWorldCounts(world);
  hud.setCameraMode(cameraRig.currentMode);
  hud.setGraphVisible(graphOverlay.visible);
  hud.onCameraModeRequested(setCameraMode);
  hud.onGraphToggleRequested(toggleGraphOverlay);

  window.addEventListener('keydown', (event) => {
    if (event.metaKey || event.ctrlKey || event.altKey || event.repeat) {
      return;
    }
    const mode = KEY_TO_CAMERA_MODE[event.code];
    if (mode) {
      setCameraMode(mode);
      return;
    }
    if (event.code === 'KeyG') {
      toggleGraphOverlay();
    }
  });

  if (onGroundTap) {
    attachGroundPicker({
      domElement: renderer.domElement,
      getCamera: () => cameraRig.activeCamera,
      onTap: onGroundTap,
    });
  }

  const resizeToContainer = (): void => {
    const width = Math.max(container.clientWidth, 1);
    const height = Math.max(container.clientHeight, 1);
    renderer.setSize(width, height);
    labelRenderer.setSize(width, height);
    cameraRig.resize(width, height);
  };
  resizeToContainer();
  new ResizeObserver(resizeToContainer).observe(container);

  let previousFrameTime: number | null = null;
  let frameSlotTime: number | null = null;
  let framesSinceReport = 0;
  let lastReportTime = performance.now();
  let frameStats: RenderFrameStats = { drawCalls: 0, triangles: 0, trafficUpdateMilliseconds: 0, renderMilliseconds: 0 };
  const frameIntervalMilliseconds = 1000 / targetFramesPerSecond();

  document.addEventListener('visibilitychange', () => {
    previousFrameTime = null;
    frameSlotTime = null;
    framesSinceReport = 0;
    lastReportTime = performance.now();
  });

  renderer.setAnimationLoop((frameTime: number) => {
    if (document.hidden) {
      return;
    }

    if (frameSlotTime !== null) {
      const sinceSlot = frameTime - frameSlotTime;

      if (sinceSlot < frameIntervalMilliseconds - FRAME_INTERVAL_TOLERANCE_MILLISECONDS) {
        return;
      }

      const elapsedIntervals = Math.max(1, Math.floor((sinceSlot + FRAME_INTERVAL_TOLERANCE_MILLISECONDS) / frameIntervalMilliseconds));
      frameSlotTime += elapsedIntervals * frameIntervalMilliseconds;
    } else {
      frameSlotTime = frameTime;
    }

    const deltaSeconds =
      previousFrameTime === null ? 0 : Math.min((frameTime - previousFrameTime) / 1000, MAXIMUM_FRAME_DELTA_SECONDS);
    previousFrameTime = frameTime;

    onFrame?.(deltaSeconds);
    const trafficStartedAt = performance.now();

    if (getNpcVehicles) {
      const npcVehicles = getNpcVehicles();
      fleet.update(npcVehicles);
      hud.setNpcCount(npcVehicles.length);
    }

    if (getTrafficLights) {
      trafficLights.update(getTrafficLights());
    }

    const renderStartedAt = performance.now();
    applyCarStateToMesh(carMesh, carState);
    cameraRig.update(deltaSeconds, carState);
    const activeCamera = cameraRig.activeCamera;
    renderer.render(scene, activeCamera);
    labelRenderer.render(scene, activeCamera);
    frameStats = {
      drawCalls: renderer.info.render.calls,
      triangles: renderer.info.render.triangles,
      trafficUpdateMilliseconds: renderStartedAt - trafficStartedAt,
      renderMilliseconds: performance.now() - renderStartedAt,
    };
    keepLandmarkLabelsInView(labelRenderer.domElement);

    framesSinceReport++;
    const elapsedSinceReport = frameTime - lastReportTime;
    if (elapsedSinceReport >= 1000) {
      hud.setFramesPerSecond((framesSinceReport * 1000) / elapsedSinceReport);
      framesSinceReport = 0;
      lastReportTime = frameTime;
    }
  });

  return {
    overlay,
    getFrameStats: () => frameStats,
    setCameraMode,
    getCameraMode: () => cameraRig.currentMode,
  };
}
