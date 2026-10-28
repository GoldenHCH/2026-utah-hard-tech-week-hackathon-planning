import type { CarState, Point, WorldData, WorldNode } from '../simulation/types';
import { CameraRig } from './cameras';
import type { CameraMode } from './cameras';
import { createBuildingMesh } from './buildings';
import { applyCarStateToMesh, createCarMesh, setCarHaloVisible } from './car';
import { createGraphOverlay } from './graph-overlay';
import type { Hud } from './hud';
import { createLandmarkLabels } from './landmarks';
import { attachNodePicker, createPickMarker, placePickMarker } from './node-picker';
import { createRoadNetwork } from './roads';
import { createSceneContext } from './scene';

const KEY_TO_CAMERA_MODE: Record<string, CameraMode> = {
  Digit1: 'orbit',
  Digit2: 'chase',
  Digit3: 'topdown',
  Numpad1: 'orbit',
  Numpad2: 'chase',
  Numpad3: 'topdown',
};

const MAXIMUM_FRAME_DELTA_SECONDS = 0.1;

export interface WorldRendererOptions {
  readonly world: WorldData;
  readonly carState: CarState;
  readonly hud: Hud;
  readonly nearestNode: (point: Point) => WorldNode;
}

export function startWorldRenderer({ world, carState, hud, nearestNode }: WorldRendererOptions): void {
  const container = hud.sceneRoot;
  const { renderer, labelRenderer, scene } = createSceneContext(container, world.bounds);

  scene.add(createRoadNetwork(world));
  scene.add(createBuildingMesh(world.buildings));
  scene.add(createLandmarkLabels(world.landmarks));

  const carMesh = createCarMesh();
  applyCarStateToMesh(carMesh, carState);
  scene.add(carMesh);

  const graphOverlay = createGraphOverlay(world);
  scene.add(graphOverlay);

  const pickMarker = createPickMarker();
  scene.add(pickMarker);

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

  attachNodePicker({
    domElement: renderer.domElement,
    getCamera: () => cameraRig.activeCamera,
    nearestNode,
    onPick: (node) => {
      console.log(`Picked node ${node.id} at (${node.x}, ${node.y})`);
      hud.showPickedNode(node);
      placePickMarker(pickMarker, node);
    },
  });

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
  let framesSinceReport = 0;
  let lastReportTime = performance.now();

  renderer.setAnimationLoop((frameTime: number) => {
    const deltaSeconds =
      previousFrameTime === null ? 0 : Math.min((frameTime - previousFrameTime) / 1000, MAXIMUM_FRAME_DELTA_SECONDS);
    previousFrameTime = frameTime;

    applyCarStateToMesh(carMesh, carState);
    cameraRig.update(deltaSeconds, carState);
    const activeCamera = cameraRig.activeCamera;
    renderer.render(scene, activeCamera);
    labelRenderer.render(scene, activeCamera);

    framesSinceReport++;
    const elapsedSinceReport = frameTime - lastReportTime;
    if (elapsedSinceReport >= 1000) {
      hud.setFramesPerSecond((framesSinceReport * 1000) / elapsedSinceReport);
      framesSinceReport = 0;
      lastReportTime = frameTime;
    }
  });
}
