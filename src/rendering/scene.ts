import {
  ACESFilmicToneMapping,
  Color,
  DirectionalLight,
  Fog,
  HemisphereLight,
  Mesh,
  MeshLambertMaterial,
  PlaneGeometry,
  Scene,
  Vector3,
  WebGLRenderer,
} from 'three';
import { CSS2DRenderer } from 'three/examples/jsm/renderers/CSS2DRenderer.js';
import type { WorldBounds } from '../simulation/types';
import { worldBoundsCenter, worldBoundsRadius } from './coordinates';

const SKY_COLOR = 0xbfd6ea;
const GROUND_COLOR = 0x777c6c;

export const GROUND_LAYER_RENDER_ORDER = -100;

export interface SceneContext {
  readonly renderer: WebGLRenderer;
  readonly labelRenderer: CSS2DRenderer;
  readonly scene: Scene;
  readonly ground: Mesh;
  readonly worldCenter: Vector3;
  readonly worldRadius: number;
}

export function createSceneContext(container: HTMLElement, bounds: WorldBounds): SceneContext {
  const worldCenter = worldBoundsCenter(bounds, new Vector3());
  const worldRadius = worldBoundsRadius(bounds);

  const renderer = new WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.toneMapping = ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  renderer.shadowMap.enabled = false;
  renderer.domElement.classList.add('scene-canvas');
  container.appendChild(renderer.domElement);

  const labelRenderer = new CSS2DRenderer();
  labelRenderer.domElement.classList.add('label-layer');
  container.appendChild(labelRenderer.domElement);

  const scene = new Scene();
  scene.background = new Color(SKY_COLOR);
  scene.fog = new Fog(SKY_COLOR, worldRadius * 1.3, worldRadius * 5);

  const hemisphereLight = new HemisphereLight(0xe4f0ff, 0x6d6656, 1.5);
  scene.add(hemisphereLight);

  const sunLight = new DirectionalLight(0xfff0dc, 2.2);
  sunLight.position.set(-0.45, 1, 0.3).multiplyScalar(worldRadius);
  sunLight.target.position.copy(worldCenter);
  scene.add(sunLight, sunLight.target);

  const groundSize = worldRadius * 12;
  const ground = new Mesh(
    new PlaneGeometry(groundSize, groundSize),
    new MeshLambertMaterial({ color: GROUND_COLOR, depthWrite: false }),
  );
  ground.rotation.x = -Math.PI / 2;
  ground.position.copy(worldCenter);
  ground.name = 'ground';
  ground.renderOrder = GROUND_LAYER_RENDER_ORDER;
  scene.add(ground);

  return { renderer, labelRenderer, scene, ground, worldCenter, worldRadius };
}
