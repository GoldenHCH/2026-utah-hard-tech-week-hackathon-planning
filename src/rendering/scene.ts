import {
  ACESFilmicToneMapping,
  CanvasTexture,
  DirectionalLight,
  Fog,
  HemisphereLight,
  LinearFilter,
  Mesh,
  MeshLambertMaterial,
  PlaneGeometry,
  Scene,
  SRGBColorSpace,
  Vector3,
  WebGLRenderer,
} from 'three';
import { CSS2DRenderer } from 'three/examples/jsm/renderers/CSS2DRenderer.js';
import type { WorldBounds } from '../simulation/types';
import { worldBoundsCenter, worldBoundsRadius } from './coordinates';
import { cappedPixelRatio } from './device-profile';

const FOG_COLOR = 0xd5c8b8;
const GROUND_COLOR = 0x7a7468;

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
  renderer.setPixelRatio(cappedPixelRatio());
  renderer.toneMapping = ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  renderer.shadowMap.enabled = false;
  renderer.domElement.classList.add('scene-canvas');
  container.appendChild(renderer.domElement);

  const labelRenderer = new CSS2DRenderer();
  labelRenderer.domElement.classList.add('label-layer');
  container.appendChild(labelRenderer.domElement);

  const scene = new Scene();
  scene.background = createSkyBackground();
  scene.fog = new Fog(FOG_COLOR, worldRadius * 1.3, worldRadius * 5);

  const hemisphereLight = new HemisphereLight(0xfff1e2, 0x8a7764, 1.32);
  scene.add(hemisphereLight);

  const sunLight = new DirectionalLight(0xffd7a8, 2.4);
  sunLight.position.set(-0.52, 0.92, 0.28).multiplyScalar(worldRadius);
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

function createSkyBackground(): CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 2;
  canvas.height = 512;
  const context = canvas.getContext('2d');

  if (!context) {
    throw new Error('Could not create the sky gradient.');
  }

  const gradient = context.createLinearGradient(0, 0, 0, canvas.height);
  gradient.addColorStop(0, '#8eb6dc');
  gradient.addColorStop(0.42, '#c5d7e8');
  gradient.addColorStop(0.74, '#e6d4c3');
  gradient.addColorStop(1, '#d8c4b0');
  context.fillStyle = gradient;
  context.fillRect(0, 0, canvas.width, canvas.height);

  const texture = new CanvasTexture(canvas);
  texture.colorSpace = SRGBColorSpace;
  texture.magFilter = LinearFilter;
  texture.minFilter = LinearFilter;
  texture.generateMipmaps = false;
  texture.name = 'sky-gradient';

  return texture;
}
