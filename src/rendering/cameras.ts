import { MOUSE, OrthographicCamera, PerspectiveCamera, TOUCH, Vector3 } from 'three';
import type { Camera } from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { CarState, WorldBounds } from '../simulation/types';
import { setSceneVectorFromWorld, worldBoundsCenter, worldBoundsRadius } from './coordinates';

export type CameraMode = 'orbit' | 'chase' | 'topdown';

export const CAMERA_MODE_LABELS: Record<CameraMode, string> = {
  orbit: 'Orbit',
  chase: 'Chase',
  topdown: 'Top-down',
};

const CHASE_DISTANCE_BEHIND = 14;
const CHASE_HEIGHT = 6;
const CHASE_LOOK_AHEAD = 6;
const CHASE_LOOK_HEIGHT = 1.5;
const CHASE_SMOOTHING_PER_SECOND = 5;
const ORBIT_START_BACK_OFFSET = 0.28;
const ORBIT_START_HEIGHT = 0.11;
const ORBIT_START_TARGET_LEAD = 0.1;
const ORBIT_LANDSCAPE_FOV = 50;
const ORBIT_PORTRAIT_FOV = 68;
const TOP_DOWN_CAMERA_HEIGHT = 900;
const TOP_DOWN_FIT_MARGIN = 1.08;

export class CameraRig {
  readonly orbitCamera: PerspectiveCamera;
  readonly chaseCamera: PerspectiveCamera;
  readonly topDownCamera: OrthographicCamera;
  private readonly orbitControls: OrbitControls;
  private readonly topDownControls: OrbitControls;
  private readonly bounds: WorldBounds;
  private mode: CameraMode = 'orbit';
  private chaseNeedsSnap = true;
  private viewportAspect = 1;
  private readonly carPosition = new Vector3();
  private readonly carForward = new Vector3();
  private readonly desiredChasePosition = new Vector3();
  private readonly chaseLookTarget = new Vector3();

  constructor(domElement: HTMLElement, bounds: WorldBounds, carState: CarState) {
    this.bounds = bounds;
    const worldRadius = worldBoundsRadius(bounds);
    const worldCenter = worldBoundsCenter(bounds, new Vector3());
    setSceneVectorFromWorld(this.carPosition, carState.x, carState.y);

    this.orbitCamera = new PerspectiveCamera(ORBIT_LANDSCAPE_FOV, 1, 1, worldRadius * 10);
    const awayFromDowntown = new Vector3().subVectors(this.carPosition, worldCenter).setY(0);
    if (awayFromDowntown.length() < worldRadius * 0.1) {
      awayFromDowntown.set(0.3, 0, 1);
    }
    awayFromDowntown.normalize();
    this.orbitCamera.position
      .copy(this.carPosition)
      .addScaledVector(awayFromDowntown, worldRadius * ORBIT_START_BACK_OFFSET)
      .setY(worldRadius * ORBIT_START_HEIGHT);
    this.orbitControls = new OrbitControls(this.orbitCamera, domElement);
    this.orbitControls.target
      .copy(this.carPosition)
      .addScaledVector(awayFromDowntown, -worldRadius * ORBIT_START_TARGET_LEAD);
    this.orbitControls.enableDamping = true;
    this.orbitControls.dampingFactor = 0.08;
    this.orbitControls.maxPolarAngle = Math.PI / 2 - 0.04;
    this.orbitControls.minDistance = 8;
    this.orbitControls.maxDistance = worldRadius * 4;
    this.orbitControls.update();

    this.chaseCamera = new PerspectiveCamera(60, 1, 0.5, worldRadius * 10);

    this.topDownCamera = new OrthographicCamera(-1, 1, 1, -1, 1, TOP_DOWN_CAMERA_HEIGHT * 2);
    this.topDownCamera.up.set(0, 0, -1);
    this.topDownCamera.position.set(worldCenter.x, TOP_DOWN_CAMERA_HEIGHT, worldCenter.z);
    this.topDownControls = new OrbitControls(this.topDownCamera, domElement);
    this.topDownControls.target.copy(worldCenter);
    this.topDownControls.enableRotate = false;
    this.topDownControls.enableDamping = true;
    this.topDownControls.dampingFactor = 0.12;
    this.topDownControls.screenSpacePanning = true;
    this.topDownControls.zoomToCursor = true;
    this.topDownControls.minZoom = 0.6;
    this.topDownControls.maxZoom = 60;
    this.topDownControls.mouseButtons = { LEFT: MOUSE.PAN, MIDDLE: MOUSE.DOLLY, RIGHT: MOUSE.PAN };
    this.topDownControls.touches = { ONE: TOUCH.PAN, TWO: TOUCH.DOLLY_PAN };
    this.topDownControls.update();

    this.applyControlsEnabled();
  }

  get currentMode(): CameraMode {
    return this.mode;
  }

  get activeCamera(): Camera {
    if (this.mode === 'chase') {
      return this.chaseCamera;
    }
    if (this.mode === 'topdown') {
      return this.topDownCamera;
    }
    return this.orbitCamera;
  }

  setMode(mode: CameraMode): void {
    if (mode === 'chase' && this.mode !== 'chase') {
      this.chaseNeedsSnap = true;
    }
    this.mode = mode;
    this.applyControlsEnabled();
  }

  resize(width: number, height: number): void {
    this.viewportAspect = width / Math.max(height, 1);
    this.orbitCamera.aspect = this.viewportAspect;
    this.orbitCamera.fov = this.viewportAspect < 1 ? ORBIT_PORTRAIT_FOV : ORBIT_LANDSCAPE_FOV;
    this.orbitCamera.updateProjectionMatrix();
    this.chaseCamera.aspect = this.viewportAspect;
    this.chaseCamera.updateProjectionMatrix();

    const halfWorldWidth = (this.bounds.maxX - this.bounds.minX) / 2;
    const halfWorldHeight = (this.bounds.maxY - this.bounds.minY) / 2;
    const halfViewHeight = Math.max(halfWorldHeight, halfWorldWidth / this.viewportAspect) * TOP_DOWN_FIT_MARGIN;
    this.topDownCamera.top = halfViewHeight;
    this.topDownCamera.bottom = -halfViewHeight;
    this.topDownCamera.left = -halfViewHeight * this.viewportAspect;
    this.topDownCamera.right = halfViewHeight * this.viewportAspect;
    this.topDownCamera.updateProjectionMatrix();
  }

  update(deltaSeconds: number, carState: CarState): void {
    setSceneVectorFromWorld(this.carPosition, carState.x, carState.y);
    if (this.mode === 'orbit') {
      this.orbitControls.update(deltaSeconds);
      return;
    }
    if (this.mode === 'topdown') {
      this.topDownControls.update(deltaSeconds);
      return;
    }
    this.updateChaseCamera(deltaSeconds, carState.heading);
  }

  private updateChaseCamera(deltaSeconds: number, heading: number): void {
    this.carForward.set(Math.cos(heading), 0, -Math.sin(heading));
    this.desiredChasePosition
      .copy(this.carPosition)
      .addScaledVector(this.carForward, -CHASE_DISTANCE_BEHIND)
      .setY(CHASE_HEIGHT);
    this.chaseLookTarget
      .copy(this.carPosition)
      .addScaledVector(this.carForward, CHASE_LOOK_AHEAD)
      .setY(CHASE_LOOK_HEIGHT);
    if (this.chaseNeedsSnap) {
      this.chaseCamera.position.copy(this.desiredChasePosition);
      this.chaseNeedsSnap = false;
    } else {
      const blend = 1 - Math.exp(-CHASE_SMOOTHING_PER_SECOND * deltaSeconds);
      this.chaseCamera.position.lerp(this.desiredChasePosition, blend);
    }
    this.chaseCamera.lookAt(this.chaseLookTarget);
  }

  private applyControlsEnabled(): void {
    this.orbitControls.enabled = this.mode === 'orbit';
    this.topDownControls.enabled = this.mode === 'topdown';
  }
}
