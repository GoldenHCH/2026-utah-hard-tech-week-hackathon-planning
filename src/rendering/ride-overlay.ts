import { ConeGeometry, CylinderGeometry, Group, Mesh, MeshBasicMaterial, MeshLambertMaterial, RingGeometry } from 'three';
import type { InterleavedBufferAttribute } from 'three';
import { CSS2DObject } from 'three/examples/jsm/renderers/CSS2DRenderer.js';
import { Line2 } from 'three/examples/jsm/lines/Line2.js';
import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js';
import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js';
import { LineSegments2 } from 'three/examples/jsm/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/examples/jsm/lines/LineSegmentsGeometry.js';
import type { Point } from '../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';

export interface RideOverlay {
  readonly group: Group;
  setPickup(point: Point | null): void;
  setDropoff(point: Point | null): void;
  setPlannedPath(points: readonly Point[]): void;
  setTrail(points: readonly Point[]): void;
  clear(): void;
}

const PICKUP_COLOR = 0x22c55e;
const DROPOFF_COLOR = 0xef4444;
const PLANNED_PATH_COLOR = 0x22d3ee;
const TRAIL_COLOR = 0xf97316;
const PIN_POLE_HEIGHT = 3.5;
const PIN_POLE_RADIUS = 0.25;
const PIN_HEAD_HEIGHT = 2.5;
const PIN_HEAD_RADIUS = 1.4;
const PIN_RING_INNER_RADIUS = 4.5;
const PIN_RING_OUTER_RADIUS = 6.5;
const PIN_RING_HEIGHT = 0.4;
const PLANNED_PATH_HEIGHT = 0.35;
const PLANNED_PATH_WIDTH_PIXELS = 3;
const PLANNED_PATH_DASH_METERS = 9;
const PLANNED_PATH_GAP_METERS = 5;
const TRAIL_HEIGHT = 0.3;
const TRAIL_WIDTH_PIXELS = 6;
const TRAIL_CAPACITY_POINTS = 20000;
const FLOATS_PER_SEGMENT = 6;
const OVERLAY_RENDER_ORDER = 20;

function createPin(color: number, badgeText: string, badgeModifier: string): Group {
  const pin = new Group();
  pin.name = `${badgeModifier}-pin`;
  pin.visible = false;

  const material = new MeshLambertMaterial({ color });
  const pole = new Mesh(new CylinderGeometry(PIN_POLE_RADIUS, PIN_POLE_RADIUS, PIN_POLE_HEIGHT, 8), material);
  pole.position.y = PIN_POLE_HEIGHT / 2;

  const head = new Mesh(new ConeGeometry(PIN_HEAD_RADIUS, PIN_HEAD_HEIGHT, 20), material);
  head.rotation.x = Math.PI;
  head.position.y = PIN_POLE_HEIGHT + PIN_HEAD_HEIGHT / 2;

  const ring = new Mesh(
    new RingGeometry(PIN_RING_INNER_RADIUS, PIN_RING_OUTER_RADIUS, 40),
    new MeshBasicMaterial({ color, transparent: true, opacity: 0.85, depthTest: false, depthWrite: false }),
  );
  ring.rotation.x = -Math.PI / 2;
  ring.position.y = PIN_RING_HEIGHT;
  ring.renderOrder = OVERLAY_RENDER_ORDER + 2;

  const markerElement = document.createElement('div');
  markerElement.className = `ride-pin-marker ride-pin-marker--${badgeModifier}`;
  const markerLabel = document.createElement('span');
  markerLabel.className = 'ride-pin-marker-label';
  markerLabel.textContent = badgeText;
  markerElement.append(markerLabel);
  const marker = new CSS2DObject(markerElement);
  marker.position.y = PIN_RING_HEIGHT;

  pin.add(pole, head, ring, marker);
  return pin;
}

function placePin(pin: Group, point: Point | null): void {
  if (!point) {
    pin.visible = false;
    return;
  }
  pin.position.set(sceneXFromWorld(point[0]), 0, sceneZFromWorld(point[1]));
  pin.visible = true;
}

function flattenPoints(points: readonly Point[], height: number): number[] {
  const positions: number[] = [];
  for (const point of points) {
    positions.push(sceneXFromWorld(point[0]), height, sceneZFromWorld(point[1]));
  }
  return positions;
}

function createPlannedPathLine(): Line2 {
  const line = new Line2(
    new LineGeometry(),
    new LineMaterial({
      color: PLANNED_PATH_COLOR,
      linewidth: PLANNED_PATH_WIDTH_PIXELS,
      dashed: true,
      dashSize: PLANNED_PATH_DASH_METERS,
      gapSize: PLANNED_PATH_GAP_METERS,
      transparent: true,
      opacity: 0.95,
    }),
  );
  line.name = 'planned-path';
  line.frustumCulled = false;
  line.renderOrder = OVERLAY_RENDER_ORDER + 1;
  line.visible = false;
  return line;
}

class TrailLine {
  readonly line: LineSegments2;
  private readonly segmentPositions: Float32Array;
  private readonly segmentAttribute: InterleavedBufferAttribute;
  private pointCount = 0;
  private lastSceneX = 0;
  private lastSceneZ = 0;

  constructor() {
    const geometry = new LineSegmentsGeometry();
    geometry.setPositions(new Float32Array((TRAIL_CAPACITY_POINTS - 1) * FLOATS_PER_SEGMENT));
    const instanceStart = geometry.getAttribute('instanceStart');
    if (!('data' in instanceStart)) {
      throw new Error('Trail geometry is missing its interleaved segment buffer.');
    }
    this.segmentAttribute = instanceStart;
    const segmentArray = instanceStart.data.array;
    if (!(segmentArray instanceof Float32Array)) {
      throw new Error('Trail segment buffer is not a Float32Array.');
    }
    this.segmentPositions = segmentArray;
    geometry.instanceCount = 0;

    this.line = new LineSegments2(
      geometry,
      new LineMaterial({ color: TRAIL_COLOR, linewidth: TRAIL_WIDTH_PIXELS }),
    );
    this.line.name = 'trail';
    this.line.frustumCulled = false;
    this.line.renderOrder = OVERLAY_RENDER_ORDER;
    this.line.visible = false;
  }

  update(points: readonly Point[]): void {
    if (points.length < this.pointCount) {
      this.reset();
    }
    const targetCount = Math.min(points.length, TRAIL_CAPACITY_POINTS);
    if (targetCount === this.pointCount) {
      return;
    }
    const firstNewSegment = Math.max(this.pointCount - 1, 0);
    for (let index = this.pointCount; index < targetCount; index++) {
      const point = points[index];
      if (!point) {
        break;
      }
      const sceneX = sceneXFromWorld(point[0]);
      const sceneZ = sceneZFromWorld(point[1]);
      if (index > 0) {
        const offset = (index - 1) * FLOATS_PER_SEGMENT;
        this.segmentPositions[offset] = this.lastSceneX;
        this.segmentPositions[offset + 1] = TRAIL_HEIGHT;
        this.segmentPositions[offset + 2] = this.lastSceneZ;
        this.segmentPositions[offset + 3] = sceneX;
        this.segmentPositions[offset + 4] = TRAIL_HEIGHT;
        this.segmentPositions[offset + 5] = sceneZ;
      }
      this.lastSceneX = sceneX;
      this.lastSceneZ = sceneZ;
      this.pointCount = index + 1;
    }
    const segmentCount = Math.max(this.pointCount - 1, 0);
    const buffer = this.segmentAttribute.data;
    buffer.addUpdateRange(firstNewSegment * FLOATS_PER_SEGMENT, (segmentCount - firstNewSegment) * FLOATS_PER_SEGMENT);
    buffer.needsUpdate = true;
    this.line.geometry.instanceCount = segmentCount;
    this.line.visible = segmentCount > 0;
  }

  reset(): void {
    this.pointCount = 0;
    this.line.geometry.instanceCount = 0;
    this.line.visible = false;
  }
}

export function createRideOverlay(): RideOverlay {
  const group = new Group();
  group.name = 'ride-overlay';

  const pickupPin = createPin(PICKUP_COLOR, 'Pickup', 'pickup');
  const dropoffPin = createPin(DROPOFF_COLOR, 'Drop-off', 'dropoff');
  const plannedPath = createPlannedPathLine();
  const trail = new TrailLine();
  group.add(trail.line, plannedPath, pickupPin, dropoffPin);

  const setPlannedPath = (points: readonly Point[]): void => {
    if (points.length < 2) {
      plannedPath.visible = false;
      return;
    }
    const geometry = new LineGeometry();
    geometry.setPositions(flattenPoints(points, PLANNED_PATH_HEIGHT));
    plannedPath.geometry.dispose();
    plannedPath.geometry = geometry;
    plannedPath.computeLineDistances();
    plannedPath.visible = true;
  };

  return {
    group,
    setPickup: (point) => placePin(pickupPin, point),
    setDropoff: (point) => placePin(dropoffPin, point),
    setPlannedPath,
    setTrail: (points) => trail.update(points),
    clear: () => {
      placePin(pickupPin, null);
      placePin(dropoffPin, null);
      plannedPath.visible = false;
      trail.reset();
    },
  };
}
