import {
  BufferGeometry,
  Color,
  Float32BufferAttribute,
  Group,
  Mesh,
  MeshLambertMaterial,
  Uint32BufferAttribute,
} from 'three';
import type { HighwayType, Point, WorldData, WorldEdge } from '../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';
import { GROUND_LAYER_RENDER_ORDER } from './scene';

const ROAD_SURFACE_HEIGHT = 0.05;
const LANE_MARKING_HEIGHT = 0.07;
const JUNCTION_SEGMENTS = 12;
const MINIMUM_MITER_DOT = 0.35;
const DASH_LENGTH = 3;
const DASH_PERIOD = 9;
const DASH_HALF_WIDTH = 0.08;

const HIGHWAY_DRAW_RANK: Record<HighwayType, number> = {
  unclassified: 0,
  residential: 1,
  tertiary: 2,
  secondary: 3,
  primary: 4,
};

const HIGHWAY_COLORS: Record<HighwayType, Color> = {
  unclassified: new Color(0x3b3d41),
  residential: new Color(0x3d4044),
  tertiary: new Color(0x42454a),
  secondary: new Color(0x474a50),
  primary: new Color(0x53575e),
};

const LANE_MARKING_COLOR = new Color(0xc9c9bf);

class TriangleBuffers {
  readonly positions: number[] = [];
  readonly colors: number[] = [];
  readonly indices: number[] = [];

  get vertexCount(): number {
    return this.positions.length / 3;
  }

  addVertex(sceneX: number, height: number, sceneZ: number, color: Color): number {
    const index = this.vertexCount;
    this.positions.push(sceneX, height, sceneZ);
    this.colors.push(color.r, color.g, color.b);
    return index;
  }

  addTriangle(a: number, b: number, c: number): void {
    this.indices.push(a, b, c);
  }

  toGeometry(): BufferGeometry {
    const geometry = new BufferGeometry();
    const vertexCount = this.vertexCount;
    const normals = new Float32Array(vertexCount * 3);
    for (let vertexIndex = 0; vertexIndex < vertexCount; vertexIndex++) {
      normals[vertexIndex * 3 + 1] = 1;
    }
    geometry.setAttribute('position', new Float32BufferAttribute(this.positions, 3));
    geometry.setAttribute('normal', new Float32BufferAttribute(normals, 3));
    geometry.setAttribute('color', new Float32BufferAttribute(this.colors, 3));
    geometry.setIndex(new Uint32BufferAttribute(this.indices, 1));
    geometry.computeBoundingSphere();
    return geometry;
  }
}

interface ScenePolyline {
  readonly xs: number[];
  readonly zs: number[];
}

function toScenePolyline(points: readonly Point[]): ScenePolyline {
  const xs: number[] = [];
  const zs: number[] = [];
  for (const [worldX, worldY] of points) {
    const sceneX = sceneXFromWorld(worldX);
    const sceneZ = sceneZFromWorld(worldY);
    const lastIndex = xs.length - 1;
    if (lastIndex >= 0 && xs[lastIndex] === sceneX && zs[lastIndex] === sceneZ) {
      continue;
    }
    xs.push(sceneX);
    zs.push(sceneZ);
  }
  return { xs, zs };
}

function segmentNormal(polyline: ScenePolyline, segmentIndex: number): [number, number] {
  const deltaX = (polyline.xs[segmentIndex + 1] ?? 0) - (polyline.xs[segmentIndex] ?? 0);
  const deltaZ = (polyline.zs[segmentIndex + 1] ?? 0) - (polyline.zs[segmentIndex] ?? 0);
  const length = Math.hypot(deltaX, deltaZ) || 1;
  return [-deltaZ / length, deltaX / length];
}

function appendRibbon(buffers: TriangleBuffers, polyline: ScenePolyline, halfWidth: number, color: Color): void {
  const pointCount = polyline.xs.length;
  if (pointCount < 2) {
    return;
  }
  const segmentNormals: [number, number][] = [];
  for (let segmentIndex = 0; segmentIndex < pointCount - 1; segmentIndex++) {
    segmentNormals.push(segmentNormal(polyline, segmentIndex));
  }

  let previousLeft = -1;
  let previousRight = -1;
  for (let pointIndex = 0; pointIndex < pointCount; pointIndex++) {
    const incoming = segmentNormals[pointIndex - 1] ?? segmentNormals[pointIndex] ?? [0, 0];
    const outgoing = segmentNormals[pointIndex] ?? incoming;
    let miterX = incoming[0] + outgoing[0];
    let miterZ = incoming[1] + outgoing[1];
    const miterLength = Math.hypot(miterX, miterZ);
    if (miterLength < 1e-6) {
      miterX = outgoing[0];
      miterZ = outgoing[1];
    } else {
      miterX /= miterLength;
      miterZ /= miterLength;
    }
    const miterScale = halfWidth / Math.max(miterX * outgoing[0] + miterZ * outgoing[1], MINIMUM_MITER_DOT);
    const centerX = polyline.xs[pointIndex] ?? 0;
    const centerZ = polyline.zs[pointIndex] ?? 0;
    const left = buffers.addVertex(centerX + miterX * miterScale, ROAD_SURFACE_HEIGHT, centerZ + miterZ * miterScale, color);
    const right = buffers.addVertex(centerX - miterX * miterScale, ROAD_SURFACE_HEIGHT, centerZ - miterZ * miterScale, color);
    if (previousLeft >= 0) {
      buffers.addTriangle(previousLeft, left, previousRight);
      buffers.addTriangle(previousRight, left, right);
    }
    previousLeft = left;
    previousRight = right;
  }
}

function appendJunctionDisc(buffers: TriangleBuffers, sceneX: number, sceneZ: number, radius: number, color: Color): void {
  const center = buffers.addVertex(sceneX, ROAD_SURFACE_HEIGHT, sceneZ, color);
  const firstRim = buffers.vertexCount;
  for (let segment = 0; segment < JUNCTION_SEGMENTS; segment++) {
    const angle = (segment / JUNCTION_SEGMENTS) * Math.PI * 2;
    buffers.addVertex(sceneX + Math.cos(angle) * radius, ROAD_SURFACE_HEIGHT, sceneZ + Math.sin(angle) * radius, color);
  }
  for (let segment = 0; segment < JUNCTION_SEGMENTS; segment++) {
    const current = firstRim + segment;
    const next = firstRim + ((segment + 1) % JUNCTION_SEGMENTS);
    buffers.addTriangle(center, next, current);
  }
}

function appendFlatQuad(
  buffers: TriangleBuffers,
  startX: number,
  startZ: number,
  endX: number,
  endZ: number,
  normalX: number,
  normalZ: number,
  halfWidth: number,
): void {
  const offsetX = normalX * halfWidth;
  const offsetZ = normalZ * halfWidth;
  const startLeft = buffers.addVertex(startX + offsetX, LANE_MARKING_HEIGHT, startZ + offsetZ, LANE_MARKING_COLOR);
  const startRight = buffers.addVertex(startX - offsetX, LANE_MARKING_HEIGHT, startZ - offsetZ, LANE_MARKING_COLOR);
  const endLeft = buffers.addVertex(endX + offsetX, LANE_MARKING_HEIGHT, endZ + offsetZ, LANE_MARKING_COLOR);
  const endRight = buffers.addVertex(endX - offsetX, LANE_MARKING_HEIGHT, endZ - offsetZ, LANE_MARKING_COLOR);
  buffers.addTriangle(startLeft, endLeft, startRight);
  buffers.addTriangle(startRight, endLeft, endRight);
}

function appendLaneDashes(buffers: TriangleBuffers, polyline: ScenePolyline, edge: WorldEdge): void {
  if (edge.lanes < 2) {
    return;
  }
  const laneWidth = edge.width / edge.lanes;
  const dividerOffsets: number[] = [];
  for (let divider = 1; divider < edge.lanes; divider++) {
    dividerOffsets.push(-edge.width / 2 + divider * laneWidth);
  }

  let distanceAlongEdge = 0;
  for (let segmentIndex = 0; segmentIndex < polyline.xs.length - 1; segmentIndex++) {
    const startX = polyline.xs[segmentIndex] ?? 0;
    const startZ = polyline.zs[segmentIndex] ?? 0;
    const endX = polyline.xs[segmentIndex + 1] ?? 0;
    const endZ = polyline.zs[segmentIndex + 1] ?? 0;
    const segmentLength = Math.hypot(endX - startX, endZ - startZ);
    if (segmentLength < 1e-6) {
      continue;
    }
    const directionX = (endX - startX) / segmentLength;
    const directionZ = (endZ - startZ) / segmentLength;
    const [normalX, normalZ] = segmentNormal(polyline, segmentIndex);
    const segmentStart = distanceAlongEdge;
    const segmentEnd = distanceAlongEdge + segmentLength;
    for (let dashStart = Math.floor(segmentStart / DASH_PERIOD) * DASH_PERIOD; dashStart < segmentEnd; dashStart += DASH_PERIOD) {
      const clippedStart = Math.max(dashStart, segmentStart) - segmentStart;
      const clippedEnd = Math.min(dashStart + DASH_LENGTH, segmentEnd) - segmentStart;
      if (clippedEnd - clippedStart < 0.2) {
        continue;
      }
      for (const offset of dividerOffsets) {
        const shiftX = normalX * offset;
        const shiftZ = normalZ * offset;
        appendFlatQuad(
          buffers,
          startX + directionX * clippedStart + shiftX,
          startZ + directionZ * clippedStart + shiftZ,
          startX + directionX * clippedEnd + shiftX,
          startZ + directionZ * clippedEnd + shiftZ,
          normalX,
          normalZ,
          DASH_HALF_WIDTH,
        );
      }
    }
    distanceAlongEdge = segmentEnd;
  }
}

function createFlatLayerMesh(geometry: BufferGeometry, layerIndex: number, name: string): Mesh {
  const mesh = new Mesh(geometry, new MeshLambertMaterial({ vertexColors: true, depthWrite: false }));
  mesh.name = name;
  mesh.renderOrder = GROUND_LAYER_RENDER_ORDER + 1 + layerIndex;
  mesh.matrixAutoUpdate = false;
  return mesh;
}

export function createRoadNetwork(world: WorldData): Group {
  const surfaceBuffersByRank = new Map<number, TriangleBuffers>();
  const markingBuffers = new TriangleBuffers();
  const junctionByNode = new Map<number, { halfWidth: number; highway: HighwayType }>();

  const surfaceBuffersFor = (highway: HighwayType): TriangleBuffers => {
    const rank = HIGHWAY_DRAW_RANK[highway];
    let buffers = surfaceBuffersByRank.get(rank);
    if (!buffers) {
      buffers = new TriangleBuffers();
      surfaceBuffersByRank.set(rank, buffers);
    }
    return buffers;
  };

  const recordJunction = (nodeId: number, edge: WorldEdge): void => {
    const existing = junctionByNode.get(nodeId);
    const halfWidth = edge.width / 2;
    if (!existing) {
      junctionByNode.set(nodeId, { halfWidth, highway: edge.highway });
      return;
    }
    junctionByNode.set(nodeId, {
      halfWidth: Math.max(existing.halfWidth, halfWidth),
      highway: HIGHWAY_DRAW_RANK[edge.highway] > HIGHWAY_DRAW_RANK[existing.highway] ? edge.highway : existing.highway,
    });
  };

  for (const edge of world.edges) {
    if (edge.oppositeEdgeId !== undefined && edge.oppositeEdgeId < edge.id) {
      continue;
    }
    const polyline = toScenePolyline(edge.points);
    appendRibbon(surfaceBuffersFor(edge.highway), polyline, edge.width / 2, HIGHWAY_COLORS[edge.highway]);
    appendLaneDashes(markingBuffers, polyline, edge);
    recordJunction(edge.from, edge);
    recordJunction(edge.to, edge);
  }

  for (const node of world.nodes) {
    const junction = junctionByNode.get(node.id);
    if (!junction) {
      continue;
    }
    appendJunctionDisc(
      surfaceBuffersFor(junction.highway),
      sceneXFromWorld(node.x),
      sceneZFromWorld(node.y),
      junction.halfWidth,
      HIGHWAY_COLORS[junction.highway],
    );
  }

  const roadGroup = new Group();
  roadGroup.name = 'roads';
  const ranks = [...surfaceBuffersByRank.keys()].sort((first, second) => first - second);
  ranks.forEach((rank, layerIndex) => {
    const buffers = surfaceBuffersByRank.get(rank);
    if (!buffers) {
      return;
    }
    roadGroup.add(createFlatLayerMesh(buffers.toGeometry(), layerIndex, `road-surface-${rank}`));
  });

  if (markingBuffers.vertexCount > 0) {
    roadGroup.add(createFlatLayerMesh(markingBuffers.toGeometry(), ranks.length, 'lane-markings'));
  }

  return roadGroup;
}
