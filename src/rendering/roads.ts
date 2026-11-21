import { Color, Group, Mesh, MeshLambertMaterial } from 'three';
import type { BufferGeometry } from 'three';
import type { HighwayType, Point, WorldData, WorldEdge } from '../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';
import { buildRoadMarkings } from './road-markings';
import type { IRoadMarkings } from './road-markings';
import { GROUND_LAYER_RENDER_ORDER } from './scene';
import { TriangleBuffers } from './triangle-buffers';

const ROAD_SURFACE_HEIGHT = 0.05;
const JUNCTION_SEGMENTS = 12;
const MINIMUM_MITER_DOT = 0.35;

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

function createFlatLayerMesh(geometry: BufferGeometry, layerIndex: number, name: string): Mesh {
  const mesh = new Mesh(geometry, new MeshLambertMaterial({ vertexColors: true, depthWrite: false }));
  mesh.name = name;
  mesh.renderOrder = GROUND_LAYER_RENDER_ORDER + 1 + layerIndex;
  mesh.matrixAutoUpdate = false;
  return mesh;
}

export function createRoadNetwork(world: WorldData, markings: IRoadMarkings = buildRoadMarkings(world)): Group {
  const surfaceBuffersByRank = new Map<number, TriangleBuffers>();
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

  if (markings.vertexCount > 0) {
    roadGroup.add(createFlatLayerMesh(markings.geometry, ranks.length, 'lane-markings'));
  }

  return roadGroup;
}
